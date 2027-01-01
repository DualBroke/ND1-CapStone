"""보고 노드: 안전 사건(/safety/event)을 사람이 읽는 문장으로 바꾸고 기록한다. (설계안 4.5)

- 문장은 템플릿으로 만든다 (LLM을 쓰지 않는다. 안전 보고가 틀리면 안 되므로).
    예) [10:03:12] 거실 부근에서 근접 장애물(전방 0.27 m)을 감지해 정지했어요.
- /robot/report 로 내보내고, logs/run.jsonl 에 stage "safety"로 한 줄 남긴다.
- 마지막 사건 문장을 /safety/last (래치)로 내보낸다. 에이전트가 상태 보고에 붙인다.
"""
import json
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from . import skills
from .agent import log

REASON = {   # 원인 코드 -> (무엇을, 값 단위)
    "USER_STOP": ("사용자의 정지 명령", ""),
    "E_STOP": ("비상정지 신호(/robot/estop)", ""),
    "OBSTACLE": ("근접 장애물", "전방 {v:.2f} m"),
    "NEAR_OBSTACLE": ("가까운 장애물", "전방 {v:.2f} m"),
    "IMPACT": ("충돌 의심 충격", "수평 가속도 {v:.1f} m/s²"),
    "SLIP": ("바퀴 미끄러짐", "각속도 차이 {v:.2f} rad/s"),
    "STUCK": ("막힘(명령은 있는데 움직이지 않음)", "이동 {v:.3f} m"),
    "SCAN_DROPOUT": ("LiDAR 신호 끊김", "{v:.2f}초"),
    "IMU_DROPOUT": ("IMU 신호 끊김", "{v:.2f}초"),
    "ODOM_DROPOUT": ("오도메트리 신호 끊김", "{v:.2f}초"),
    "SCAN_INVALID": ("LiDAR 값 이상", "이상값 비율 {v:.0%}"),
    "SENSOR_MISSING": ("센서 신호 없음", ""),
}


def sentence(e, where):
    t = time.strftime("%H:%M:%S", time.localtime(e.get("time", time.time())))
    what, unit = REASON.get(e.get("reason", ""), (e.get("reason", "알 수 없는 원인"), ""))
    v = e.get("value")
    detail = f"({unit.format(v=v)})" if unit and isinstance(v, (int, float)) else ""
    kind, known = e.get("type"), e.get("what")            # known: 기억해 둔 가구(침대 등)
    if e.get("reason") == "SLIPPERY":
        return f"[{t}] {known} 바닥이 미끄러워 {'천천히 움직일게요' if kind == 'NOTICE' else '늦췄던 속도를 되돌렸어요'}."
    if known and kind in ("STOP", "CAUTION"):
        return f"[{t}] {where}에서 {known}{detail} " + ("바로 앞이라 멈췄어요. 잠시 뒤 다른 길을 찾을게요." if kind == "STOP" else "가까이 와서 속도를 줄였어요.")
    if kind == "STOP":
        tail = ("정지했어요. '재개'라고 말하면 정지가 풀려요. 하던 일은 이어서 하지 않으니 명령을 다시 말해 주세요." if e.get("latched")
                else "정지했어요. 장애물이 비키면 스스로 다시 출발할게요.")
        return f"[{t}] {where}에서 {what}{detail}을 감지해 {tail}"
    if kind == "FAULT":
        return f"[{t}] {where}에서 {what}{detail}이 생겨 정지했어요. 센서를 확인한 뒤 '재개'라고 말해 주세요."
    if kind == "CAUTION":
        return f"[{t}] {where}에서 {what}{detail}을 감지해 속도를 줄였어요."
    if kind == "RESUME":
        how = {"user": "사용자의 '재개'로", "clear": f"{known}에서 멀어져" if known else "장애물이 비켜",
               "timeout": f"{known} 쪽을 피해 다른 길을 찾도록" if known else "장애물이 비키지 않아 다른 길을 찾도록"}.get(e.get("resumed"), "")
        return f"[{t}] {where}에서 {how} 정지를 풀었어요."
    return f"[{t}] {where}에서 {kind} {what}"


class Reporter(Node):
    def __init__(self):
        super().__init__("reporter")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        skills.load_places()
        self.pose = None
        self.pub_report = self.create_publisher(String, "/robot/report", 10)
        self.pub_last = self.create_publisher(String, "/safety/last", latched)
        self.create_subscription(String, "/safety/event", self.on_event, 20)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                 lambda m: setattr(self, "pose", (m.pose.pose.position.x,
                                                                  m.pose.pose.position.y)), latched)
        self.get_logger().info("보고 노드 시작")

    def where(self):
        if self.pose is None:
            return "위치를 모르는 곳"
        name, d = skills.nearest(*self.pose)
        return f"{skills.ko(name)} 부근" if d < 2.5 else f"{skills.ko(name)}에서 {d:.1f} m 떨어진 곳"

    def on_event(self, msg):
        e = json.loads(msg.data)
        if e.get("type") == "RESUME" and e.get("resumed") == "clear" and e.get("reason") in ("NEAR_OBSTACLE", "SLIP"):
            return                                    # 감속이 풀린 것은 알리지 않는다 (너무 잦다)
        text = sentence(e, self.where())
        self.pub_report.publish(String(data="[안전] " + text))
        if e.get("type") in ("STOP", "FAULT"):
            self.pub_last.publish(String(data=text))
        log("safety", event=e, where=self.pose, text=text)
        self.get_logger().info(text)


def main():
    rclpy.init()
    node = Reporter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
