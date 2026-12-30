"""안전 감시 노드: LLM 없이 위급 정지와 정지 유지(래치)를 맡는다. (설계안 4.4, 1단계 범위)

- /robot/command 에 위급어("멈춰" 등)가 들어오거나 /robot/estop(Empty)을 받으면
  1) Nav2 목표를 전부 취소하고 (목표 ID와 시각을 비운 취소 요청 = 전체 취소)
  2) /cmd_vel 에 0 속도를 보내고, 정지 상태인 동안 계속 보낸다.
  3) /safety/state 를 STOP(latched)로 바꾼다. "재개"라고 말해야 풀린다.
- /safety/state, /safety/event 는 std_msgs/String 에 JSON을 담는다.
(근접·막힘·미끄러짐·충격·센서 끊김 감시는 3단계에서 붙인다.)
"""
import json
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

from .stopwords import is_resume, is_stop

NAV_ACTIONS = ["/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints"]


class SafetyGuard(Node):
    def __init__(self):
        super().__init__("safety_guard")
        self.declare_parameter("zero_rate", 20.0)     # 정지 중 0 속도 발행 주기 [Hz]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state = {"level": "NORMAL", "reason": "", "latched": False, "time": time.time()}
        self.pub_state = self.create_publisher(String, "/safety/state", latched)
        self.pub_event = self.create_publisher(String, "/safety/event", 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cancel = {a: self.create_client(CancelGoal, a + "/_action/cancel_goal")
                       for a in NAV_ACTIONS}
        self.create_subscription(String, "/robot/command", self.on_command, 10)
        self.create_subscription(Empty, "/robot/estop", lambda _: self.stop("E_STOP", "/robot/estop"), 10)
        self.create_timer(1.0 / self.get_parameter("zero_rate").value, self.hold)
        self.create_timer(1.0, self.publish_state)
        self.publish_state()
        self.get_logger().info("안전 감시 시작 (위급어, /robot/estop)")

    def on_command(self, msg):
        if is_stop(msg.data):
            self.stop("USER_STOP", msg.data)
        elif is_resume(msg.data):
            self.resume(msg.data)

    def stop(self, reason, detail):
        t0 = time.time()
        self.pub_cmd.publish(Twist())                     # 먼저 0 속도
        for name, client in self.cancel.items():          # Nav2 목표 전체 취소
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())
        was = self.state["level"]
        self.state = {"level": "STOP", "reason": reason, "latched": True, "time": t0}
        self.publish_state()
        self.event("STOP", reason=reason, detail=detail, before=was,
                   handled_ms=round((time.time() - t0) * 1000, 1))
        self.get_logger().warn(f"정지: {reason} ({detail})")

    def resume(self, detail):
        if not self.state["latched"]:
            return
        self.state = {"level": "NORMAL", "reason": "", "latched": False, "time": time.time()}
        self.publish_state()
        self.event("RESUME", detail=detail)
        self.get_logger().info("재개")

    def hold(self):
        if self.state["latched"]:
            self.pub_cmd.publish(Twist())

    def publish_state(self):
        self.pub_state.publish(String(data=json.dumps(self.state, ensure_ascii=False)))

    def event(self, kind, **info):
        e = {"type": kind, "time": time.time(), **info}
        self.pub_event.publish(String(data=json.dumps(e, ensure_ascii=False)))


def main():
    rclpy.init()
    node = SafetyGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
