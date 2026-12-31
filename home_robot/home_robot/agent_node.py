"""에이전트 노드: /robot/command 를 받아 planner.work() 를 실행하고 /robot/report 로 알린다.

- 작업(work)은 별도 스레드에서 돌린다. 그동안에도 ROS 콜백(안전 상태, 위치)은 계속 처리한다.
  그래서 LLM이 생각하는 중이거나 이동 중에도 정지 상태를 바로 알 수 있다 (설계안 3.3).
- 위급어와 "재개"는 safety_guard가 처리하므로 여기서는 해석하지 않는다.
- 이동은 Nav2 NavigateToPose 액션을 비동기로 보내고 (순찰은 경유점마다 하나씩),
  0.05초마다 안전 상태와 제한 시간을 확인한다.
- 근접 장애물 정지(래치 아님)는 코드가 기다렸다가 같은 목표를 다시 보낸다 (설계안 4.3).
  safety_guard가 "장애물이 비키지 않았다"(resumed=timeout)고 하면 OBSTACLE_STOP 실패로 돌려준다.
- 위치는 TF(map -> base_footprint)로 읽는다. /amcl_pose는 0.25 m 움직일 때마다만 나와서
  도착 확인에 쓰면 최대 0.25 m 늦은 위치를 보게 된다.
"""
import json
import math
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from . import agent, planner, skills
from .map_check import THROUGH_MAX, MapCheck
from .stopwords import is_resume, is_stop

def wait(future, timeout):
    """다른 스레드가 spin하는 동안 future가 끝나기를 기다린다."""
    end = time.time() + timeout
    while not future.done() and time.time() < end:
        time.sleep(0.02)
    return future.done()


def stop_code(s):
    if s.get("reason") in ("USER_STOP", "E_STOP"):
        return "E_STOP"
    return "SAFETY_STOP"


class RosRobot:
    """skills.py 가 쓰는 로봇 연결 (pose, safety, path_length, navigate, navigate_through, ask, last_event)."""

    def __init__(self, node):
        self.node = node
        g = node.group
        self.to_pose = ActionClient(node, NavigateToPose, "navigate_to_pose", callback_group=g)
        self.planner = ActionClient(node, ComputePathToPose, "compute_path_to_pose", callback_group=g)
        self.map = MapCheck()
        self.backup = ActionClient(node, BackUp, "backup", callback_group=g)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def begin(self):
        return self.now(), time.time()

    def over(self, start, limit):
        """limit초가 지났는가. 로봇 시계(시뮬레이션 시간)로 잰다. 벽시계로 재면 시뮬레이션이 느린 PC에서
        잘 가고 있는데도 끊긴다. 시뮬레이션이 멈춰 시계가 안 가면 벽시계 10배에서 끝낸다."""
        return self.now() - start[0] > limit or time.time() - start[1] > 10 * limit

    def path_length(self, a, b):
        """Nav2 플래너가 계획한 a -> b 길의 길이 [m]. 길이 없거나 5초 안에 답이 없으면 None."""
        if not self.planner.wait_for_server(timeout_sec=2.0):
            return None
        g = ComputePathToPose.Goal()
        g.start, g.goal, g.use_start = self.stamped(*a, 0.0), self.stamped(*b, 0.0), True
        sent = self.planner.send_goal_async(g)
        if not wait(sent, 5.0) or not sent.result().accepted:
            return None
        result = sent.result().get_result_async()
        if not wait(result, 5.0) or result.result().status != GoalStatus.STATUS_SUCCEEDED:
            return None
        ps = [p.pose.position for p in result.result().result.path.poses]
        return sum(math.hypot(q.x - p.x, q.y - p.y) for p, q in zip(ps, ps[1:])) if len(ps) > 1 else None

    def frame(self, name):
        t = self.node.tf.lookup_transform("map", name, Time()).transform
        return (t.translation.x, t.translation.y,
                math.atan2(2 * t.rotation.w * t.rotation.z, 1 - 2 * t.rotation.z * t.rotation.z))

    def pose(self):
        try:
            return self.frame("base_footprint")
        except Exception:                      # TF가 아직 없으면 AMCL 값
            return self.node.amcl

    def sure(self):
        """추정 위치가 LiDAR와 맞는가 (map_check.py). 스캔 3개를 0.3초 간격으로 보고 가운데 값으로 정한다."""
        got = []
        for _ in range(3):
            m = self.node.scan
            try:
                got.append(self.map.through(self.frame(m.header.frame_id), m.ranges, m.angle_min, m.angle_increment))
            except Exception:                  # 스캔이나 TF가 없으면 판단하지 않는다 (센서 끊김은 safety_guard가 맡는다)
                pass
            time.sleep(0.3)
        if not got:
            return True
        self.node.get_logger().info(f"위치 확인: 벽을 뚫고 본 빔 {sorted(got)[len(got) // 2]:.2f} (기준 {THROUGH_MAX})")
        return sorted(got)[len(got) // 2] <= THROUGH_MAX

    def safety(self):
        return dict(self.node.safety)

    def last_event(self):
        return self.node.last_event

    def stamped(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def navigate(self, x, y, yaw, timeout):
        def goal(_trace):
            g = NavigateToPose.Goal()
            g.pose = self.stamped(x, y, yaw)
            return g
        code, detail, _ = self.drive(self.to_pose, goal, timeout)
        return code, detail

    def navigate_through(self, points, timeout):
        """경유점을 하나씩 NavigateToPose로 지난다. 방향은 다음 점을 향하게 한다.
        처음에는 NavigateThroughPoses(한 번에 보내기)를 썼지만, 순찰 경로가 같은 복도를 갔다가
        되돌아오면(거실 -> 주방) 겹친 경로에서 로봇이 제자리에 멈춰 'Failed to make progress'를
        되풀이했다(2026-12-30 시험). 겹친 경로에서 컨트롤러가 엉뚱한 구간을 따라간 것으로 추정한다."""
        trace, start = [], self.begin()
        for k, (px, py) in enumerate(points):
            nx, ny = points[k + 1] if k + 1 < len(points) else (px, py)
            yaw = math.atan2(ny - py, nx - px) if k + 1 < len(points) else 0.0

            def goal(_trace, px=px, py=py, yaw=yaw):
                g = NavigateToPose.Goal()
                g.pose = self.stamped(px, py, yaw)
                return g
            left = timeout - (self.now() - start[0])
            code, detail, tr = self.drive(self.to_pose, goal, max(left, 1.0), record=True)
            trace += tr
            if code != "SUCCEEDED":
                return code, detail, trace
        return "SUCCEEDED", "", trace

    def drive(self, client, make_goal, timeout, record=False):
        """목표를 보내고 끝날 때까지 지켜본다. (code, detail, trace)"""
        if not client.wait_for_server(timeout_sec=5.0):
            return "GOAL_REJECTED", "Nav2 액션 서버가 없다", []
        trace, start, last_rec = [], self.begin(), 0.0
        while True:                                     # 근접 정지 뒤 다시 보낼 때 되돌아온다
            g = make_goal(trace)
            if g is None:
                return "SUCCEEDED", "", trace
            sent = client.send_goal_async(g)
            if not wait(sent, 10.0) or not sent.result().accepted:
                return "GOAL_REJECTED", "목표가 거부되었다", trace
            handle = sent.result()
            result = handle.get_result_async()
            obstacle = False
            while True:
                now = time.time()
                if record and now - last_rec >= 0.1 and (p := self.pose()):
                    trace.append(p[:2])
                    last_rec = now
                s = self.safety()
                if s["level"] in ("STOP", "FAULT"):
                    handle.cancel_goal_async()          # safety_guard도 취소하지만 한 번 더
                    wait(result, 3.0)
                    if s["reason"] == "OBSTACLE" and not s["latched"]:
                        obstacle = True
                        break
                    return stop_code(s), s["reason"], trace
                if self.over(start, timeout):
                    handle.cancel_goal_async()
                    wait(result, 3.0)
                    return "TIMEOUT", f"{timeout:.0f}초 초과", trace
                if result.done():
                    break
                time.sleep(0.05)
            if not obstacle:
                status = result.result().status
                if status == GoalStatus.STATUS_SUCCEEDED:
                    return "SUCCEEDED", "", trace
                time.sleep(0.5)                          # 취소 원인이 안전 정지인지 확인
                s = self.safety()
                if s["level"] in ("STOP", "FAULT") and s["reason"] == "OBSTACLE" and not s["latched"]:
                    obstacle = True
                elif s["level"] in ("STOP", "FAULT"):
                    return stop_code(s), s["reason"], trace
                else:
                    return "NAV_FAILED", f"Nav2 상태 {status}", trace
            # 근접 정지: 풀릴 때까지 기다린 뒤 다시 보낸다
            self.node.report("앞에 장애물이 있어 멈췄다. 비키기를 기다린다.")
            while True:
                s = self.safety()
                if s["level"] == "NORMAL":
                    break
                if s["latched"] or (s["level"] in ("STOP", "FAULT") and s["reason"] != "OBSTACLE"):
                    return stop_code(s), s["reason"], trace
                if self.over(start, timeout):
                    return "TIMEOUT", f"{timeout:.0f}초 초과 (장애물 대기 중)", trace
                time.sleep(0.05)
            if s.get("resumed") == "timeout":
                if s := self.back_off():
                    return stop_code(s), s["reason"], trace
                return "OBSTACLE_STOP", "장애물이 비키지 않았다", trace
            self.node.report("장애물이 비켰다. 다시 출발한다.")

    def back_off(self, dist=0.2, speed=0.08):
        """비키지 않는 장애물에서 조금 물러난다. 그 사이 안전 정지가 걸리면 그 상태를, 아니면 None을 돌려준다.
        물러나지 않고 바로 다른 길로 가면 정지와 해제를 되풀이하며 조금씩 다가가고, 돌아 나오다 옆면이
        상자에 닿았다(평가 시드 102의 24번). 뒤가 막혀 있으면 Nav2가 코스트맵을 보고 스스로 그만둔다."""
        if not self.backup.wait_for_server(timeout_sec=1.0):
            return None
        g = BackUp.Goal()
        g.target.x, g.speed = dist, speed
        g.time_allowance.sec = 6
        sent = self.backup.send_goal_async(g)
        if not wait(sent, 3.0) or not sent.result().accepted:
            return None
        result, start = sent.result().get_result_async(), self.begin()
        while not result.done() and not self.over(start, 10.0):
            s = self.safety()
            if s["level"] in ("STOP", "FAULT"):
                sent.result().cancel_goal_async()
                return s
            time.sleep(0.05)
        return None

    def ask(self, question, timeout):
        self.node.report(f"질문: {question}")
        self.node.answers = queue.Queue()
        end = time.time() + timeout
        try:
            while time.time() < end:                 # 기다리는 동안 안전 정지면 그만 묻는다
                try:
                    return self.node.answers.get(timeout=0.1)
                except queue.Empty:
                    s = self.safety()
                    if s["level"] in ("STOP", "FAULT") and s["latched"]:
                        return None
            return None
        finally:
            self.node.answers = None


class AgentNode(Node):
    def __init__(self):
        super().__init__("agent")
        self.group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.amcl = None
        self.safety = {"level": "NORMAL", "reason": "", "latched": False}
        self.last_event = ""
        self.scan = None
        self.answers = None              # 되묻는 중이면 Queue
        self.busy = threading.Lock()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub_report = self.create_publisher(String, "/robot/report", 10)
        self.create_subscription(String, "/robot/command", self.on_command, 10, callback_group=self.group)
        self.create_subscription(String, "/safety/state", self.on_safety, latched, callback_group=self.group)
        self.create_subscription(String, "/safety/last", lambda m: setattr(self, "last_event", m.data),
                                 latched, callback_group=self.group)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, latched,
                                 callback_group=self.group)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m),
                                 qos_profile_sensor_data, callback_group=self.group)
        skills.bind(RosRobot(self))
        agent.say = self.progress
        self.get_logger().info(f"에이전트 시작 (모델 {agent.MODEL}, 기록 {agent.LOG})")

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.amcl = (p.x, p.y, math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z))

    def on_safety(self, msg):
        self.safety = json.loads(msg.data)

    def report(self, text):
        self.get_logger().info(text)
        self.pub_report.publish(String(data=text))

    def progress(self, text):
        self.report(text)

    def on_command(self, msg):
        text = msg.data.strip()
        if not text or is_stop(text) or is_resume(text):
            return                       # 정지와 재개는 safety_guard가 처리한다
        if self.answers is not None:     # 되묻기에 대한 답
            self.answers.put(text)
            return
        if not self.busy.acquire(blocking=False):
            self.report("지금 다른 일을 하고 있다. 끝난 뒤에 다시 말해 주세요. (멈추려면 '멈춰')")
            return
        threading.Thread(target=self.run, args=(text,), daemon=True).start()

    def run(self, text):
        try:
            self.report(f"명령: {text}")
            self.report("로봇> " + planner.work(text))
        except Exception as e:           # LLM 연결 실패 등
            self.report(f"로봇> 오류: {type(e).__name__}: {e}")
            agent.log("error", text=text, error=repr(e))
        finally:
            self.busy.release()


def main():
    rclpy.init()
    node = AgentNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
