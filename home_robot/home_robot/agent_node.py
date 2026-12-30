"""에이전트 노드: /robot/command 를 받아 planner.work() 를 실행하고 /robot/report 로 알린다.

- 작업(work)은 별도 스레드에서 돌린다. 그동안에도 ROS 콜백(안전 상태, 위치)은 계속 처리한다.
  그래서 LLM이 생각하는 중이거나 이동 중에도 정지 상태를 바로 알 수 있다 (설계안 3.3).
- 위급어와 "재개"는 safety_guard가 처리하므로 여기서는 해석하지 않는다.
- 이동은 Nav2 NavigateToPose 액션을 비동기로 보내고, 0.05초마다 안전 상태와 제한 시간을 확인한다.
"""
import json
import math
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from . import agent, planner, skills
from .stopwords import is_resume, is_stop


def wait(future, timeout):
    """다른 스레드가 spin하는 동안 future가 끝나기를 기다린다."""
    end = time.time() + timeout
    while not future.done() and time.time() < end:
        time.sleep(0.02)
    return future.done()


class RosRobot:
    """skills.py 가 쓰는 로봇 연결 (pose, safety, navigate, ask)."""

    def __init__(self, node):
        self.node = node
        self.nav = ActionClient(node, NavigateToPose, "navigate_to_pose", callback_group=node.group)

    def pose(self):
        return self.node.amcl

    def safety(self):
        return dict(self.node.safety)

    def navigate(self, x, y, yaw, timeout):
        if not self.nav.wait_for_server(timeout_sec=5.0):
            return "GOAL_REJECTED", "Nav2 액션 서버가 없다"
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        sent = self.nav.send_goal_async(goal)
        if not wait(sent, 10.0) or not sent.result().accepted:
            return "GOAL_REJECTED", "목표가 거부되었다"
        handle = sent.result()
        result = handle.get_result_async()
        start = time.time()
        while not result.done():
            s = self.safety()
            if s["level"] in ("STOP", "FAULT"):
                handle.cancel_goal_async()       # safety_guard도 취소하지만 한 번 더
                wait(result, 3.0)
                return ("E_STOP" if s["reason"] in ("USER_STOP", "E_STOP") else "SAFETY_STOP"), s["reason"]
            if time.time() - start > timeout:
                handle.cancel_goal_async()
                wait(result, 3.0)
                return "TIMEOUT", f"{timeout:.0f}초 초과"
            time.sleep(0.05)
        status = result.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            return "SUCCEEDED", ""
        s = self.safety()
        if status == GoalStatus.STATUS_CANCELED and s["level"] in ("STOP", "FAULT"):
            return ("E_STOP" if s["reason"] in ("USER_STOP", "E_STOP") else "SAFETY_STOP"), s["reason"]
        return "NAV_FAILED", f"Nav2 상태 {status}"

    def ask(self, question, timeout):
        self.node.report(f"질문: {question}")
        self.node.answers = queue.Queue()
        try:
            return self.node.answers.get(timeout=timeout)
        except queue.Empty:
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
        self.answers = None              # 되묻는 중이면 Queue
        self.busy = threading.Lock()
        self.pub_report = self.create_publisher(String, "/robot/report", 10)
        self.create_subscription(String, "/robot/command", self.on_command, 10, callback_group=self.group)
        self.create_subscription(String, "/safety/state", self.on_safety, latched, callback_group=self.group)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, latched,
                                 callback_group=self.group)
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
