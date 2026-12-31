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
import os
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

from . import agent, assist, planner, skills
from .map_check import THROUGH_MAX, MapCheck
from .person import Seer, people
from .speaker import seconds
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
        self.seer, self.last_scan = Seer(self.map), None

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
        ps = self.path(a, b)
        return sum(math.dist(p, q) for p, q in zip(ps, ps[1:])) if ps else None

    def path(self, a, b):
        """Nav2 플래너가 계획한 길 [(x, y), ...] 또는 None"""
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
        ps = [(p.pose.position.x, p.pose.position.y) for p in result.result().result.path.poses]
        return ps if len(ps) > 1 else None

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
        code, detail, _ = self.drive(self.to_pose, goal, timeout, end=(x, y))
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

    def drive(self, client, make_goal, timeout, record=False, watch=None, end=None):
        """목표를 보내고 끝날 때까지 지켜본다. (code, detail, trace)
        watch()가 WAIT이면 멈춰서 GO가 될 때까지 기다렸다가 다시 보내고, LOST면 PERSON_LOST로 끝낸다(안내).
        end: 목적지. 근접 정지가 걸렸을 때 이미 도착 거리 안이면 도착으로 본다. 몸이 긴 Go2는 목적지 앞 가구에 코가 먼저 닿을 듯해진다."""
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
            obstacle = held = False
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
                if watch and watch() != "GO":
                    handle.cancel_goal_async()
                    wait(result, 3.0)
                    t0 = self.begin()
                    while (w := watch()) == "WAIT":
                        s = self.safety()
                        if s["level"] in ("STOP", "FAULT") and s["latched"]:
                            return stop_code(s), s["reason"], trace
                        time.sleep(0.05)
                    if w == "LOST":
                        return "PERSON_LOST", "", trace
                    start = tuple(a + b - c for a, b, c in zip(start, self.begin(), t0))   # 기다린 시간은 뺀다
                    held = True
                    break
                time.sleep(0.05)
            if held:
                continue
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
            if end and (p := self.pose()) and math.dist(p[:2], end) <= skills.ARRIVE:
                return "SUCCEEDED", "", trace            # 스킬이 실제 위치로 한 번 더 확인한다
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

    # ---------- 주방 작업대의 팔 (fetch.py, arm_station.py) ----------
    def arm_state(self):
        return self.node.arm

    def arm(self, cmd, item, timeout):
        """팔에게 시키고 끝날 때까지 기다린다. (code, detail)"""
        n = self.node
        n.arm_id, n.arm_result = time.time_ns(), None
        n.pub_arm.publish(String(data=json.dumps({"id": n.arm_id, "cmd": cmd, "item": item})))
        end = time.time() + timeout
        while n.arm_result is None and time.time() < end:
            time.sleep(0.02)
        got = n.arm_result or {"code": "NO_ARM", "detail": f"{timeout:.0f}초 동안 답이 없다"}
        time.sleep(0.05)                       # 같이 나온 /arm/state를 받을 시간
        return got["code"], got["detail"]

    # ---------- 생활 도움 (assist.py) ----------
    def tell(self, text, volume=70, ask=False, wait=False):
        """소리로 말하고 화면에도 남긴다. ask면 이어지는 말을 대답으로 듣는다. wait면 말이 끝날 만큼 기다린다."""
        self.node.report("말> " + text)
        self.node.pub_say.publish(String(data=json.dumps({"text": text, "volume": volume, "ask": ask}, ensure_ascii=False)))
        if ask and self.node.answers is None:
            self.node.answers = queue.Queue()
        if wait:
            time.sleep(seconds(text) / (4 if self.node.mute else 1))

    def hear(self):
        """그동안 들어온 대답 하나. 없으면 None"""
        try:
            return self.node.answers.get_nowait() if self.node.answers else None
        except queue.Empty:
            return None

    def new_scan(self):
        fresh, self.last_scan = self.node.scan is not self.last_scan, self.node.scan
        return fresh and self.node.scan is not None

    def wait_scan(self, timeout=3.0):
        end = time.time() + timeout
        while not self.new_scan() and time.time() < end:
            time.sleep(0.02)
        return time.time() < end

    def strange(self, near=False):
        """LiDAR 점 가운데 지도에 없는 것 (지도 좌표)"""
        m = self.node.scan
        try:
            return self.seer.points(m.ranges, m.angle_min, m.angle_increment, self.frame(m.header.frame_id), near)
        except Exception:                      # 스캔이나 TF가 아직 없음
            return []

    def people(self, near=False):
        return people(self.strange(near))

    def clearance(self):
        """앞·오른쪽·뒤·왼쪽으로 처음 닿는 것까지의 거리 (각각 40도 안의 가장 가까운 값)"""
        m, out = self.node.scan, {}
        for k, a in (("앞", 0.0), ("오른쪽", -math.pi / 2), ("뒤", math.pi), ("왼쪽", math.pi / 2)):
            out[k] = min((r for i, r in enumerate(m.ranges) if m.range_min < r < m.range_max and
                          abs(math.remainder(m.angle_min + i * m.angle_increment - a, 2 * math.pi)) < 0.35), default=9.0)
        return out

    def escort(self, x, y, yaw, timeout, watch):
        def goal(_trace):
            g = NavigateToPose.Goal()
            g.pose = self.stamped(x, y, yaw)
            return g
        return self.drive(self.to_pose, goal, timeout, watch=watch, end=(x, y))[:2]

    def follow(self, e, keep=0.9, limit=1800):
        """사람에게서 keep m 떨어진 곳을 계속 새 목표로 보낸다. 새 명령이 오면 SUCCEEDED로 끝낸다."""
        node, handle, sent_at, goal_xy = self.node, None, -1e9, None
        node.interrupt.clear()
        node.can_interrupt = True

        def halt():
            if handle:
                handle.cancel_goal_async()
        try:
            start = self.begin()
            while not self.over(start, limit):
                s = self.safety()
                if s["level"] in ("STOP", "FAULT") and s["latched"]:
                    return stop_code(s), s["reason"]
                if node.interrupt.is_set():
                    halt()
                    return "SUCCEEDED", ""
                if not self.wait_scan(1.0):
                    continue
                now, me = self.now(), self.pose()
                e.track.update(self.people(near=True), now)
                unseen, d = now - e.track.seen, math.dist(me[:2], e.track.xy)
                e.gaps.append(d)
                if unseen > e.BLIND and d < 1.0 and e.state == "GO" or unseen > 6.0 and e.state == "GO":
                    halt()                     # 마지막으로 본 곳까지 가도 안 보이면 부른다
                    e.state, e.since, handle = "WAIT", now, None
                    self.tell("어디 계세요? 잠시 기다릴게요.")
                elif e.state == "WAIT":
                    if unseen < 0.6:
                        e.state = "GO"
                        self.tell("찾았어요.")
                    elif now - e.since > e.GIVE_UP:
                        return "PERSON_LOST", ""
                    continue
                e.warn(me)
                if d < keep + 0.05:
                    halt()
                    handle = goal_xy = None
                    continue
                k = (d - keep) / d
                x, y = me[0] + k * (e.track.xy[0] - me[0]), me[1] + k * (e.track.xy[1] - me[1])
                if goal_xy and math.dist(goal_xy, (x, y)) < 0.25 and now - sent_at < 4.0 or now - sent_at < 0.8:
                    continue
                g = NavigateToPose.Goal()
                g.pose = self.stamped(x, y, math.atan2(e.track.xy[1] - me[1], e.track.xy[0] - me[0]))
                sent = self.to_pose.send_goal_async(g)
                if wait(sent, 3.0) and sent.result().accepted:
                    handle, goal_xy, sent_at = sent.result(), (x, y), now
            halt()
            return "TIMEOUT", ""
        finally:
            node.can_interrupt = False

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
        self.can_interrupt, self.interrupt, self.next = False, threading.Event(), None   # 따라다니는 중에 온 새 명령
        self.mute = os.environ.get("CAPSTONE_MUTE") == "1"
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub_report = self.create_publisher(String, "/robot/report", 10)
        self.pub_say = self.create_publisher(String, "/robot/say", 10)
        self.create_timer(1.0, self.check_alarm, callback_group=self.group)
        self.create_subscription(String, "/robot/command", self.on_command, 10, callback_group=self.group)
        self.create_subscription(String, "/safety/state", self.on_safety, latched, callback_group=self.group)
        self.create_subscription(String, "/safety/last", lambda m: setattr(self, "last_event", m.data),
                                 latched, callback_group=self.group)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, latched,
                                 callback_group=self.group)
        self.arm, self.arm_id, self.arm_result = None, 0, None
        self.pub_arm = self.create_publisher(String, "/arm/request", 10)
        self.create_subscription(String, "/arm/state", lambda m: setattr(self, "arm", json.loads(m.data)),
                                 latched, callback_group=self.group)
        self.create_subscription(String, "/arm/result", self.on_arm, 10, callback_group=self.group)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m),
                                 qos_profile_sensor_data, callback_group=self.group)
        skills.bind(RosRobot(self))
        agent.say = self.progress
        self.get_logger().info(f"에이전트 시작 (모델 {agent.MODEL}, 기록 {agent.LOG})")

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.amcl = (p.x, p.y, math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z))

    def on_arm(self, msg):
        got = json.loads(msg.data)
        if got["id"] == self.arm_id:
            self.arm_result = got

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
        if self.can_interrupt:           # 따라다니기를 끝내고 이어서 한다
            self.next = text
            self.interrupt.set()
            return
        if not self.busy.acquire(blocking=False):
            self.report("지금 다른 일을 하고 있다. 끝난 뒤에 다시 말해 주세요. (멈추려면 '멈춰')")
            return
        threading.Thread(target=self.run, args=(text,), daemon=True).start()

    def check_alarm(self):
        """알람 시각이 다가오면 깨우러 간다. 다른 일을 하는 중이면 끝날 때까지 다음 초에 다시 본다.
        알람이 있는지는 busy를 잡지 않고 본다. 잡고 보면 그 순간 온 명령을 '다른 일을 하고 있다'며 버린다.
        PC가 잠깐 멈췄다 풀리면 밀린 확인과 명령이 함께 실행되어, 그때 온 명령 33개 중 25개를 버렸다(2026-12-31 시험)."""
        if self.busy.locked() or self.pose_missing() or not assist.ready_alarms() or not self.busy.acquire(blocking=False):
            return
        if t := assist.due():
            threading.Thread(target=self.run, args=(f"[알람] {t:%H:%M}에 깨우기", planner.wake_order(t)), daemon=True).start()
        else:
            self.busy.release()

    def pose_missing(self):
        return self.amcl is None

    def run(self, text, order=None):
        try:
            self.report(f"명령: {text}")
            self.report("로봇> " + (planner.execute(text, order) if order else planner.work(text)))
            while self.next:
                text, self.next = self.next, None
                if any(w in text for w in ("됐어", "됐다", "따라오지")):      # 따라다니기만 끝낸다
                    break
                self.report(f"명령: {text}")
                self.report("로봇> " + planner.work(text))
        except Exception as e:           # LLM 연결 실패 등
            self.report(f"로봇> 오류: {type(e).__name__}: {e}")
            agent.log("error", text=text, error=repr(e))
        finally:
            self.answers = None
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
