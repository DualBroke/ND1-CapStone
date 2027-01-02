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
import re
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from . import agent, assist, care, fall, fire, order, pace, planner, rehearse, skills, when
from . import fire_model as fm
from .demo_time import datetime
from .human_model import HEAD
from .map_check import THROUGH_MAX, MapCheck
from .overhead import Overhead
from .paths import robot_name
from .person import Seer, blobs, people
from .speaker import seconds
from .stopwords import is_resume, is_stop
from .things import known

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
        self.follow_path = ActionClient(node, FollowPath, "follow_path", callback_group=g)
        self.human = robot_name() == "human"               # 예행연습과 머리 센서는 사람형 로봇에서만 쓴다
        there = fire.home()["furniture"]
        self.field = rehearse.Field(self.map, there) if self.human else None
        self.over_head = Overhead(self.map, furniture=there)
        self.route, self.plan, self.job, self.own_steps = None, None, "", None
        self.in_front = self.rethink = False
        self.in_way = None                       # 데려갈 사람이 하나뿐인 길목에 서 있으면 그 자리
        self.guiding, self.want = False, pace.choose()      # 사람을 데려가는 중인가, 지금 바라는 속도 (pace.py)
        self.asks, self.stuck, self.close = [], False, False      # 비켜 달라고 말한 시각들, 여러 번 말해도 안 비킨다, 앞의 사람에게 너무 가까워졌다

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

    def frame(self, name, stamp=None):
        """지도에서 본 name의 (x, y, yaw). stamp를 주면 센서가 잰 그때의 자리 (PC가 바쁘면 그사이 로봇이 움직여, 지금 자리로 셈하면 없는 물건이 생긴다)"""
        try:
            t = self.node.tf.lookup_transform("map", name, Time.from_msg(stamp) if stamp else Time()).transform
        except Exception:
            if not stamp:
                raise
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
                got.append(self.map.through(self.frame(m.header.frame_id, m.header.stamp), m.ranges, m.angle_min, m.angle_increment))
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

    # ---------- 예행연습한 길 (rehearse.py) ----------
    def imagine(self, to, person=False, end=None):
        """지금 자리에서 to까지 가는 길들을 머릿속으로 해 보고 고른 결과. 5초 안에 다시 물으면 같은 것을 준다"""
        me = self.pose()
        if self.field is None or me is None or math.dist(me[:2], to) < 1.0:
            return None
        key = (round(to[0], 1), round(to[1], 1), person, len(self.hazards()))
        if self.plan and self.plan[0] == key and time.time() - self.plan[1] < 5.0:
            return self.plan[2]
        things, who, self.in_way = list(self.hazards()), None, None
        if not person:                          # 사람과, LiDAR에만 보이는 낮은 물건도 비켜 간다
            if (who := self.person_at() if not self.node.person_left else None) and self.now() - self.node.person[2] < 120:
                things.append({"x": who[0], "y": who[1], "r": 0.25, "low": 0.0, "high": 1.7})
            low = [{"x": b[0], "y": b[1], "r": max(0.2, b[2] / 2 + 0.05), "low": 0.0, "high": 0.4} for b in assist.objects(self, me, 3.0)
                   if not any(x0 - 0.15 < b[0] < x1 + 0.15 and y0 - 0.15 < b[1] < y1 + 0.15 for x0, x1, y0, y1 in self.over_head.furniture)
                   and not (who and math.dist(b[:2], who) < 0.4)]            # 그 사람의 다리
            things = [h for h in things + low if min(math.dist((h["x"], h["y"]), me[:2]), math.dist((h["x"], h["y"]), to)) > 0.55]
        elif self.person_at() and self.now() - self.node.person[2] < 5 and 0.4 < (d := math.dist(self.person_at(), me[:2])) < 2.5:
            who = self.person_at()              # 데려갈 사람이 갈 길에 서 있을 수 있다: 돌아서 앞장선다
            things.append({"x": who[0], "y": who[1], "r": min(0.25, d - 0.25), "low": 0.0, "high": 1.7, "self": True})
        tall = fire.home()["person"]["height"]
        top = min(pace.FAST if self.hurry() else pace.USUAL, pace.CUP if (self.node.arm or {}).get("tray") == "cup" else 9.0)
        plan = rehearse.trip(self.field, me[:2], to, things, person, tall, yaw=me[2], end=end, top=top)
        if who and (plan is None or plan["ways"][plan["pick"]]["rate"] < 0.2):      # 사람이 하나뿐인 길에 서 있다: 비켜 달라고 하고, 비키면 간다
            other = [h for h in things if math.dist((h["x"], h["y"]), who) > 0.5]
            free = rehearse.trip(self.field, me[:2], to, other, person, tall, yaw=me[2], end=end, top=top)
            if free and free["ways"][free["pick"]]["rate"] > 0.5:
                self.in_way = who if person else None
                self.node.get_logger().info(f"길목에 사람이 있음: 로봇 {[round(v, 2) for v in me]}, 사람 {[round(v, 2) for v in who]}, 성공률 {plan and plan['ways'][plan['pick']]['rate']}, 물건 {[(round(h['x'], 2), round(h['y'], 2), round(h['r'], 2)) for h in things]}")
                plan = free
                person or self.ask_way(lambda: math.dist(self.node.person[:2], who) > 0.5 or self.now() - self.node.person[2] > 2.0)
        if plan and plan["ways"][plan["pick"]]["rate"] < 0.5:
            w = plan["ways"][plan["pick"]]
            self.node.get_logger().info(f"예행연습: 어느 길도 잘 안 됨 {w['rate']:.2f}, 주로 {w['why']} {w['worst']}, 물건 {[(round(h['x'], 2), round(h['y'], 2), round(h['r'], 2), h['low'], h['high']) for h in things]}")
        self.plan = key, time.time(), plan
        if plan:
            self.route = plan["ways"][plan["pick"]]["path"]
            self.brain(rehearsal={**plan, "person": person})
        return plan

    def draw_out(self, to, watch):
        """데려갈 사람이 하나뿐인 길목에 서 있다: 넓은 자리로 물러나 불러낸 뒤, 돌아서 앞장선다"""
        me, who = self.pose()[:2], self.in_way
        spot = rehearse.lure(self.field, me, who, to)
        self.plan = self.in_way = None
        if spot is None:                         # 막다른 곳이라 물러날 자리가 없다: 사람이 물러나야 나갈 수 있다
            self.tell("제가 나갈 수 있게 뒤로 조금 물러나 주세요.")
            self.in_front = True                 # 앞으로 물러난 사람을 뒤처진 것으로 보고 기다리지 않게 (assist.Escort)
            start = self.begin()
            while not self.over(start, 12.0) and math.dist(self.node.person[:2], who) < 0.7 and not self.node.urgent:
                watch()
                time.sleep(0.1)
            time.sleep(1.0)
            self.node.get_logger().info(f"길목의 사람에게 물러나 달라고 함: 사람 {[round(v, 2) for v in who]} -> {[round(v, 2) for v in self.node.person[:2]]}")
            return
        self.tell("제 쪽으로 조금 나와 주세요. 제가 돌아서 앞장설게요.")

        def goal(_trace):
            g = NavigateToPose.Goal()
            g.pose = self.stamped(*spot, math.atan2(spot[1] - me[1], spot[0] - me[0]))
            return g
        code, detail, _ = self.drive(self.to_pose, goal, 25.0, watch=watch, end=spot)
        start = self.begin()
        while code == "SUCCEEDED" and not self.over(start, 6.0) and math.dist(self.node.person[:2], self.pose()[:2]) > 1.0:
            watch()                              # 다 나올 때까지
            time.sleep(0.1)
        self.node.get_logger().info(f"길목의 사람을 불러냄: {code} {detail}, 로봇 {[round(v, 2) for v in self.pose()[:2]]}, 사람 {[round(v, 2) for v in self.node.person[:2]]}")

    def ask_way(self, moved, sec=8.0):
        """비켜 달라고 하고 moved()가 될 때까지 기다린다. 비켰으면 True. 2분 안에 다섯 번 말해도 길이 안 나면 stuck: 그만 조른다"""
        now = self.now()
        self.asks = [t for t in self.asks if now - t < 120]
        if not self.asks or now - self.asks[-1] > 8.0:
            if len(self.asks) >= 5:
                self.asks, self.stuck = [], True
                return False
            self.asks.append(now)
            self.tell("지나갈게요. 조금만 비켜 주세요.")
        start = self.begin()
        while not self.over(start, sec) and not self.node.urgent and self.safety()["level"] != "STOP":
            if moved():
                return True
            time.sleep(0.1)
        return False

    def hurry(self):
        """불이 났거나 사람을 도우러 가는 중인가"""
        return self.node.urgent or self.node.busy.locked() and self.job.startswith(("[화재]", "[도움]"))

    def set_pace(self):
        """지금 상황에서 바라는 속도를 정해 safety_guard로 보낸다 (0.2초마다)"""
        me, p, d = self.pose(), self.node.person, None
        if me is None:
            return
        if p and self.now() - p[2] < 2.0 and not self.node.person_left:
            a = math.remainder(math.atan2(p[1] - me[1], p[0] - me[0]) - me[2], 2 * math.pi)
            d = math.dist(p[:2], me[:2])
            d = d if self.guiding or abs(a) < math.pi / 2 else None      # 등 뒤의 사람에게서 멀어질 때는 늦추지 않는다
        pts, route = np.array([me[:2]]), self.route
        if route is not None and len(route):    # 앞으로 0.9 m 동안 지날 자리
            k = int(np.hypot(*(route - pts[0]).T).argmin())
            pts = np.concatenate([pts, route[k:k + 10]])
        clear = float(self.field.clear(pts[:, 0], pts[:, 1]).min())
        for h in self.hazards():
            clear = min(clear, float(np.hypot(*(pts - [h["x"], h["y"]]).T).min()) - h["r"]) if h["low"] < 1.6 else clear
        self.want = pace.choose(self.hurry(), (d or 0.0) if self.guiding else None, d, (self.node.arm or {}).get("tray") == "cup", clear)
        self.node.pub_pace.publish(String(data=json.dumps(self.want, ensure_ascii=False)))

    def too_close(self, near=0.50):
        """가는 쪽에 사람이 너무 가까이 있는가. 몸(반지름 0.22 m)과 사람(0.16 m)이 닿기 전에 멈추려고 본다.
        LiDAR의 근접 정지는 정면만 보아서, 사람 옆을 스치듯 지날 때는 걸리지 않는다"""
        p, me = self.node.person, self.pose()
        if not p or not me or self.now() - p[2] > 0.6:
            return False
        a = math.remainder(math.atan2(p[1] - me[1], p[0] - me[0]) - me[2], 2 * math.pi)
        near += 0.4 * max(0.0, self.want["v"] - pace.BASE)      # 빠를수록 일찍 멈춘다
        return math.dist(p[:2], me[:2]) < near and abs(a) < math.radians(80)

    def ahead(self, look):
        self.close = self.too_close()
        return "REDO" if self.close else self.blocked_ahead() if look else "GO"

    def blocked_ahead(self, known=[None, 0.0]):
        """따라가는 길 앞쪽 1.6 m에 새 물건이나 사람이 나타났는가 (0.3초에 한 번, 두 번 이어서 보일 때)"""
        if self.route is None or time.time() - known[1] < 0.3:
            return "GO"
        known[1], me = time.time(), self.pose()
        k = int(np.hypot(*(self.route - np.array(me[:2])).T).argmin())
        front, end = self.route[k:k + 17], self.route[-1]
        hit = next((b[:2] for b in assist.objects(self, me, 2.2) if np.hypot(*(front - np.array(b[:2])).T).min() < rehearse.BODY + b[2] / 2 + 0.03 and math.dist(b[:2], end) > 0.55
                    and not any(x0 - 0.15 < b[0] < x1 + 0.15 and y0 - 0.15 < b[1] < y1 + 0.15 for x0, x1, y0, y1 in self.over_head.furniture)), None)
        again = hit is not None and known[0] is not None and math.dist(hit, known[0]) < 0.35
        known[0] = hit
        return "REDO" if again else "GO"

    def along(self, x, y, yaw, timeout, person, watch=None):
        """고른 길을 그대로 따라간다(FollowPath). 길이 막히거나 안 되면 Nav2가 스스로 길을 찾게 한다"""
        plan = self.imagine((x, y), person, yaw) if self.human else None
        if self.stuck:
            return "PERSON_BLOCKS", ""
        for _ in range(2):
            if self.in_way:
                self.draw_out((x, y), watch)
                plan = self.imagine((x, y), person, yaw)
        self.in_way = None
        t0, code, detail = self.now(), "NAV_FAILED", ""
        if plan and plan["ways"][plan["pick"]]["rate"] > 0.2:
            route = self.route

            def goal(_trace):
                me = self.pose()
                k = int(np.hypot(*(route - np.array(me[:2])).T).argmin())
                left = route[min(k + 1, len(route) - 1):]
                g = FollowPath.Goal(controller_id="FollowPath", goal_checker_id="general_goal_checker")
                g.path = Path()
                g.path.header = self.stamped(0, 0, 0).header
                for i, (px, py) in enumerate(left):
                    a = math.atan2(left[i + 1][1] - py, left[i + 1][0] - px) if i + 1 < len(left) else yaw
                    g.path.poses.append(self.stamped(px, py, a))
                return g
            code, detail, _ = self.drive(self.follow_path, goal, timeout, watch=watch, end=(x, y))
            if person and code == "NAV_FAILED" and self.rethink:      # 사람이 앞을 스쳐 지나가면 막힌 것으로 본다. Nav2는 사람의 머리를 모르니 먼저 한 번 더 고른다
                self.rethink = False
                self.node.get_logger().info(f"고른 길이 막혀 다시 고른다 (자리 {[round(v, 2) for v in self.pose()]})")
                time.sleep(1.5)
                return "REDO", ""
        if code in ("NAV_FAILED", "GOAL_REJECTED", "OBSTACLE_STOP"):
            def goal2(_trace):
                g = NavigateToPose.Goal()
                g.pose = self.stamped(x, y, yaw)
                return g
            if plan:
                self.node.get_logger().info(f"고른 길을 그대로 갈 수 없어 Nav2가 다시 찾는다 ({code} {detail}, 자리 {[round(v, 2) for v in self.pose()]}, 여유 {float(self.field.clear(*self.pose()[:2])):.2f})")
            self.route = None
            code, detail, _ = self.drive(self.to_pose, goal2, max(10.0, timeout - (self.now() - t0)), watch=watch, end=(x, y))
        if plan and code not in ("REDO", "FIRE", "E_STOP", "SAFETY_STOP"):
            self.note("trip" + ("_person" if person else ""), plan, code == "SUCCEEDED", self.now() - t0)
        self.route = None if code != "REDO" else self.route
        return code, detail

    def note(self, kind, plan, ok=None, sec=0.0):
        """예상과 실제를 견줄 수 있게 남긴다. 상황판에도 보낸다"""
        if ok is not None:
            row = rehearse.remember(kind, self.job, plan, ok, sec)
            self.brain(compare=[*self.node.brain.get("compare", [])[-19:], {k: row[k] for k in ("kind", "rate", "sec", "lo", "hi", "ok", "real")}])

    def thought(self):
        return self.node.brain.get("rehearsal")

    def brain(self, **kw):
        """머릿속(하는 일, 예행연습, 불, 본 물건)을 상황판으로 보낸다"""
        def plain(v):
            if isinstance(v, dict):
                return {k: plain(x) for k, x in v.items()}
            if isinstance(v, (list, tuple)):
                return [plain(x) for x in v]
            return v.tolist() if isinstance(v, (np.ndarray, np.generic)) else v
        if "steps" in kw and "fire" in kw:
            self.own_steps = kw["steps"]
        self.node.brain.update(plain(kw), at=time.time())
        self.node.pub_brain.publish(String(data=json.dumps(self.node.brain, ensure_ascii=False)))

    # ---------- 머리 센서, 열화상, 온도, 소화기 (사람형 로봇) ----------
    def hazards(self):
        return self.node.hazards

    def temps(self):
        return dict(self.node.temps)

    def growth(self, room, site):
        return self.node.watch.growth(room, site) if self.node.temps and site else (30.0, fm.ALPHA["medium"])

    def thermal(self):
        """머리의 열화상 센서 (가장 뜨거운 온도, 그쪽 방향)"""
        h = self.node.heat
        return (h["hot"], h["bearing"]) if h else (fm.T0, 0.0)

    def wait_heat(self, timeout):
        old, end = self.node.heat, time.time() + timeout
        while self.node.heat is old and time.time() < end:
            time.sleep(0.02)

    def valve(self):
        """소화기의 전자 밸브가 무선으로 알린 상태 {"open", "left": 남은 시간 [초]}. 2초 넘게 답이 없으면 None"""
        v = self.node.valve
        return v[1] if v and time.time() - v[0] < 2.0 else None

    def spray(self, on):
        self.node.pub_spray.publish(String(data=json.dumps({"on": bool(on)})))

    def saw(self, xy):
        """안내하거나 따라가며 이어서 보고 있는 사람의 자리"""
        self.node.person, self.node.person_left, self.node.person_sure = (float(xy[0]), float(xy[1]), self.now()), False, True

    def person_at(self, sure=False):
        """사람을 마지막으로 본 자리. 10분이 지났거나 본 적이 없으면 None. sure: 머리 센서로 키까지 확인한 사람만"""
        p = self.node.person
        return p[:2] if p and self.now() - p[2] < 600 and (self.node.person_sure or not sure) else None

    def fresh(self):
        """사람을 지금 보고 있는가"""
        return self.node.person is not None and self.now() - self.node.person[2] < 3.0

    def lying(self):
        """쓰러진 사람이 아직 누워 있는가. 모르면 None"""
        return self.node.falls.lying(self.now(), self.pose()) if self.node.falls else None

    def in_bed(self):
        """침대에 사람이 누워 있는가: 침대 쪽을 보고, 매트리스보다 높이 솟은 것을 센다 (침대 머리판 쪽은 뺀다)"""
        for name, x0, x1, y0, y1 in known():
            if name == "침대":
                self.face((x0 + x1) / 2, (y0 + y1) / 2)
                time.sleep(1.5)
                p = self.node.head_pts
                ok = (p[:, 0] > x0 + 0.1) & (p[:, 0] < x1 - 0.1) & (p[:, 1] > y0 + 0.3) & (p[:, 1] < y1 - 0.05) & (p[:, 2] > 0.50) & (p[:, 2] < 0.85)
                return bool(ok.sum() >= 4)
        return False

    def beside(self, x, y, yaw, timeout):
        """쓰러진 사람 곁으로 간다. 비켜 달라고 하지 않고 Nav2가 찾은 길로 바로 간다. 사람의 몸은 LiDAR에 보여 길에서 빠진다"""
        def goal(_trace):
            g = NavigateToPose.Goal()
            g.pose = self.stamped(x, y, yaw)
            return g
        return self.drive(self.to_pose, goal, timeout, end=(x, y))[:2]

    def notice(self, text):
        self.node.report(text)
        self.brain(notice=text)

    def urgent(self):
        return self.node.urgent

    def spin(self, off, timeout=6.0, tol=0.05, sec=None):
        """제자리에서 돈다. off(): 남은 각도 [rad] 또는 None. sec를 주면 그 시간만"""
        start, top = self.begin(), 0.9 * self.want["w"]
        if skills.slippery_at(*self.pose()[:2], 0.2):      # 젖은 바닥에서는 도는 것도 천천히
            top, timeout = 0.35, 2.5 * timeout
        while not self.over(start, sec or timeout):
            s, a = self.safety(), off()
            if a is None or abs(a) < tol and sec is None or s["level"] in ("STOP", "FAULT") and s["latched"]:
                break
            w = Twist()
            w.angular.z = 0.0 if abs(a) < tol else math.copysign(min(top, 0.15 + 1.6 * abs(a)), a)
            self.node.pub_vel.publish(w)
            time.sleep(0.05)
        for _ in range(1 if sec else 4):       # 한 번만 보내면 빠질 때가 있고, 그러면 계속 돈다
            self.node.pub_vel.publish(Twist())
            time.sleep(0.0 if sec else 0.05)

    def face(self, x, y, go=lambda: True):
        """(x, y) 쪽으로 돈다. go()가 False가 되면 그만둔다"""
        self.spin(lambda: None if not go() else math.remainder(math.atan2(y - self.pose()[1], x - self.pose()[0]) - self.pose()[2], 2 * math.pi))

    def meet(self):
        """급할 때: 사람을 방금 보지 못했으면 곁에 다리처럼 보이는 것을 하나씩 돌아보고, 키까지 맞으면 사람으로 잡는다"""
        n, me = self.node, self.pose()[:2]
        def found():
            return n.person is not None and n.person_sure and not n.person_left and self.now() - n.person[2] < 2.0
        legs = sorted((math.dist(p[:2], me), p[:2]) for p in self.people() if p[2])
        for d, xy in legs[:3]:
            if found() or d > 3.0:
                break
            self.face(*xy)
            t = self.begin()
            while not found() and not self.over(t, 1.2):
                time.sleep(0.05)

    def turn(self, brief=False, search=False):
        """가장 뜨거운 쪽으로 몸을 돌린다. search: 안 보이면 좌우로 둘러본다"""
        if search:
            yaw = self.pose()[2]
            for a in (0.9, -0.9):
                if self.thermal()[0] < 45:
                    self.spin(lambda a=a: None if self.thermal()[0] >= 45 else math.remainder(yaw + a - self.pose()[2], 2 * math.pi))
        self.spin(lambda: self.thermal()[1] if self.thermal()[0] > 45 else 0.0, tol=0.04, sec=0.25 if brief else None)

    def navigate(self, x, y, yaw, timeout):
        if self.human:
            redo, tight, self.stuck = 0, 0, False      # 길 앞에 새 물건이 나타나면 머릿속으로 다시 해 보고 길을 고친다
            while True:
                code, detail = self.along(x, y, yaw, timeout, False, lambda: self.ahead(redo < 3))
                legs = [p[:2] for p in self.people() if p[2] and math.dist(p[:2], self.pose()[:2]) < 2.6]
                if code == "NAV_FAILED" and tight < 2 and legs:
                    self.plan, tight = None, tight + 1      # 길이 없는데 가까이에 사람 다리가 보인다: 그 사람이 막고 있을 것이다
                    self.ask_way(lambda: all(math.dist(p[:2], q) > 0.6 for p in self.people() for q in legs))
                    if self.stuck:
                        return "PERSON_BLOCKS", ""
                    continue
                if code != "REDO":
                    return code, detail
                self.plan = None
                if not self.close:
                    redo += 1
                    continue
                tight += 1                     # 사람과 닿을 만큼 가깝다: 물러나서 비켜 달라고 한다
                if tight > 3:
                    return "OBSTACLE_STOP", "사람이 비키지 않았어요"
                if s := self.back_off(0.25, 0.12):
                    return stop_code(s), s["reason"]
                self.ask_way(lambda: math.dist(self.node.person[:2], self.pose()[:2]) > 1.0, 4.0)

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
            return "GOAL_REJECTED", "Nav2 액션 서버가 없어요", []
        trace, start, last_rec = [], self.begin(), 0.0
        while True:                                     # 근접 정지 뒤 다시 보낼 때 되돌아온다
            g = make_goal(trace)
            if g is None:
                return "SUCCEEDED", "", trace
            sent = client.send_goal_async(g)
            if not wait(sent, 10.0) or not sent.result().accepted:
                return "GOAL_REJECTED", "목표가 거부되었어요", trace
            handle = sent.result()
            result = handle.get_result_async()
            obstacle = held = False
            while True:
                now = time.time()
                if record and now - last_rec >= 0.1 and (p := self.pose()):
                    trace.append(p[:2])
                    last_rec = now
                s = self.safety()
                if self.node.urgent:                    # 불이 났다: 하던 일을 멈춘다
                    handle.cancel_goal_async()
                    wait(result, 3.0)
                    return "FIRE", "", trace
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
                if watch and (w := watch()) != "GO":
                    handle.cancel_goal_async()
                    wait(result, 3.0)
                    if w == "REDO":
                        return "REDO", "", trace
                    t0 = self.begin()
                    while (w := watch()) == "WAIT":
                        s = self.safety()
                        if s["level"] in ("STOP", "FAULT") and s["latched"]:
                            return stop_code(s), s["reason"], trace
                        if self.node.urgent:
                            return "FIRE", "", trace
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
            what = s.get("what")
            self.node.report(f"{what} 앞이라 멈췄어요. 잠시 뒤 다른 길을 찾을게요." if what else "앞에 장애물이 있어 멈췄어요. 비키기를 기다릴게요.")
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
                return "OBSTACLE_STOP", f"앞에 있는 것: {what}" if what else "장애물이 비키지 않았어요", trace
            self.node.report("앞이 비었어요. 다시 출발할게요." if what else "장애물이 비켰어요. 다시 출발할게요.")

    def creep(self, dist, speed=0.10):
        """몸이 보는 쪽으로 dist만큼 천천히 나아간다. 속도는 안전 감시를 거친다"""
        at, start = self.pose()[:2], self.begin()
        while not self.over(start, 8.0) and math.dist(self.pose()[:2], at) < dist and self.safety()["level"] not in ("STOP", "FAULT"):
            w = Twist()
            w.linear.x = speed
            self.node.pub_vel.publish(w)
            time.sleep(0.05)
        for _ in range(4):
            self.node.pub_vel.publish(Twist())
            time.sleep(0.05)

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
        got = n.arm_result or {"code": "NO_ARM", "detail": f"{timeout:.0f}초 동안 답이 없어요"}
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

    def enough(self):
        """대답을 다 들었다. 이 뒤의 말은 새로 시키는 말이다"""
        self.node.answers = None

    def later(self, text):
        """하는 일을 마친 뒤에 할 부탁"""
        self.node.put_off(text)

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
            return self.seer.points(m.ranges, m.angle_min, m.angle_increment, self.frame(m.header.frame_id, m.header.stamp), near)
        except Exception:                      # 스캔이나 TF가 아직 없음
            return []

    def people(self, near=False):
        """사람 다리처럼 보이는 것. 사람형 로봇의 집에서는 늘 있는 가구의 자리를 뺀다"""
        return [p for p in people(self.strange(near)) if not self.human or not any(x0 < p[0] < x1 and y0 < p[1] < y1 for x0, x1, y0, y1 in self.over_head.furniture)]

    def clearance(self):
        """앞·오른쪽·뒤·왼쪽으로 처음 닿는 것까지의 거리 (각각 40도 안의 가장 가까운 값)"""
        m, out = self.node.scan, {}
        for k, a in (("앞", 0.0), ("오른쪽", -math.pi / 2), ("뒤", math.pi), ("왼쪽", math.pi / 2)):
            out[k] = min((r for i, r in enumerate(m.ranges) if m.range_min < r < m.range_max and
                          abs(math.remainder(m.angle_min + i * m.angle_increment - a, 2 * math.pi)) < 0.35), default=9.0)
        return out

    def escort(self, x, y, yaw, timeout, watch):
        self.guiding = True
        try:
            return self.lead(x, y, yaw, timeout, watch)
        finally:
            self.guiding = False

    def lead(self, x, y, yaw, timeout, watch):
        if self.human:
            self.stuck, self.in_front, self.rethink = False, False, True
            for _ in range(5):                 # 길 옆에서 새 물건을 볼 때마다 길을 다시 고른다
                code, detail = self.along(x, y, yaw, timeout, True, watch)
                if code != "REDO":
                    return code, detail
                self.plan = None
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
                if node.urgent:
                    halt()
                    return "FIRE", ""
                if not self.wait_scan(1.0):
                    continue
                now, me = self.now(), self.pose()
                e.track.update(self.people(near=True), now)
                unseen, d = now - e.track.seen, math.dist(me[:2], e.track.xy)
                e.gaps.append(d)
                if unseen < 0.3:
                    self.saw(e.track.xy)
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
                    if s["level"] in ("STOP", "FAULT") and s["latched"] or self.node.urgent:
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
        self.waiting = []                # 지금 하는 일을 마친 뒤에 할 부탁들
        self.mute = os.environ.get("CAPSTONE_MUTE") == "1"
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub_report = self.create_publisher(String, "/robot/report", 10)
        self.pub_say = self.create_publisher(String, "/robot/say", 10)
        self.pub_llm = self.create_publisher(String, "/robot/llm", 10)
        self.create_timer(1.0, self.check_alarm, callback_group=self.group)
        self.create_timer(20.0, self.check_reminders, callback_group=self.group)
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
        # 사람형 로봇: 머리 센서, 방 온도, 열화상, 소화기, 머릿속(상황판)
        self.brain, self.hazards, self.temps, self.heat, self.person = {}, [], {}, None, None
        self.person_left = self.person_sure = False      # 마지막으로 본 자리에 가 보니 없다, 키까지 확인했다
        self.calling = False             # 도와 달라는 말을 듣고 하던 일을 멈추는 중
        self.watch, self.urgent, self.alarm_until, self.reminded = fm.Watch(), False, 0.0, set()
        self.pub_brain = self.create_publisher(String, "/robot/brain", latched)
        self.pub_spray = self.create_publisher(String, "/robot/spray", 10)
        self.valve = None                # (받은 때, 소화기 밸브의 상태)
        self.create_subscription(String, "/extinguisher/state", lambda m: setattr(self, "valve", (time.time(), json.loads(m.data))), 10, callback_group=self.group)
        self.pub_pace = self.create_publisher(String, "/robot/pace", 10)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(PointCloud2, "/head_points", self.on_head, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initial, 10)      # on_head와 같은 묶음: 함께 돌지 않는다
        self.create_subscription(String, "/home/temperature", self.on_temps, 10, callback_group=self.group)
        self.create_subscription(String, "/head/thermal", lambda m: setattr(self, "heat", json.loads(m.data)), 10, callback_group=self.group)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m),
                                 qos_profile_sensor_data, callback_group=self.group)
        self.robot = RosRobot(self)
        c = fall.conf()
        self.falls = fall.Watch(self.robot.seer, [*self.robot.over_head.furniture, *c["fall"]["lie_ok"]]) if self.robot.human and c["fall"]["watch"] else None
        self.checkin, self.fell_at, self.behind, self.head_pts = c["checkin"], -1e9, 0, np.zeros((0, 3))
        self.peek = False                # 낯선 것을 돌아보는 중
        self.at, self.settled = None, -1e9      # 로봇의 마지막 자리, 위치를 새로 잡은 뒤 이때까지는 보지 않는다
        self.met = None                  # 사람을 마지막으로 보거나 들은 때
        if self.robot.human:
            self.create_timer(0.2, self.robot.set_pace, callback_group=self.group)
        skills.bind(self.robot)
        agent.say, agent.timed = self.progress, self.llm_time
        self.get_logger().info(f"에이전트 시작 (모델 {agent.MODEL}, 기록 {agent.LOG})")

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.amcl = (p.x, p.y, math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z))

    def on_arm(self, msg):
        got = json.loads(msg.data)
        if got["id"] == self.arm_id:
            self.arm_result = got

    def on_initial(self, _):
        """로봇의 위치를 새로 알려 주었다(RViz의 2D Pose Estimate나 시험 도구): 틀린 위치로 적어 둔 물건과 사람을 잊고 1초 쉰다.
        제자리에서 방향만 틀어져 있었으면 옮겨 간 거리로는 알 수 없다"""
        self.robot.over_head.cells.clear()
        self.person, self.person_sure, self.peek, self.settled = None, False, False, self.robot.now() + 1.0

    def on_head(self, msg):
        """머리 센서의 점에서 LiDAR가 못 보는 물건을 찾는다. 사람(다리)이 있는 곳은 뺀다"""
        r = self.robot
        try:
            pose = r.frame("head_link", msg.header.stamp)
        except Exception:                      # TF가 아직 없음
            return
        who = [p[:2] for p in r.people(near=True)]
        old, now, me = self.person, r.now(), r.pose()
        pts = np.frombuffer(bytes(msg.data), np.float32).reshape(-1, msg.point_step // 4)[:, :3]
        if me and self.at and math.dist(me[:2], self.at) > 0.5:      # 위치를 새로 잡았다: 전에 본 사람의 자리는 틀린 좌표다. 스캔과 위치가 맞을 때까지 1초 쉰다
            self.person, self.person_sure, self.peek, self.settled = None, False, False, now + 1.0
            old = None
        self.at = me[:2] if me else self.at
        if 0 < self.settled - now < 1.5:
            return
        c, s = math.cos(pose[2]), math.sin(pose[2])
        if self.falls and me and now - self.fell_at > 0.3 or now < self.fell_at:
            self.fell_at, p = now, pts[np.isfinite(pts).all(1)]
            self.head_pts = np.stack([pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1], HEAD[2] + p[:, 2]], 1)
            if body := self.falls.add(now, self.head_pts, me):
                self.on_fall(body)
        up = pts[np.isfinite(pts).all(1) & (pts[:, 2] > 1.1 - HEAD[2]) & (pts[:, 2] < 1.95 - HEAD[2])]
        high = r.seer.off_wall(np.stack([pose[0] + c * up[:, 0] - s * up[:, 1], pose[1] + s * up[:, 0] + c * up[:, 1]], 1))      # 받침 뒤의 벽을 사람의 키로 세지 않는다
        # 화분이나 의자 다리도 LiDAR에는 사람 다리처럼 보인다. 마지막으로 본 자리에서 이어지는 것은 같은 사람으로 치고,
        # 그 자리에서 3초 넘게 못 봤으면 머리 센서로 보아 키가 사람만 한 것을 새로 사람으로 잡는다
        if old and not self.person_sure and now - old[2] > 3.0:
            old = None                         # 키를 확인하지 못한 채 안 보이게 됐다: 잘못 본 것일 수 있으니 거기에 매이지 않는다
        seen = [(math.dist(p[:2], old[:2] if old else me[:2]), p) for p in r.people() if p[2]]
        tall = [v for v in seen if (np.hypot(*(high - np.array(v[1][:2])).T) < 0.3).sum() >= 3]
        def short(v):                          # 머리 센서가 바라보는 쪽에 있는데 사람 키의 점이 없다: 화분이나 의자
            d = math.dist(pose[:2], v[1][:2])
            a = math.remainder(math.atan2(v[1][1] - pose[1], v[1][0] - pose[0]) - pose[2], 2 * math.pi)
            return 0.8 < d < 2.8 and abs(a) < math.radians(30) and v not in tall
        if not (old and self.person_sure):
            seen = [v for v in seen if not short(v)]
        near = [v for v in seen if v[0] < (min(1.5, 0.6 + 0.6 * (now - old[2])) if old and not self.person_left and now - old[2] < 120 else 2.5)]
        if tall and (old is None or now - old[2] > 3.0 or not self.person_sure):
            near = tall
        if near:
            sure = min(near) in tall or bool(old and self.person_sure and not self.person_left)
            if sure and (not self.person_sure or old is None or math.dist(min(near)[1][:2], old[:2]) > 1.0):
                self.get_logger().info(f"사람을 봄: ({min(near)[1][0]:.2f}, {min(near)[1][1]:.2f}), 로봇 자리 {[round(v, 2) for v in pose]}")
            self.person_sure = sure
            self.met = now if sure else self.met
            self.person, self.person_left = (*map(float, min(near)[1][:2]), now), False
        elif old and now - old[2] > 1.5 and me and 0.4 < math.dist(me[:2], old[:2]) < 2.5 and r.map.open_line(me[:2], old[:2], 0.3):
            self.person_left = True                # 그 자리가 보이는데 사람이 없다
        if self.person and r.now() - self.person[2] < 3:
            who.append(self.person[:2])
        r.over_head.add(pts, pose, HEAD[2], who)
        new = r.over_head.things()
        if new != self.hazards:
            self.hazards = new
            r.brain(hazards=new)

    def on_temps(self, msg):
        """방 온도로 불을 알아챈다. LLM도, 하던 일도 기다리지 않는다"""
        self.temps, now = json.loads(msg.data), self.robot.now()
        found = self.watch.add(now, self.temps)
        if fire.last.get("on") and fire.last.get("site") and "fire" in self.brain:      # 상황판: 로봇이 셈한 불의 세기를 계속 새로
            self.robot.brain(fire={**self.brain["fire"], "q": round(self.watch.growth(fire.last["room"], fire.last["site"])[0], 1), "agent": fire.last.get("agent", 12.0)})
        if found and now > self.alarm_until and not self.urgent:
            self.alarm_until, self.urgent = now + 1e9, True
            room, why = found
            agent.log("fire_alarm", room=room, why=why, temps=self.temps)
            self.robot.tell(f"화재 경보! {skills.ko(room)} 온도가 " + ("빠르게 오르고 있어요." if why == "rate" else "너무 높아요."), volume=100)
            threading.Thread(target=self.fire, args=(room,), daemon=True).start()

    def fire(self, room):
        """하던 일이 멈추기를 기다렸다가 화재 대응을 시작한다"""
        self.interrupt.set()
        self.busy.acquire()
        self.urgent = False
        self.next = None
        self.waiting.clear()
        self.run(f"[화재] {'불이 났다는 말' if room == 'none' else skills.ko(room) + ' 경보'}", planner.fire_order(room))
        self.alarm_until = self.robot.now() + 60

    def help(self, text, todo):
        """하던 일이 멈추기를 기다렸다가 도우러 간다"""
        self.interrupt.set()
        self.busy.acquire()
        self.urgent = self.calling = False
        self.next = None
        if self.falls and self.falls.body and self.robot.now() - self.falls.body["t"] > 5:
            self.falls.body = None               # 전에 본 것
        self.run("[도움] " + text, todo)
        if self.falls:                           # 같은 자리를 바로 또 묻지 않는다
            self.falls.hush(self.robot.now())

    def on_fall(self, body):
        """바닥에 쓰러진 사람을 봤다. 하던 일을 멈추고 돕는다"""
        if self.calling or self.robot.job.startswith("[도움]") and self.busy.locked() or self.pose_missing():
            return
        self.get_logger().info(f"바닥에 누운 몸: {body}, 로봇 자리 {[round(v, 2) for v in self.robot.pose()]}")
        agent.log("fall", body=body)
        if self.urgent or self.robot.job.startswith("[화재]") and self.busy.locked():      # 불이 먼저다: 알리기만 한다
            self.robot.notice(f"[모의] 119 신고: 불이 난 집의 {fall.where(body['x'], body['y'])} 근처 바닥에 쓰러진 사람이 있음 (시연이라 실제로 걸지 않음)")
            self.falls.hush(self.robot.now())
            return
        self.calling = self.urgent = True
        threading.Thread(target=self.help, args=("바닥에 쓰러진 사람을 봄", planner.fall_order(body)), daemon=True).start()

    def glance(self):
        """쉬는 동안 LiDAR에 낯선 것이 나타나면 그쪽으로 한 번 돌아본다: 머리 센서는 앞만 보므로, 옆이나 뒤에서 쓰러지면 모른다"""
        r = self.robot
        if not self.falls or self.safety.get("latched") or not (me := r.pose()) or 0 < self.settled + 2 - r.now() < 4:
            return
        who = self.person[:2] if self.person and r.now() - self.person[2] < 3 else None      # 지금 보고 있는 사람
        pts = r.strange()
        spot = self.falls.hint([b for b in blobs(pts) if not who or math.dist(b[:2], who) > 0.6] + fall.spread(pts), me[:2], r.now())
        behind = who and self.person_sure and abs(math.remainder(math.atan2(who[1] - me[1], who[0] - me[0]) - me[2], 2 * math.pi)) > math.radians(45)
        self.behind = self.behind + 1 if behind and not self.busy.locked() else 0
        if not spot and self.behind >= 10:       # 아는 사람이 계속 등 뒤에 있다: 쉬는 동안은 그쪽을 보고 있는다
            spot, self.behind = who, 0
        back = who if self.person_sure and spot != who else None
        if spot and self.busy.acquire(blocking=False):
            self.get_logger().info(f"낯선 것 쪽으로 돌아봄: ({spot[0]:.2f}, {spot[1]:.2f})")
            self.peek = True                     # 그사이 시키는 말이 오면 바로 그만둔다 (on_command)

            def look():
                try:
                    go = lambda: self.peek and not self.urgent      # noqa: E731
                    r.face(*spot, go=go)
                    end = r.now() + 4.0          # 쓰러진 몸인지 알려면 3초는 봐야 한다
                    while back and go() and r.now() < end:
                        time.sleep(0.1)
                    if back:                     # 보던 사람 쪽으로 다시 돌아선다
                        r.face(*back, go=go)
                finally:
                    self.peek = False
                    self.busy.release()
            threading.Thread(target=look, daemon=True).start()

    def put_off(self, text):
        """바쁠 때 들은 부탁을 적어 둔다. 시키는 말이 아니면 넘긴다"""
        if self.waiting and re.search("취소|안 ?해도|하지 ?마|됐어", text):
            self.waiting.clear()
            self.robot.tell("네, 나중에 하기로 한 일은 지웠어요.")
        elif not care.request(text):
            self.report(f"(일하는 중에 들은 말이라 넘겼어요: {text})")
        elif len(self.waiting) >= 3:
            self.robot.tell("부탁하신 일이 밀려 있어요. 조금 뒤에 다시 말해 주세요.")
        else:
            self.waiting.append(text)
            self.robot.tell("네, 지금 하는 일을 마치고 할게요.")

    def on_safety(self, msg):
        self.safety = json.loads(msg.data)
        if self.waiting and self.safety["level"] in ("STOP", "FAULT") and self.safety.get("latched"):
            self.report(f"(멈췄으니 나중에 하기로 한 일 {len(self.waiting)}개도 지웠어요)")
            self.waiting.clear()

    def report(self, text):
        self.get_logger().info(text)
        if text.startswith("로봇> "):
            self.robot.brain(result=text[4:].strip())
        self.pub_report.publish(String(data=text))

    def progress(self, text):
        self.report(text)

    def llm_time(self, kind, text, sec, r):
        """LLM 응답 하나: 그래프(monitor)가 받는다"""
        self.pub_llm.publish(String(data=json.dumps({"kind": kind, "text": text, "sec": round(sec, 2), "read": r.prompt_eval_count or 0,
                                                     "wrote": r.eval_count or 0}, ensure_ascii=False)))

    def on_command(self, msg):
        text = msg.data.strip()
        self.met = self.robot.now()
        if not text or is_stop(text) or is_resume(text):
            return                       # 정지와 재개는 safety_guard가 처리한다
        if (q := order.quick(text)) and q["steps"][0][0] == "fire" and not self.urgent and self.alarm_until < self.robot.now():
            self.alarm_until, self.urgent = self.robot.now() + 1e9, True      # 사람이 불을 알렸다: 하던 일을 멈추고 바로 움직인다
            self.robot.tell("불이 났다고요? 바로 확인할게요.", volume=100)
            threading.Thread(target=self.fire, args=(order.quick_room(text),), daemon=True).start()
            return
        answering = self.answers is not None and self.robot.job.startswith("[화재]") and self.busy.locked()      # 대피한 사람에게 다친 데를 물었다
        if care.is_help(text) and not answering and not self.calling and not (self.robot.job.startswith("[도움]") and self.busy.locked()):
            if self.urgent or self.robot.job.startswith("[화재]") and self.busy.locked():
                self.robot.notice(f"[모의] 보호자 알림: 불이 난 중에 \"{text}\"라고 말씀하셨어요 (실제로 연락하지 않음)")
                return
            self.calling = self.urgent = True        # 넘어졌거나 아프다: 하던 일을 멈추고 간다
            threading.Thread(target=self.help, args=(text, planner.help_order(text)), daemon=True).start()
            return
        if when.asks_now(text):          # 시각은 하던 일을 멈추지 않고, 안전 정지 중에도, LLM 없이 바로 알려 준다
            said = when.now_spoken()
            agent.log("time", text=text, said=said)
            if self.robot.job.startswith("[화재]") and self.busy.locked():
                self.report("말> " + said)                           # 대피 안내가 밀리지 않게 화면에만 적는다
            else:
                self.robot.tell(said, ask=self.answers is not None)  # 묻던 중이면 이어서 대답을 듣는다
            return
        if self.answers is None and (said := care.reply(text)):      # 약을 먹었는지, 알람이 몇 시인지: 기록만 보고 바로 대답한다
            agent.log("reply", text=text, said=said)
            self.robot.tell(said)
            return
        if self.answers is not None:     # 되묻기에 대한 답
            self.answers.put(text)
            return
        if self.can_interrupt:           # 따라다니기를 끝내고 이어서 한다
            self.next = text
            self.interrupt.set()
            return
        if self.peek:
            self.peek = False
            free = self.busy.acquire(timeout=2.0)
        else:
            free = self.busy.acquire(blocking=False)
        if not free:
            self.put_off(text)
            return
        threading.Thread(target=self.run, args=(text,), daemon=True).start()

    def check_alarm(self):
        """알람 시각이 다가오면 깨우러 간다. 다른 일을 하는 중이면 끝날 때까지 다음 초에 다시 본다.
        알람이 있는지는 busy를 잡지 않고 본다. 잡고 보면 그 순간 온 명령을 '다른 일을 하고 있다'며 버린다.
        PC가 잠깐 멈췄다 풀리면 밀린 확인과 명령이 함께 실행되어, 그때 온 명령 33개 중 25개를 버렸다(2026-12-31 시험)."""
        if self.busy.locked() or self.pose_missing():
            return
        if not assist.ready_alarms():
            if self.waiting and self.busy.acquire(blocking=False):      # 바쁠 때 부탁한 일을 이제 한다
                threading.Thread(target=self.run, args=(self.waiting.pop(0),), daemon=True).start()
            elif not self.waiting:
                self.glance()
            return
        if not self.busy.acquire(blocking=False):
            return
        if t := assist.due():
            threading.Thread(target=self.run, args=(f"[알람] {t:%H:%M}에 깨우기", planner.wake_order(t)), daemon=True).start()
        else:
            self.busy.release()
        if assist.missed:
            self.robot.tell(f"{', '.join(when.spoken(t) for t in assist.missed)} 알람에 깨워 드리지 못했어요. 제가 꺼져 있었거나 다른 일을 하고 있었어요. 죄송해요.", volume=90)
            assist.missed.clear()

    def check_reminders(self):
        """일정이 다가오면 말로 알려 준다 (house.yaml의 remind분 전)"""
        now, ahead = datetime.now(), fire.home()["remind"]
        self.check_in(now)
        for t, what in assist.events(now.date()) if ahead else []:
            if not t:
                continue
            h, m = map(int, t.split(":"))
            left = h * 60 + m - now.hour * 60 - now.minute
            if 0 < left <= ahead and (now.date(), t, what) not in self.reminded:
                self.reminded.add((now.date(), t, what))
                self.robot.tell(f"{left}분 뒤에 {what} 일정이 있어요.")
            if -30 < left <= 0 and re.search("약(?!속)", what) and (now.date(), t, "지금") not in self.reminded and not self.pose_missing():
                self.take_time(what, (now.date(), t, "지금"))

    def check_in(self, now):
        """낮에 오래 아무도 보지도 듣지도 못했으면 집을 돌며 안부를 확인한다 (house.yaml의 checkin)"""
        c, t = self.checkin, self.robot.now()
        self.met = t if self.met is None or t < self.met else self.met
        if not self.falls or not c["minutes"] or not c["from"] <= now.hour < c["to"] or t - self.met < 60 * c["minutes"] or self.safety.get("latched") or self.pose_missing():
            return
        if self.busy.acquire(blocking=False):
            self.met = t
            threading.Thread(target=self.run, args=(f"[안부] {c['minutes']}분 동안 아무도 못 봄", planner.checkin_order()), daemon=True).start()

    def take_time(self, what, key):
        """약 시간이 됐다. 손이 있는 로봇은 사람에게 가서 가져다줄지 묻는다. 바쁘면 20초 뒤에 다시 본다"""
        if care.dose():
            self.reminded.add(key)
        elif not (self.arm or {}).get("hand"):
            self.reminded.add(key)
            self.robot.tell(assist.time_for(what) + (" 약 가져다줘라고 말하면 가져다드릴게요." if self.arm else ""))
        elif not self.safety.get("latched") and self.busy.acquire(blocking=False):
            self.reminded.add(key)
            threading.Thread(target=self.run, args=(f"[일정] {what}", planner.medicine_order()), daemon=True).start()

    def pose_missing(self):
        return self.amcl is None

    def run(self, text, order=None):
        r = self.robot
        r.job, r.own_steps = text, None
        r.brain(task=text, steps=[], busy=True, result="")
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
            self.report(f"로봇> 문제가 생겨서 하지 못했어요. 다시 말해 주세요. ({type(e).__name__}: {str(e).replace('(', '[').replace(')', ']')})")
            agent.log("error", text=text, error=repr(e))
        finally:
            self.answers = None
            r.brain(busy=False)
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
