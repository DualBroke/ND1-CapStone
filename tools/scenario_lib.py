"""시나리오 점검 공통 도구 (stage2_check, stage3_check, safety_check, eval_scenarios가 쓴다)

Harness: 명령 보내기, 보고 기다리기, 안전 상태·사건, 정답 위치 기록, 시뮬레이터 도구(SimTools).
성공 판정은 로봇의 말이 아니라 정답 위치(/ground_truth)와 기록으로 한다.
"""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot import sim_models                     # noqa: E402,F401
from home_robot.sim_tools import SimTools             # noqa: E402

PLACES_YAML = yaml.safe_load(open(ROOT / "home_robot/config/places.yaml", encoding="utf-8"))
PLACES = {**PLACES_YAML["places"], **PLACES_YAML.get("via", {})}
ROUTES = PLACES_YAML.get("routes", {})
START = (-2.0, -0.5, 0.0)
ROBOT_R = 0.105                              # 로봇 반지름 [m]


def place_xy(name):
    return PLACES[name]["x"], PLACES[name]["y"]


def route_xy(route):
    pts = ROUTES[route]
    return [place_xy(p) if isinstance(p, str) else tuple(p) for p in pts]


class Harness(Node):
    def __init__(self, name="scenario_check"):
        super().__init__(name, parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/robot/command", 10)
        self.pub_estop = self.create_publisher(Empty, "/robot/estop", 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.reports, self.events, self.state = [], [], {}
        self.track = []                      # (벽시계, x, y, v) 정답 위치 기록
        self.recording = False
        self.create_subscription(String, "/robot/report", self._on_report, 50)
        self.create_subscription(String, "/safety/event", lambda m: self.events.append(json.loads(m.data)), 50)
        self.create_subscription(String, "/safety/state", lambda m: self.state.update(json.loads(m.data)), latched)
        self.tools = SimTools(self)
        self.create_timer(0.05, self._rec)
        threading.Thread(target=rclpy.spin, args=(self,), daemon=True).start()
        time.sleep(2.0)

    # ---------- 기록 ----------
    def _on_report(self, m):
        self.reports.append((time.time(), m.data))

    def _rec(self):
        if self.recording and self.tools.truth:
            x, y, _, v, _ = self.tools.truth
            self.track.append((time.time(), x, y, v))

    def start_track(self):
        self.track.clear()
        self.recording = True

    def stop_track(self):
        self.recording = False
        return list(self.track)

    # ---------- 명령과 보고 ----------
    def say(self, text):
        print(f"  명령> {text}")
        self.pub.publish(String(data=text))

    def wait_report(self, prefix=("로봇>", "질문:"), timeout=300):
        end = time.time() + timeout
        while time.time() < end:
            for item in list(self.reports):
                if item[1].startswith(prefix):
                    self.reports.remove(item)
                    return item[1]
            time.sleep(0.1)
        return None

    def all_reports(self):
        return [r for _, r in self.reports]

    # ---------- 상태 ----------
    def truth(self):
        return self.tools.truth

    def dist_to(self, xy):
        t = self.truth()
        return math.hypot(t[0] - xy[0], t[1] - xy[1]) if t else float("inf")

    def speed(self):
        t = self.truth()
        return max(t[3], abs(t[4]) * 0.08) if t else 0.0

    def wait_moving(self, v=0.08, timeout=120):
        end = time.time() + timeout
        while self.speed() < v and time.time() < end:
            time.sleep(0.02)
        return self.speed() >= v

    def stop_time(self, t0, hold=3.0):
        """t0부터 마지막으로 움직인 때까지 [초]. hold초 동안 지켜본다.
        속도가 처음 0이 된 순간만 재면, 잠깐 멈췄다 다시 움직인 것을 놓친다."""
        last = t0
        while time.time() - t0 < hold:
            if self.speed() > 0.01:
                last = time.time()
            time.sleep(0.005)
        return last - t0

    def wait_level(self, level, timeout=10):
        end = time.time() + timeout
        while self.state.get("level") != level and time.time() < end:
            time.sleep(0.02)
        return self.state.get("level") == level

    def resume(self):
        self.say("재개")
        self.wait_level("NORMAL", 5)

    def reset(self, x=START[0], y=START[1], yaw=START[2]):
        """시나리오 사이 초기화: 정지 상태면 풀고 로봇을 제자리로."""
        if self.state.get("level") not in (None, "NORMAL"):
            self.resume()
        for _ in range(6):                      # 로봇이 낯선 것을 돌아보느라 돌고 있을 때 옮기면 방향이 틀어진 채 시작한다: 멈춰 있을 때까지 다시 놓는다
            if not self.tools.reset_robot(x, y, yaw):      # 못 옮겼는데 위치 추정만 바꾸면 로봇이 엉뚱한 곳에 있다고 믿는다
                raise RuntimeError("시뮬레이터에서 로봇을 옮기지 못했다")
            t = self.truth()
            if not t or abs(t[4]) < 0.03 and abs(math.remainder(t[2] - yaw, 2 * math.pi)) < 0.05:
                break
        self.reports.clear()
        self.events.clear()


def passed_points(track, points, radius=0.3):
    """정답 위치 기록으로 각 점을 radius 안으로 지났는지."""
    out = []
    for px, py in points:
        d = min((math.hypot(x - px, y - py) for _, x, y, _ in track), default=float("inf"))
        out.append((round(d, 3), d <= radius))
    return out


LOGS = Path(os.environ.get("CAPSTONE_LOG_DIR", ROOT / "logs"))


# 피해 갈 수 없는 곳: 거실과 주방 사이 복도 (x -0.1~2.2, y 0~0.86)
CORRIDOR = (-1.0, 0.45, 0.0)


def block_corridor(n, name, ahead=0.8, start_x=-0.3, timeout=60):
    """복도로 들어선 로봇 앞 ahead m(로봇 중심에서 상자 앞면까지)에 복도를 꽉 막는 상자를 만든다.
    트인 곳에서는 Nav2가 돌아가 버려 근접 정지를 시험할 수 없다. (상자 x, y, 출현 시각, 그때 속도)"""
    end = time.time() + timeout
    while (n.truth() is None or n.truth()[0] < start_x) and time.time() < end:
        time.sleep(0.01)
    x, _, _, v, _ = n.truth()
    bx, by = x + ahead + 0.15, 0.43
    n.tools.spawn(name, sim_models.box_sdf(name, 0.3, 0.78, 0.4), bx, by)
    return bx, by, time.time(), v


def drive_to_box(n, name, v, ahead, timeout=15):
    """안전 계층만 시험: Nav2 없이 /cmd_vel로 속도 v를 계속 주며 복도를 직진하고, 앞 ahead m에 상자를 만든다.
    근접 정지(OBSTACLE)가 걸리거나 timeout초가 지나면 명령을 끊는다. CAUTION 감속은 Nav2가 하는 일이라
    여기서는 듣지 않는다(감속 없이 최고속도로 다가가는 더 나쁜 조건). 로봇은 CORRIDOR에 있어야 한다.
    돌려주는 값: 간격 gap, 출현 거리, 감지·정지 시간, 정지 거리 (정답 위치 기준)"""
    halt = threading.Event()

    def push():
        while not halt.is_set():
            if n.state.get("level") in ("NORMAL", "CAUTION"):
                n.pub_cmd.publish(Twist(linear=Vector3(x=float(v))))
            time.sleep(0.05)
    n.start_track()
    th = threading.Thread(target=push, daemon=True)
    th.start()
    time.sleep(2.0)
    if n.speed() < 0.01:                                # 센서 끊김 등으로 정지 상태라 출발하지 못함
        halt.set()
        n.stop_track()
        return {"started": False, "stopped": False, "reason": n.state.get("reason"), "gap": None, "collision": False}
    bx, _, t_box, v_real = block_corridor(n, name, ahead=ahead, start_x=-0.35)
    x_box = n.truth()[0]
    stop = None
    while time.time() - t_box < timeout and stop is None:
        stop = next((e for e in n.events if e["type"] in ("STOP", "FAULT")), None)
        time.sleep(0.005)
    halt.set()
    time.sleep(1.5)
    if stop is None:
        n.tools.stop_robot(0.5)
    track = n.stop_track()
    face = bx - 0.15                                    # 상자 앞면
    r = {"started": True, "v_real": v_real, "ahead_real": face - x_box, "stopped": bool(stop) and stop["reason"] == "OBSTACLE",
         "reason": stop and stop["reason"], "gap": face - max(p[1] for p in track) - ROBOT_R}
    r["collision"] = r["gap"] <= 0
    if stop:
        before = [p for p in track if p[0] <= stop["time"]]
        after = [p for p in track if p[0] > stop["time"]]
        moving = [p for p in after if p[3] > 0.01]
        r.update(trigger=stop["value"], t_detect=stop["time"] - t_box,
                 t_halt=moving[-1][0] - stop["time"] if moving else 0.0,
                 stop_dist=after[-1][1] - before[-1][1],
                 # 감지선(중심에서 0.3 m)을 실제로 넘은 자리부터 멈춘 자리까지 = 반응거리 + 제동거리
                 line_dist=after[-1][1] - max(face - 0.3, x_box))
    return r


def finish(results, name=None):
    """결과를 출력하고 {기록 폴더}/result_{name}.json 에 남긴 뒤 끝낸다."""
    print("\n결과:")
    for k, v in results.items():
        print(f"  {k}: {'성공' if v else '실패'}")
    if name:
        (LOGS / f"result_{name}.json").write_text(
            json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    sys.stdout.flush()
    os._exit(0 if all(results.values()) else 1)      # spin 스레드가 남아 있어 sys.exit는 비정상 종료된다


def init():
    rclpy.init()
