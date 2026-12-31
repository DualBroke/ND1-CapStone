"""방향키로 시뮬레이션 속 사람을 움직인다 (assist:=true 로 켠 시뮬레이션에서).

  ros2 run home_robot person_keys
person_sim의 명령(/sim/person)만 보내므로 시뮬레이션을 켜 둔 채로 쓸 수 있다.
누르고 있는 동안 걷는다: 누르면 그 방향의 벽 앞까지 걸으라고(walk) 하고, 손을 떼면 멈추라고(wait) 한다.
터미널은 키를 뗀 것을 알려 주지 않으므로, 같은 키가 더 들어오지 않으면 뗀 것으로 본다.
사람 모형은 벽을 뚫을 수 있어서 지도를 보고 벽·가구 앞에서 멈춘다. 로봇도 밀지 않게 그 앞에서 멈춘다.
침대와 로봇 팔 작업대는 지도에 없어서 따로 더한다. 작업대는 팔이 켜져 있을 때(/arm/state)만 있다.
"""
import json
import math
import os
import re
import select
import signal
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .arm_model import COUNTER, STATION
from .map_check import MapCheck
from .person_sim import BED

BODY = 0.15                     # 벽에서 두는 거리 [m]. 0.2면 앞문과 그 앞 우체통 사이로 곧게 지날 폭이 10 cm뿐이다
BED_BOX = (*BED, 0.45, 0.8)     # 가운데 x, y와 크기의 절반 [m]
COUNTER_BOX = (*STATION[:2], COUNTER[1], COUNTER[0])      # 팔 받침이 90도 돌아 있어 x와 y가 바뀐다
ROBOT_GAP = 0.6                 # 로봇 가운데에서 두는 거리 [m]. Go2는 가운데에서 앞끝까지 0.35 m
FIRST, REPEAT = 0.7, 0.25       # 키를 뗐다고 보는 시간 [s]. 누르고 있으면 두 번째 글자는 0.5초쯤 뒤에, 그다음은 잇달아 온다
SPEED, STEP, SLOW, FAST = 0.3, 0.05, 0.1, 1.0       # 걷는 속도 [m/s]
ARROWS = {"A": 0, "D": 1, "B": 2, "C": 3}           # 위, 왼쪽, 아래, 오른쪽 = 0, 90, 180, 270도
HANGUL = dict(zip("ㄴㅣㄹㄱㅂ", "slfrq"))            # 한글 상태에서 눌러도 알아듣는다
HELP = """방향키로 사람 움직이기
  ↑ ↓ ← →   누르고 있는 동안 걷기      Space  멈추기
  + / -     빠르게 / 느리게            f      로봇을 따라 걷기
  s / l     침대 옆에 서기 / 눕기       r      방향키를 90도 돌리기 (화면을 돌려 봤을 때)
  q         끝내기
이 창을 누른 상태에서 키를 누르세요."""


def keys(data):
    """터미널에서 읽은 글자들 -> 키 목록. 방향키는 0~3, 나머지는 글자"""
    out = []
    for k in re.findall(r"\x1b[\[O][A-D]|[^\x1b]", data):
        out.append(ARROWS[k[-1]] if len(k) == 3 else HANGUL.get(k, k.lower()))
    return out


class Walls:
    """사람이 설 수 없는 곳: 지도의 벽과 가구에서 BODY 안"""

    def __init__(self):
        m = MapCheck()
        self.res, self.ox, self.oy = m.res, m.ox, m.oy
        n = math.ceil(BODY / m.res)
        h, w = m.occ.shape
        pad = np.pad(m.occ, n)
        self.no = np.zeros_like(m.occ)
        for dy in range(-n, n + 1):
            for dx in range(-n, n + 1):
                if math.hypot(dx, dy) * m.res <= BODY:
                    self.no |= pad[n + dy:n + dy + h, n + dx:n + dx + w]
        self.add(BED_BOX)

    def add(self, box):
        cx, cy, hx, hy = box
        h, w = self.no.shape
        x = self.ox + (np.arange(w) + 0.5) * self.res
        y = (self.oy + (h - 0.5 - np.arange(h)) * self.res)[:, None]
        self.no |= np.hypot(np.maximum(abs(x - cx) - hx, 0), np.maximum(abs(y - cy) - hy, 0)) <= BODY

    def blocked(self, x, y):
        i, j = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        h, w = self.no.shape
        return not (0 <= i < w and 0 <= j < h) or bool(self.no[h - 1 - j, i])

    def reach(self, x, y, angle):
        """(x, y)에서 그 방향으로 갈 수 있는 거리 [m]. 이미 벽에 붙어 있으면 벗어날 때까지는 막지 않는다."""
        c, s, step = math.cos(angle), math.sin(angle), self.res / 2
        d, free = 0.0, not self.blocked(x, y)
        while d < 30:
            no = self.blocked(x + (d + step) * c, y + (d + step) * s)
            if no and free:
                break
            free = free or not no
            d += step
        return d if free else 0.0


class PersonKeys(Node):
    def __init__(self):
        super().__init__("person_keys")
        self.pub = self.create_publisher(String, "/sim/person", 10)
        self.state, self.robot = None, None
        self.create_subscription(String, "/sim/person_state", self.on_state, 10)
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 10)
        self.walls = Walls()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/arm/state", lambda _: self.walls.add(COUNTER_BOX), latched)
        self.speed, self.turn = SPEED, 0
        self.going, self.until = None, 0.0        # 걷는 방향(0~3), 키를 뗀 것으로 볼 시각
        self.linked, self.note = False, ""

    def on_state(self, m):
        self.state = json.loads(m.data)

    def on_robot(self, m):
        p = m.pose.pose.position
        self.robot = (p.x, p.y)

    def send(self, text):
        self.pub.publish(String(data=text))

    def angle(self, arrow):
        return math.radians(90 * ((arrow + self.turn) % 4))

    def robot_ahead(self, arrow):
        """로봇이 가까이 있고, 그쪽으로 다가가는 중인가"""
        if not self.robot:
            return False
        dx, dy = self.robot[0] - self.state["x"], self.robot[1] - self.state["y"]
        a = self.angle(arrow)
        return math.hypot(dx, dy) < ROBOT_GAP and dx * math.cos(a) + dy * math.sin(a) > 0

    def stop(self):
        if self.going is not None:
            self.going = None
            self.send("wait")

    def walk(self, arrow, now):
        if self.going == arrow:                   # 계속 누르고 있다
            self.until = now + REPEAT
            return
        if self.state["mode"] == "lie":           # 침대에서는 먼저 일어선다
            self.send("stand")
            self.note = "일어섰습니다"
            return
        x, y, a = self.state["x"], self.state["y"], self.angle(arrow)
        d = self.walls.reach(x, y, a)
        if self.robot_ahead(arrow) or d < 0.03:
            self.note = "로봇이 앞에 있습니다" if d >= 0.03 else "벽이나 가구에 막혔습니다"
            self.stop()
            return
        self.going, self.until, self.note = arrow, now + FIRST, ""
        self.send(f"walk {x + d * math.cos(a):.3f},{y + d * math.sin(a):.3f}")

    def key(self, k, now):
        """키 하나를 처리한다. 끝내려면 False"""
        if k == "q":
            return False
        if not self.linked:
            return True
        if isinstance(k, int):
            self.walk(k, now)
        elif k in ("+", "=", "-", "_"):
            self.speed = round(min(FAST, max(SLOW, self.speed + (STEP if k in "+=" else -STEP))), 2)
            self.send(f"speed {self.speed}")
        elif k == "r":
            self.stop()
            self.turn = (self.turn + 1) % 4
            self.note = f"방향키를 {90 * self.turn}도 돌렸습니다"
        elif k in (" ", "s", "l", "f"):
            self.going = None
            self.send({" ": "wait", "s": "stand", "l": "lie", "f": "follow"}[k])
            self.note = ""
        return True

    def tick(self, now):
        if not self.linked and self.state and self.state["ready"] and self.pub.get_subscription_count():
            self.linked = True
            self.send(f"speed {self.speed}")      # person_sim은 속도를 알려 주지 않으므로 화면의 값에 맞춘다
        if self.going is not None:
            if self.robot_ahead(self.going):
                self.note = "로봇이 앞에 있습니다"
                self.stop()
            elif now > self.until:
                self.stop()

    def line(self):
        if not self.linked:
            return "사람 모형을 기다리는 중... (assist:=true 로 켰는지, ROS_DOMAIN_ID가 같은지 확인)"
        s = self.state
        mode = {"lie": "누움", "follow": "로봇을 따라감", "walk": "걷는 중"}.get(s["mode"], "서 있음")
        if s["mode"] == "walk" and not s["left"]:
            mode = "서 있음"
        return f"({s['x']:.2f}, {s['y']:.2f})  {mode}  {self.speed:.2f} m/s  {self.note}"


def spin(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def quit_now(*_):
    raise KeyboardInterrupt


def main():
    if not sys.stdin.isatty():
        sys.exit("키보드를 읽을 수 없다. 터미널에서 ros2 run home_robot person_keys 로 켠다.")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PersonKeys()
    spinner = threading.Thread(target=spin, args=(node,), daemon=True)
    spinner.start()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    for s in (signal.SIGTERM, signal.SIGHUP):     # 창을 닫아도 사람을 세우고 끝낸다
        signal.signal(s, quit_now)
    print(HELP, flush=True)
    shown, on = "", True
    try:
        tty.setcbreak(fd)
        while on:
            data = ""
            if select.select([fd], [], [], 0.02)[0]:
                raw = os.read(fd, 1024)
                if not raw:                       # 터미널이 닫혔다
                    break
                data = raw.decode("utf-8", "ignore")
            now = time.monotonic()
            for k in keys(data):
                on = on and node.key(k, now)
            node.tick(now)
            if node.line() != shown:
                shown = node.line()
                print(f"\r\x1b[K{shown}", end="", flush=True)
    except (KeyboardInterrupt, OSError):
        pass
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):    # 창을 닫으면 신호가 두 번 오기도 한다
        signal.signal(s, signal.SIG_IGN)
    node.stop()
    time.sleep(0.2)                               # 멈추라는 말이 나갈 시간
    try:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()
    except (OSError, termios.error):
        pass
    rclpy.try_shutdown()
    spinner.join(2.0)
    node.destroy_node()


if __name__ == "__main__":
    main()
