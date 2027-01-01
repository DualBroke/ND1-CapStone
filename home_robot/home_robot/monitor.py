"""실행 중인 로봇의 측정값을 브라우저에서 그래프로 지켜본다 (보기만 하고 로봇에는 아무것도 보내지 않는다).

  ros2 run home_robot monitor            그다음 Windows 브라우저에서 http://localhost:8090
  ros2 run home_robot monitor --port 8091
1초에 10번 값을 모아 최근 1시간을 기억한다. 화면은 web/monitor.html, 화면의 'CSV 저장'은 기억한 값 전부를 내려받는다.

정답(/ground_truth)은 시뮬레이터만 아는 값이다. 로봇의 판단에는 쓰지 않고, 로봇의 생각이 얼마나 맞는지 재는 데만 쓴다.
속도는 명령 말고는 모두 최근 0.5초 동안 옮긴 거리로 구한다. 걸을 때 몸이 앞뒤로 흔들려 순간 속도는 알아보기 어렵다.
"""
import argparse
import base64
import csv
import io
import json
import math
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String

from .map_check import read_pgm
from .paths import config_dir, load_places, map_yaml
from .reporter import REASON

HZ, KEEP = 10, 3600             # 모으는 주기 [Hz], 기억하는 시간 [s]
SPAN = 0.5                      # 속도를 구하는 구간 [s] (시뮬레이션 시간)
STALE = 1.5                     # 이만큼 새 값이 없으면 빈칸으로 둔다 [s]
OPEN = -1                       # 앞 거리: LiDAR가 볼 수 있는 거리 안에 아무것도 없음
COLS = {                        # 화면과 CSV가 같이 쓰는 이름 -> CSV 제목
    "t": "시각", "top": "낼 수 있는 속도 [m/s]", "topwhy": "그 속도인 까닭", "wet": "젖은 바닥", "cmd": "명령 속도 [m/s]", "odom": "로봇이 잰 속도 [m/s]", "real": "실제 속도 [m/s]",
    "front": "앞 장애물 거리 [m] (-1 = 트임)", "loc": "위치 추정 오차 [m]", "person": "사람과의 거리 [m]",
    "slip": "각속도 차이 [rad/s]", "limit": "미끄러짐 기준 [rad/s]",
    "hit": "충격 가속도 [m/s²]", "hitlim": "충격 기준 [m/s²] (빈칸 = 판정 안 함)",
    "x": "실제 x [m]", "y": "실제 y [m]", "yaw": "실제 방향 [rad]", "ex": "추정 x [m]", "ey": "추정 y [m]",
    "px": "사람 x [m]", "py": "사람 y [m]", "level": "안전 상태", "why": "안전 상태의 이유",
    "llm": "LLM 응답 시간 [s]", "tok": "LLM 토큰 수"}


def why(e):
    """정지나 감속의 까닭. 기억해 둔 가구면 그 이름"""
    return f"{e['what']} 가까이" if e.get("what") else REASON.get(e.get("reason"), (e.get("reason", ""),))[0]


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Track:
    """시각과 위치의 최근 기록"""

    def __init__(self):
        self.h, self.wall, self.total = deque(), 0.0, 0.0

    def add(self, t, x, y, yaw):
        if self.h and t < self.h[-1][0]:              # 시뮬레이션을 다시 켰다
            self.h.clear()
        if self.h:
            d = math.dist(self.h[-1][1:3], (x, y))
            self.total += d if d < 0.3 else 0.0       # 시험 코드가 로봇을 옮긴 것은 걸은 거리가 아니다
        self.h.append((t, x, y, yaw))
        self.wall = time.time()
        while t - self.h[0][0] > 3.0:
            self.h.popleft()

    def fresh(self):
        return bool(self.h) and time.time() - self.wall < STALE

    def speed(self):
        """최근 SPAN초의 앞뒤 속도. 뒤로 가면 음수"""
        if not self.fresh():
            return None
        t, x, y, yaw = self.h[-1]
        old = next((h for h in reversed(self.h) if t - h[0] >= SPAN), None)
        if old is None:
            return None
        v = ((x - old[1]) * math.cos(yaw) + (y - old[2]) * math.sin(yaw)) / (t - old[0])
        return v if abs(v) < 2 else None

    def at(self, t):
        """시각 t의 위치. 0.1초 안에 기록이 없으면 None"""
        h = min(self.h, key=lambda h: abs(h[0] - t), default=None)
        return h if h and abs(h[0] - t) < 0.1 else None


class Monitor(Node):
    def __init__(self):
        super().__init__("monitor")
        self.lock = threading.Lock()
        self.id = str(time.time())                    # 다시 켰는지 화면이 알아보는 번호
        self.rows, self.first = deque(maxlen=HZ * KEEP), 0
        self.events, self.pending = deque(maxlen=500), []
        self.real, self.odom = Track(), Track()
        self.cmd, self.front, self.slip, self.person, self.est = (None,) * 5
        self.hits, self.hit, self.llm, self.top = [], None, None, None
        self.level, self.rate = {"level": None, "reason": ""}, deque()
        cfg = yaml.safe_load(open(config_dir() / "safety.yaml", encoding="utf-8"))["safety_guard"]["ros__parameters"]
        self.front_deg, self.near, self.stop = cfg["front_deg"], cfg["caution_dist"], cfg["stop_dist"]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/ground_truth", self.on_real, 10)
        self.create_subscription(Odometry, "/odom", lambda m: self.odom.add(stamp(m), *pose(m)), 10)
        self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "cmd", (time.time(), m.linear.x)), 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_est, latched)
        self.create_subscription(Float64MultiArray, "/safety/slip", self.on_slip, 10)
        self.create_subscription(Float64MultiArray, "/safety/impact", self.on_impact, 10)
        self.create_subscription(String, "/safety/speed", lambda m: setattr(self, "top", (time.time(), json.loads(m.data))), 10)
        self.create_subscription(String, "/robot/llm", self.on_llm, 10)
        self.create_subscription(String, "/sim/person_state", self.on_person, 10)
        self.create_subscription(String, "/safety/state", lambda m: setattr(self, "level", json.loads(m.data)), latched)
        self.create_subscription(String, "/safety/event", self.on_event, 20)
        self.create_subscription(String, "/robot/command", lambda m: self.note("command", m.data), 10)
        self.create_subscription(String, "/robot/report", lambda m: self.note("report", m.data), 50)
        threading.Thread(target=self.sample, daemon=True).start()

    # ---------- 받기 ----------
    def on_real(self, m):
        self.real.add(stamp(m), *pose(m))
        if self.rate and stamp(m) < self.rate[-1][1]:
            self.rate.clear()
            self.est = None
        self.rate.append((time.time(), stamp(m)))
        while self.rate[-1][0] - self.rate[0][0] > 5:
            self.rate.popleft()

    def on_scan(self, m):
        """safety_guard의 근접 감시와 같은 값: 앞 ±front_deg 안에서 가장 가까운 점"""
        half, d = math.radians(self.front_deg), math.inf
        for i, r in enumerate(m.ranges):
            a = m.angle_min + i * m.angle_increment
            if m.range_min <= r < d and abs(math.atan2(math.sin(a), math.cos(a))) <= half:
                d = r
        self.front = (time.time(), d if math.isfinite(d) else OPEN)

    def on_est(self, m):
        """추정 위치는 움직일 때만 나온다. 같은 시각의 정답과 비교하고, 다음 값이 나올 때까지 그대로 둔다."""
        x, y, _ = pose(m)
        true = self.real.at(stamp(m))
        self.est = (x, y, math.dist(true[1:3], (x, y)) if true else None)

    def on_slip(self, m):
        w_odom, _, w_kf, bound = m.data[:4]
        self.slip = (time.time(), abs(w_odom - w_kf), bound)

    def on_impact(self, m):
        """충격은 한순간이라 줄 사이의 값을 모두 모았다가 가장 큰 것을 남긴다 (기준을 넘은 값이 먼저)"""
        a, limit = m.data[:2]
        with self.lock:
            self.hits.append((a > limit, a, None if math.isnan(limit) else limit))

    def on_llm(self, m):
        d = json.loads(m.data)
        with self.lock:
            self.events.append({"t": time.time(), "level": "", **d, "kind": "llm", "what": d["kind"]})
            self.llm = (d["sec"], d["read"] + d["wrote"])

    def on_person(self, m):
        d = json.loads(m.data)
        self.person = (time.time(), d["x"], d["y"]) if d.get("ready") else None

    def on_event(self, m):
        e = json.loads(m.data)
        what = "정지 풀림" if e["type"] == "RESUME" else why(e)
        with self.lock:
            self.events.append({"t": e["time"], "kind": "safety", "level": e["type"], "text": what})
            self.pending.append(f"{e['type']} {what}")

    def note(self, kind, text):
        with self.lock:
            self.events.append({"t": time.time(), "kind": kind, "level": "", "text": text})

    # ---------- 모으기 ----------
    def sample(self):
        """벽시계로 일정하게 모은다. 시뮬레이션이 느려지거나 멈춘 것도 그래프에 보여야 한다."""
        nxt = time.time()
        while rclpy.ok():
            nxt = max(nxt + 1 / HZ, time.time())
            time.sleep(max(0.0, nxt - time.time()))
            try:
                self.add_row(time.time())
            except (RuntimeError, IndexError):        # 기록을 읽는 사이에 새 값이 들어왔다. 이번만 건너뛴다
                pass

    def add_row(self, now):
        def recent(v, limit=STALE):
            return v if v and now - v[0] < limit else None
        with self.lock:
            hits, self.hits = self.hits, []
            llm, self.llm = self.llm or (None, None), None
        if hits:
            self.hit = (now, *max(hits, key=lambda h: h[:2])[1:])
        hit = recent(self.hit)
        cmd, front, slip, person = recent(self.cmd, 0.5), recent(self.front), recent(self.slip), recent(self.person)
        real = self.real.h[-1][1:] if self.real.fresh() else None
        est = self.est if real else None
        top = recent(self.top, 2.5)
        top = top[1] if top and real else {}
        row = {
            "t": now, "top": top.get("v"), "topwhy": top.get("why", ""), "wet": top.get("wet", ""), "cmd": cmd[1] if cmd else 0.0 if real else None,        # 명령이 끊기면 로봇은 선다
            "odom": self.odom.speed(), "real": self.real.speed(), "front": front and front[1], "loc": est and est[2],
            "person": math.dist(person[1:], real[:2]) if person and real else None,
            "slip": slip and slip[1], "limit": slip and slip[2],
            "x": real and real[0], "y": real and real[1], "yaw": real and real[2], "ex": est and est[0], "ey": est and est[1],
            "px": person and person[1], "py": person and person[2], "level": self.level["level"],
            "why": why(self.level), "hit": hit and hit[1], "hitlim": hit and hit[2], "llm": llm[0], "tok": llm[1]}
        with self.lock:
            self.first += len(self.rows) == self.rows.maxlen
            done, self.pending = self.pending, []
            self.rows.append(([round(row[k], 3) if isinstance(row[k], float) else row[k] for k in COLS], " / ".join(done)))

    # ---------- 내보내기 ----------
    def data(self, since, sid):
        with self.lock:
            end = self.first + len(self.rows)
            i = max(since if sid == self.id else 0, self.first)
            rows = [self.rows[k - self.first][0] for k in range(i, end)]
            events = list(self.events)
        r = list(self.rate)
        rtf = (r[-1][1] - r[0][1]) / (r[-1][0] - r[0][0]) if len(r) > 30 and self.real.fresh() else None
        return {"id": self.id, "next": end, "cols": list(COLS), "rows": rows, "events": events, "now": time.time(),
                "rtf": rtf, "walked": self.real.total, "level": self.level, "near": self.near, "stop": self.stop}

    def csv(self):
        with self.lock:
            rows = list(self.rows)
        out = io.StringIO()
        w = csv.writer(out)
        w.writerow([*COLS.values(), "안전 사건"])
        for v, e in rows:
            t = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(v[0])) + f".{int(v[0] % 1 * 10)}"
            w.writerow([t, *v[1:], e])
        return out.getvalue().encode("utf-8-sig")     # 엑셀에서 한글이 깨지지 않게


def house():
    path = map_yaml()
    info = yaml.safe_load(open(path, encoding="utf-8"))
    img = read_pgm(path.parent / info["image"])
    d = load_places()
    places = d["places"]
    return {"w": img.shape[1], "h": img.shape[0], "res": info["resolution"], "ox": info["origin"][0], "oy": info["origin"][1],
            "cells": base64.b64encode(img.tobytes()).decode(),
            "places": [{"name": p["ko"][0], "x": p["x"], "y": p["y"]} for p in places.values()],
            "wet": [list(v) for v in (d.get("slippery") or {}).values()]}


def handler(node):
    page, plan = config_dir().parent / "web" / "monitor.html", json.dumps(house(), ensure_ascii=False).encode()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            extra = {}
            if u.path == "/":
                kind, body = "text/html; charset=utf-8", page.read_bytes()
            elif u.path == "/map":
                kind, body = "application/json", plan
            elif u.path == "/data" and q.get("since", "0").isdigit():
                kind, body = "application/json", json.dumps(node.data(int(q.get("since", 0)), q.get("id")), ensure_ascii=False).encode()
            elif u.path == "/csv":
                kind, body = "text/csv; charset=utf-8", node.csv()
                extra["Content-Disposition"] = time.strftime('attachment; filename="robot_%m%d_%H%M%S.csv"')
            else:
                self.send_error(404)
                return
            self.send_response(200)
            for k, v in {"Content-Type": kind, "Content-Length": len(body), "Cache-Control": "no-store", **extra}.items():
                self.send_header(k, str(v))
            self.end_headers()
            try:
                self.wfile.write(body)
            except ConnectionError:                   # 화면을 닫았다
                pass

        def log_message(self, *_):
            pass
    return Handler


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--port", type=int, default=8090)
    port = a.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:]).port
    rclpy.init()
    node = Monitor()
    try:
        web = ThreadingHTTPServer(("127.0.0.1", port), handler(node))     # 이 PC에서만 볼 수 있다
    except OSError:
        sys.exit(f"포트 {port}을 이미 쓰고 있다. --port 8091 처럼 다른 번호로 켠다.")
    web.daemon_threads = True
    threading.Thread(target=web.serve_forever, daemon=True).start()
    print(f"브라우저에서 http://localhost:{port} 를 여세요. 끝내기: Ctrl+C", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    web.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
