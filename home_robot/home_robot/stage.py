"""상황판: 로봇이 보고, 생각하고, 하는 일을 한 화면에 보여 준다 (발표와 시연용. 보기만 하고 로봇에는 아무것도 보내지 않는다).

  ros2 run home_robot stage              그다음 Windows 브라우저에서 http://localhost:8095
집을 위에서 본 그림 위에 로봇, 사람, 예행연습의 상상 속 길, 머리 높이 물건, 방 온도, 불이 나온다.
로봇 화면은 human.launch.py camera:=true 일 때만 나온다. 화면은 web/stage.html, 집 그림은 maps/home_top.jpg.
"""
import argparse
import json
import math
import re
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

from . import assist
from . import fire_model as fm
from .demo_time import datetime
from .paths import config_dir, load_places, map_yaml

WEB = config_dir().parent / "web" / "stage.html"
KEEP = 300                       # 온도 기록 [초]


class Stage(Node):
    def __init__(self):
        super().__init__("stage")
        self.lock, self.d, self.pic, self.pic_at = threading.Lock(), {}, None, 0.0
        self.talk, self.temps, self.trail, self.n, self.speech_n = deque(maxlen=40), deque(maxlen=KEEP), deque(maxlen=400), 0, 0
        self.pose, self.scan, self.sim_now = None, [], 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        for topic, key, qos in (("/robot/brain", "brain", latched), ("/sim/fire_state", "truth", 10), ("/arm/state", "arm", latched), ("/head/thermal", "heat", 10),
                                ("/sim/person_state", "person", 10), ("/safety/state", "safety", latched)):
            self.create_subscription(String, topic, lambda m, k=key: self.put(k, json.loads(m.data)), qos)
        self.create_subscription(String, "/home/temperature", self.on_temp, 10)
        self.create_subscription(String, "/robot/report", self.on_report, 50)
        self.create_subscription(Odometry, "/ground_truth", self.on_pose, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, "/head/face/image_raw", self.on_image, qos_profile_sensor_data)

    def put(self, k, v):
        with self.lock:
            self.d[k], self.d[k + "_at"] = v, time.time()

    def on_temp(self, m):
        with self.lock:
            self.temps.append([round(time.time(), 1), *json.loads(m.data).values()])

    def on_report(self, m):
        t, kind = m.data, "say"
        if t.startswith("말> "):
            t = t[3:]
        elif t.startswith("명령: "):
            t, kind = re.sub(r"^\[(화재|알람|도움|일정)\] ", "", t[4:].strip()), "order"
        elif t.startswith("로봇> "):
            t, kind = t[4:].strip(), "result"
        elif t.startswith(("[안전]", "[모의]", "[알림]")):
            kind = "note" if t.startswith("[안전]") else "note alert"
        elif t.startswith("질문: "):
            t = t[4:]
        else:
            return
        with self.lock:
            self.speech_n += 1
            self.talk.append({"n": self.speech_n, "t": time.time(), "kind": kind, "text": t})

    def on_pose(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.n += 1
        now = (round(p.x, 3), round(p.y, 3), round(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), 3))
        with self.lock:
            self.pose, self.sim_now = now, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if not self.trail or math.dist(self.trail[-1], now[:2]) > 0.08:
                self.trail.append(now[:2])

    def on_scan(self, m):
        if self.pose is None:
            return
        x, y, a = self.pose
        x, y = x - 0.032 * math.cos(a), y - 0.032 * math.sin(a)
        pts = [(round(x + r * math.cos(a + m.angle_min + i * m.angle_increment), 2), round(y + r * math.sin(a + m.angle_min + i * m.angle_increment), 2))
               for i, r in enumerate(m.ranges) if i % 2 == 0 and m.range_min < r < m.range_max]
        with self.lock:
            self.scan = pts

    def on_image(self, m):
        if time.time() - self.pic_at < 0.12:
            return
        try:
            import cv2
            import numpy as np
        except ImportError:
            return
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        ok, buf = cv2.imencode(".jpg", img[..., ::-1] if m.encoding == "rgb8" else img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        self.pic, self.pic_at = buf.tobytes() if ok else None, time.time()

    def live(self):
        today = datetime.now()
        with self.lock:
            now = time.time()
            old = {k: now - v for k, v in self.d.items() if k.endswith("_at")}
            out = {"now": now, "sim": self.sim_now, "pose": self.pose, "scan": self.scan, "trail": list(self.trail)[-120:], "talk": list(self.talk), "temps": list(self.temps),
                   "camera": now - self.pic_at < 2.0, "clock": f"{today:%H:%M:%S}", "date": f"{today.month}월 {today.day}일 {assist.DAYS[today.weekday()]}요일"}
            for k in ("brain", "arm", "safety"):
                out[k] = self.d.get(k)
            for k in ("truth", "heat", "person"):
                out[k] = self.d.get(k) if old.get(k + "_at", 99) < 3 else None
        out["events"] = assist.events(today.date())
        out["alarms"] = [f"{t:%H:%M}" for t in assist.alarms()]
        return out


def house():
    info = yaml.safe_load(open(map_yaml(), encoding="utf-8"))
    places = load_places()["places"]
    top = map_yaml().parent / (map_yaml().stem + "_top.yaml")
    return {"top": yaml.safe_load(open(top, encoding="utf-8")) if top.exists() else None, "ox": info["origin"][0], "oy": info["origin"][1],
            "rooms": {k: [*x, *y] for k, (x, y, _) in fm.ROOMS.items()}, "names": {k: v["ko"][0] for k, v in places.items()}, "sites": {k: v[1:3] for k, v in fm.SITES.items()},
            "site_ko": fm.SITE_KO, "order": fm.NAMES, "fixed": fm.FIXED}


def handler(node):
    plan, top = json.dumps(house(), ensure_ascii=False).encode(), map_yaml().parent / (map_yaml().stem + "_top.jpg")

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/":
                kind, body = "text/html; charset=utf-8", WEB.read_bytes()
            elif path == "/house":
                kind, body = "application/json", plan
            elif path == "/top.jpg" and top.exists():
                kind, body = "image/jpeg", top.read_bytes()
            elif path == "/live":
                kind, body = "application/json", json.dumps(node.live(), ensure_ascii=False).encode()
            elif path == "/camera.jpg" and node.pic:
                kind, body = "image/jpeg", node.pic
            else:
                self.send_error(404)
                return
            self.send_response(200)
            for k, v in {"Content-Type": kind, "Content-Length": len(body), "Cache-Control": "no-store"}.items():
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
    a.add_argument("--port", type=int, default=8095)
    port = a.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:]).port
    rclpy.init()
    node = Stage()
    try:
        web = ThreadingHTTPServer(("127.0.0.1", port), handler(node))     # 이 PC에서만 볼 수 있다
    except OSError:
        sys.exit(f"포트 {port}을 이미 쓰고 있다. --port 8096 처럼 다른 번호로 켠다.")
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
