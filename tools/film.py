"""켜져 있는 시뮬레이션에서 로봇을 따라다니는 카메라로 찍는다 (WSL, 발표 영상용).

  python3 tools/film.py 저장할파일.mp4 [초]            먼저 source /usr/share/gazebo/setup.sh (run_film.sh가 해 준다)
카메라는 로봇과 사람(불을 끌 때는 불)이 함께 보이는 자리에 서서 고개만 돌린다. 벽에 가리거나 멀어지면 다른 자리로 옮긴다(영화의 장면 바꾸기처럼).
시작한 시각을 저장할파일.json 에 적어, 상황판 영상(record_stage.py)과 시각을 맞출 수 있게 한다(cut_film.py).
"""
import json
import math
import signal
import sys
import time

import cv2
import numpy as np
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

import scenario_lib as lib
from home_robot import fire_model as fm
from home_robot.map_check import MapCheck

W, H, FPS, Z = 1280, 720, 12, 2.05
CAMERA = f"""<sdf version='1.6'><model name='film_cam'><static>true</static><link name='link'>
<sensor name='cam' type='camera'><always_on>1</always_on><update_rate>{FPS}</update_rate>
<camera><horizontal_fov>1.15</horizontal_fov><image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
<clip><near>0.1</near><far>60</far></clip></camera>
<plugin name='film_cam_ros' filename='libgazebo_ros_camera.so'><ros><namespace>/film</namespace></ros>
<camera_name>cam</camera_name><frame_name>map</frame_name></plugin></sensor></link></model></sdf>"""


class Film:
    def __init__(self, n):
        self.n, self.m, self.img, self.at, self.look, self.since = n, MapCheck(), None, None, None, 0.0
        n.create_subscription(Image, "/film/cam/image_raw", self.on_image, qos_profile_sensor_data)
        self.who, self.fire = {}, {}
        n.create_subscription(lib.String, "/sim/person_state", lambda m: self.who.update(json.loads(m.data)), 10)
        n.create_subscription(lib.String, "/sim/fire_state", lambda m: self.fire.update(json.loads(m.data)), 10)
        self.move = n.create_client(SetEntityState, "/gazebo/set_entity_state")

    def on_image(self, m):
        self.img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)

    def sees(self, c, t):
        return not self.m.at(*c) and self.m.open_line(c, t)

    def partner(self, x, y):
        """로봇과 함께 담을 것: 가까이에서 타는 불, 없으면 가까운 사람"""
        site = self.fire.get("site")
        p = fm.SITES[site][1:3] if self.fire.get("on") and site in fm.SITES else None
        if p is None or math.dist(p, (x, y)) > 3.2:
            p = (self.who["x"], self.who["y"]) if self.who.get("ready") else None
        return p if p and math.dist(p, (x, y)) < 2.6 else None

    def choose(self, x, y, yaw):
        """앞쪽 옆에서 2.4 m쯤 떨어진, 벽에 안 가리는 자리. 사람이 로봇을 가리거나 화면 바로 앞에 서지 않게 한다"""
        best, mate = None, self.partner(x, y)
        for d in (2.6, 2.2, 1.8, 1.4):
            for k in range(24):
                a = k * math.pi / 12
                c = (x + d * math.cos(a), y + d * math.sin(a))
                if not (-5.6 < c[0] < 7.8 and -3.6 < c[1] < 5.5) or not self.sees(c, (x, y)):
                    continue
                off = abs(math.remainder(a - yaw, 2 * math.pi))
                s = -abs(off - 0.9) - 0.6 * abs(d - 2.4)
                if mate:
                    turn = abs(math.remainder(math.atan2(mate[1] - c[1], mate[0] - c[0]) - math.atan2(y - c[1], x - c[0]), 2 * math.pi))
                    s -= 2.0 * (math.dist(c, mate) < 1.6) + 1.5 * (turn < 0.22) + 1.0 * (turn > 0.75) + 0.8 * (not self.m.open_line(c, mate, 0.4))
                if best is None or s > best[0]:
                    best = s, c
        return best and best[1]

    def step(self):
        t = self.n.truth()
        if not t:
            return
        x, y, yaw = t[:3]
        d = math.dist(self.at, (x, y)) if self.at else 9
        off = abs(math.remainder(math.atan2(self.at[1] - y, self.at[0] - x) - yaw, 2 * math.pi)) if self.at else 9
        old = time.time() - self.since
        if self.at is None or d > 3.6 or d < 0.9 or old > 1.0 and not self.sees(self.at, (x, y)) or old > 7.0 and off > 2.2:
            c = self.choose(x, y, yaw)
            if c:
                self.at, self.look, self.since = c, None, time.time()
        if self.at is None:
            return
        a, d = math.atan2(y - self.at[1], x - self.at[0]), math.dist(self.at, (x, y))
        if (mate := self.partner(x, y)) and abs(b := math.remainder(math.atan2(mate[1] - self.at[1], mate[0] - self.at[0]) - a, 2 * math.pi)) < 0.9:
            a += 0.4 * b                                # 둘 사이를 본다 (로봇 쪽으로 조금 더)
        p = math.atan2(Z - 0.85, d)
        self.look = (a, p) if self.look is None else (self.look[0] + 0.25 * math.remainder(a - self.look[0], 2 * math.pi), self.look[1] + 0.25 * (p - self.look[1]))
        s = EntityState(name="film_cam", reference_frame="world")
        s.pose.position.x, s.pose.position.y, s.pose.position.z = float(self.at[0]), float(self.at[1]), Z
        (cy, sy), (cp, sp) = ((math.cos(v / 2), math.sin(v / 2)) for v in self.look)
        q = s.pose.orientation
        q.w, q.x, q.y, q.z = cy * cp, -sy * sp, cy * sp, sy * cp
        self.move.call_async(SetEntityState.Request(state=s))


def main(path, sec=600.0):
    lib.init()
    n = lib.Harness("film")
    n.tools.spawn("film_cam", CAMERA, -2.0, -3.5, Z)
    f, stop = Film(n), []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(1))
    while f.img is None and not stop:
        f.step()
        time.sleep(0.05)
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    t0, k = time.time(), 0
    json.dump({"start": t0, "fps": FPS}, open(path[:-4] + ".json", "w"))
    while not stop and time.time() - t0 < sec:
        f.step()
        if time.time() - t0 >= k / FPS:                 # 늦으면 같은 장면을 채워 시각을 맞춘다
            a = cv2.cvtColor(f.img, cv2.COLOR_RGB2BGR)
            while k / FPS <= time.time() - t0:
                out.write(a)
                k += 1
        time.sleep(0.03)
    out.release()
    print(f"{path}: {k / FPS:.0f}초")
    n.tools.delete("film_cam")
    lib.os._exit(0)


if __name__ == "__main__":
    main(sys.argv[1], *map(float, sys.argv[2:3]))
