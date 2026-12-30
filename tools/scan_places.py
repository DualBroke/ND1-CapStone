"""장소마다 여러 자세에서 LiDAR를 재서 도착 확인(map_check.py)이 잘 맞는지 볼 자료를 만든다 (켜는 시간을 빼고 약 2분).

  SESSION=10 bash -c 'source tools/sim_session.sh; sim_start && python3 tools/scan_places.py'
로봇을 장소마다 15개 자세(목표에서 0.25 m 안, 방향은 아무 쪽)로 옮긴다. 에이전트는 켜지 않는다.
출력: logs/experiments/loc_places/places.npz. record_localization.py와 같은 형식이고, 추정 위치 자리에는 정답 위치를 적는다.
"""
import math
import os
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

import scenario_lib as lib

PLACES = ["living_room", "kitchen", "bedroom", "entrance", "dock"]
LIDAR_X = -0.032                                      # burger: base_footprint에서 본 LiDAR 위치


def main():
    folder = lib.ROOT / "logs/experiments/loc_places"
    folder.mkdir(parents=True, exist_ok=True)
    lib.init()
    n, scans, rows, rng = lib.Harness("scan_places"), [], [], np.random.default_rng(7)
    n.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
    for k, name in enumerate(PLACES):
        for _ in range(15):
            a, d = rng.uniform(-math.pi, math.pi), 0.25 * math.sqrt(rng.uniform())
            x, y = lib.place_xy(name)
            n.tools.teleport("burger", x + d * math.cos(a), y + d * math.sin(a), rng.uniform(-math.pi, math.pi))
            time.sleep(0.8)                           # 옮기는 중에 잰 스캔은 버린다
            scans.clear()
            end = time.time() + 5
            while len(scans) < 3 and time.time() < end:
                time.sleep(0.05)
            tx, ty, yaw = n.truth()[:3]
            for m in scans[:3]:
                est = tx + LIDAR_X * math.cos(yaw), ty + LIDAR_X * math.sin(yaw), yaw
                rows.append((k, time.time(), *est, tx, ty, yaw, 0, 0, 0, *m.ranges[:360]))
        print(name, len(rows), flush=True)
    np.savez_compressed(folder / "places.npz", rows=np.array(rows))
    os._exit(0)


if __name__ == "__main__":
    main()
