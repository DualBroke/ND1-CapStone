"""위치 추정 오차 기록: 평가 문제를 풀며 1초에 두 번 추정 위치, 정답 위치, LiDAR 스캔을 적는다.

  SESSION=10 bash -c 'source tools/sim_session.sh; sim_start && app_start && python3 tools/record_localization.py loc_after 24,25'
    인자: 저장 폴더 이름(logs/experiments/ 아래), 시드 102의 문제 번호(24, 25는 목표가 상자로 막힌 문제)
  다른 Nav2 설정으로 켜려면 CAPSTONE_NAV2=/경로/설정.yaml
출력 한 줄: 문제 순서, 시각, 추정(x, y, yaw), 정답(x, y, yaw), AMCL 분산(x, y, yaw), 스캔 360개. 분석은 tools/amcl_replay.py
"""
import math
import os
import sys
import threading
import time

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

import eval_scenarios
import scenario_lib as lib


def main():
    folder = lib.ROOT / "logs/experiments" / sys.argv[1]
    folder.mkdir(parents=True, exist_ok=True)
    lib.init()
    n, last, rows, cur = lib.Harness("record_localization"), {}, [], [-1]
    buf = Buffer()
    TransformListener(buf, n)
    n.create_subscription(LaserScan, "/scan", lambda m: last.update(scan=m), qos_profile_sensor_data)
    n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                          lambda m: last.update(cov=[m.pose.covariance[i] for i in (0, 7, 35)]),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def record():
        while True:
            time.sleep(0.5)
            t, m = n.truth(), last.get("scan")
            if cur[0] < 0 or not t or not m:
                continue
            try:
                q = buf.lookup_transform("map", "base_scan", Time()).transform
            except Exception:
                continue
            yaw = math.atan2(2 * q.rotation.w * q.rotation.z, 1 - 2 * q.rotation.z ** 2)
            rows.append((cur[0], time.time(), q.translation.x, q.translation.y, yaw, *t[:3],
                         *last.get("cov", (9, 9, 9)), *m.ranges[:360]))

    threading.Thread(target=record, daemon=True).start()
    problems = eval_scenarios.make(102)
    for i, k in enumerate(sys.argv[2].split(",")):
        cur[0] = i
        r = eval_scenarios.run_one(n, problems[int(k)])
        time.sleep(2.0)                               # 멈춘 뒤의 스캔도 몇 개 남긴다
        cur[0] = -1
        time.sleep(0.6)
        np.savez_compressed(folder / f"loc_{os.environ.get('SESSION', '0')}.npz", rows=np.array(rows))
        print(k, r["ok"], r["report"][:80], "정답 거리", r["end_dist"], flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
