"""예비 실험: 충격·미끄러짐 임계값을 정할 원자료를 모으고 분석한다 (설계안 4.4 (3), 5.2)

  bash tools/run_calibration.sh              # 세션 4개를 동시에 켜서 모으고 분석까지
  python3 tools/calibrate.py record drive kitchen   # 평소 주행 하나 (경로 all, living_room, kitchen, bedroom)
  python3 tools/calibrate.py record crash           # 상자 충돌 0.10, 0.15, 0.22 m/s x 3회
  python3 tools/calibrate.py analyze                # logs/experiments/cal_*.npz 를 모아 비교
임계값은 한 가지 값만 보고 정하지 않는다: 창 크기마다 평소 최댓값과 충돌 최솟값의 비(여유)를 비교한다.
"""
import json
import math
import os
import sys
import threading
import time

import numpy as np

from scenario_lib import ROOT

OUT = ROOT / "logs" / "experiments"
WINDOWS = [1, 2, 3, 5, 10, 20, 40]


def record(kind, route=None):
    from geometry_msgs.msg import Twist, Vector3
    from nav_msgs.msg import Odometry
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu
    from scenario_lib import Harness, init, sim_models
    from home_robot import agent_node, skills
    init()
    n = Harness("calibrate")                       # safety_guard 없이 돌린다 (정지하지 않고 끝까지 기록)
    imu, odom, cmd, marks = [], [], [], []
    stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9     # noqa: E731
    qos = QoSProfile(depth=400, reliability=ReliabilityPolicy.BEST_EFFORT)
    n.create_subscription(Imu, "/imu", lambda m: imu.append(
        (stamp(m), m.linear_acceleration.x, m.linear_acceleration.y, m.angular_velocity.z)), qos)
    n.create_subscription(Odometry, "/odom", lambda m: odom.append(
        (stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z)), 50)
    # /cmd_vel에는 시각이 없어서 마지막 IMU 시각을 붙인다
    n.create_subscription(Twist, "/cmd_vel", lambda m: imu and cmd.append(
        (imu[-1][0], m.linear.x, m.angular.z)), 50)
    if kind == "drive":
        node = agent_node.AgentNode()
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()
        time.sleep(2)
        n.reset()
        imu.clear(), odom.clear(), cmd.clear()
        print(route, skills.patrol(route)[:80])
        time.sleep(1.0)
    else:
        for v in (0.10, 0.15, 0.22):
            for k in range(3):
                n.reset(-2.0, -1.5, 0.0)
                n.tools.spawn("cal_box", sim_models.box_sdf("cal_box", 0.3, 1.0, 0.4), -1.35, -1.5)
                time.sleep(0.3)
                t, t_hit = time.time(), None       # 상자 면 x=-1.5, 로봇 앞 0.105 -> 중심 -1.605에서 닿는다
                while time.time() - t < 8 and (t_hit is None or time.time() - t_hit < 2.2):
                    n.pub_cmd.publish(Twist(linear=Vector3(x=v)))
                    if t_hit is None and n.truth()[0] > -1.66:
                        t_hit = time.time()
                        marks.append((v, imu[-1][0]))
                    time.sleep(0.02)
                n.tools.stop_robot(0.3)
                n.tools.delete("cal_box")
        print("충돌", len(marks), "회")
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez(OUT / f"cal_{kind}{'_' + route if route else ''}.npz",
             imu=np.array(imu), odom=np.array(odom), cmd=np.array(cmd), marks=np.array(marks))
    os._exit(0)


def windowed(a, w):
    k = np.ones(w) / w
    return np.hypot(np.convolve(a[:, 1], k, "valid"), np.convolve(a[:, 2], k, "valid"))


def commanded_drop(times, cmd, look=0.5, drop=0.02):
    """각 시각에서, 지난 look초 동안 속도 명령(직진 또는 회전)이 drop 넘게 줄었는가.
    줄었으면 그 감속은 로봇이 스스로 한 것이라 충돌로 보지 않는다 (safety_guard와 같은 규칙)."""
    out = np.zeros(len(times), bool)
    for col, unit in ((1, 1.0), (2, 0.08)):                 # 회전은 바퀴 속도로 환산
        v = np.abs(cmd[:, col]) * unit
        for k in np.flatnonzero(np.diff(v) < 0):
            top = v[(cmd[:, 0] > cmd[k + 1, 0] - look) & (cmd[:, 0] <= cmd[k + 1, 0])].max()
            if top - v[k + 1] > drop:
                out |= (times >= cmd[k + 1, 0] - 0.02) & (times <= cmd[k + 1, 0] + look)
    return out


def analyze():
    drives = sorted(OUT.glob("cal_drive_*.npz"))
    crash = np.load(OUT / "cal_crash.npz")
    ci, marks = crash["imu"], crash["marks"]
    out = {"impact": {}, "slip": {}}
    print("충격: 수평 가속도 [m/s²]. 규칙 = 최근 0.5초 안에 명령 속도가 줄지 않았을 때만 판정")
    print(f"{'창':>4} {'평소 최대(모두)':>12} {'평소 최대(규칙)':>12} {'충돌 최소':>8} {'여유(배)':>8}  속도별 충돌 최소")
    for w in WINDOWS:
        every, ruled = 0, 0
        for f in drives:
            d = np.load(f)
            a, t = windowed(d["imu"], w), d["imu"][w - 1:, 0]
            every = max(every, a.max())
            ruled = max(ruled, a[~commanded_drop(t, d["cmd"])].max())
        peaks = {}
        for v, t in marks:
            seg = ci[(ci[:, 0] > t - 0.1) & (ci[:, 0] < t + 2.1)]
            a, ts = windowed(seg, w), seg[w - 1:, 0]
            peaks.setdefault(round(v, 2), []).append(a[~commanded_drop(ts, crash["cmd"])].max())
        low = min(min(p) for p in peaks.values())
        out["impact"][w] = {"normal_max_all": every, "normal_max": ruled, "crash_min": low,
                            "margin": low / ruled, "crash": {str(k): v for k, v in peaks.items()}}
        print(f"{w:>4} {every:>14.2f} {ruled:>14.2f} {low:>9.2f} {low / ruled:>8.2f}  "
              + ", ".join(f"{k}: {min(v):.1f}" for k, v in peaks.items()))
    print("\n평소 주행의 미끄러짐 잔차 r = ω_odom - ω_imu")
    for f in drives:
        d = np.load(f)
        i, o = d["imu"], d["odom"]
        best = min(((np.std(o[:, 2] - np.interp(o[:, 0] + s, i[:, 0], i[:, 3])), s)
                    for s in np.arange(-0.1, 0.11, 0.01)))
        r = o[:, 2] - np.interp(o[:, 0], i[:, 0], i[:, 3])
        run = cur = 0
        for x in np.abs(r) > 0.24:
            cur = cur + 1 if x else 0
            run = max(run, cur)
        out["slip"][f.stem] = {"sd": float(r.std()), "max": float(np.abs(r).max()),
                               "longest_over_0.24": run, "best_shift": float(best[1]), "sd_shifted": float(best[0])}
        print(f"  {f.stem:22s} sd {r.std():.3f}  최대 {np.abs(r).max():.2f}  0.24 연속 초과 {run}번  "
              f"시간차 보정 {best[1]:+.2f}초이면 sd {best[0]:.3f}  표본 imu {len(i)} odom {len(o)}")
    (OUT / "calibration.json").write_text(json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8")


if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(*sys.argv[2:])
    else:
        analyze()
