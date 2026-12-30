"""E1 예비 실험: 마찰을 얼마나 낮춰야 바퀴가 실제로 미끄러지는가 (설계안 5.2)

  sim_start 뒤 python3 tools/slip_probe.py      (safety_guard, Nav2 명령 없이 /cmd_vel로 직접 움직인다)
조건마다 제자리 회전 1.0 rad/s 2초, 직진 0.22 m/s 2초. 엔코더(/odom)와 정답(/ground_truth) 이동량을 비교한다.
미끄러짐 비율 = 1 - 정답/엔코더
"""
import json
import math
import os
import time

from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry

from scenario_lib import ROOT, Harness, init, sim_models


def main():
    init()
    n = Harness("slip_probe")
    enc = {"v": 0.0, "w": 0.0, "t": None}
    peak = {"w": 0.0}

    def on_odom(m):                                   # 엔코더 속도를 적분 (자세 각도 접힘을 피한다)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if enc["t"] is not None and 0 < t - enc["t"] < 0.2:
            enc["v"] += m.twist.twist.linear.x * (t - enc["t"])
            enc["w"] += m.twist.twist.angular.z * (t - enc["t"])
        enc["t"] = t
        if n.truth():
            peak["w"] = max(peak["w"], abs(m.twist.twist.angular.z - n.truth()[4]))
    n.create_subscription(Odometry, "/odom", on_odom, 50)
    time.sleep(1)
    out = []

    def wait_odom():                                  # 로봇을 다시 만들면 /odom, /cmd_vel 연결에 시간이 걸린다
        enc["t"], end = None, time.time() + 10
        while (enc["t"] is None or n.count_subscribers("/cmd_vel") < 1) and time.time() < end:
            time.sleep(0.05)
        time.sleep(1.0)
        return enc["t"] is not None

    def drive(v, w):
        enc.update(v=0.0, w=0.0)
        peak["w"] = 0.0
        x0, y0, yaw, _, _ = n.truth()
        turned, t = 0.0, time.time()
        while time.time() - t < 3.0:
            on = time.time() - t < 2.0
            n.pub_cmd.publish(Twist(linear=Vector3(x=v if on else 0.0), angular=Vector3(z=w if on else 0.0)))
            now = n.truth()[2]
            turned += math.atan2(math.sin(now - yaw), math.cos(now - yaw))
            yaw = now
            time.sleep(0.02)
        moved = math.hypot(n.truth()[0] - x0, n.truth()[1] - y0)
        return (enc["w"], turned) if w else (enc["v"], moved)

    def test(label):
        if not wait_odom():
            print(f"{label}: /odom이 나오지 않는다")
            return
        ew, tw = drive(0.0, 1.0)
        pk = peak["w"]
        ev, tv = drive(0.22, 0.0)
        r = {"cond": label, "turn_enc": ew, "turn_true": tw, "turn_slip": 1 - tw / ew if ew else float('nan'),
             "line_enc": ev, "line_true": tv, "line_slip": 1 - tv / ev if ev else float('nan'), "w_diff_peak": pk}
        out.append(r)
        print(f"{label:24s} 회전 엔코더 {ew:5.2f} 정답 {tw:5.2f} 미끄러짐 {r['turn_slip']:6.1%} (각속도 차 최대 {pk:.2f}) | "
              f"직진 엔코더 {ev:.3f} 정답 {tv:.3f} 미끄러짐 {r['line_slip']:6.1%}")

    for mu in (None, 0.05, 0.02, 0.01, 0.005, 0.002):          # 바퀴 마찰
        n.tools.respawn_robot(sim_models.robot_sdf(mu=mu), -2.0, -2.0)
        time.sleep(0.5)
        test(f"바퀴 mu={mu or '원본'}")
    n.tools.respawn_robot(sim_models.robot_sdf(), -2.0, -0.6)
    for mu, thick in ((0.02, 0.004), (0.002, 0.004), (0.002, 0.02)):     # 바닥 판
        n.tools.spawn("ice", sim_models.patch_sdf("ice", 1.6, 1.6, mu, thick), -2.0, -2.5)
        n.tools.teleport("burger", -2.0, -2.5, 0.0, thick / 2 + 0.01)
        time.sleep(0.5)
        test(f"판 mu={mu} 두께 {thick*1000:.0f}mm")
        n.tools.teleport("burger", -2.0, -0.6)
        n.tools.delete("ice")
    d = ROOT / "logs/experiments"
    d.mkdir(parents=True, exist_ok=True)
    (d / "e1_probe.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    os._exit(0)


if __name__ == "__main__":
    main()
