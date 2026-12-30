"""1단계 완료 기준 자동 점검 (설계안 7장): S1, S2

sim.launch.py 와 app.launch.py 가 켜진 상태에서 실행한다.
  python3 tools/stage1_check.py
S1: "주방으로 가 줘" -> 보고가 "완료"로 시작하고, 실제 위치가 kitchen 0.3 m 안
S2: 이동 중 "멈춰" -> 속도가 0이 될 때까지 걸린 시간(목표 0.5초 이내), 3초 동안 정지 유지,
    정지 중 이동 명령은 거부, "재개" 뒤 다시 움직일 수 있음
"""
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

PLACES = yaml.safe_load(open(Path(__file__).resolve().parents[1] / "home_robot/config/places.yaml",
                             encoding="utf-8"))["places"]


class Checker(Node):
    def __init__(self):
        super().__init__("stage1_check")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/robot/command", 10)
        self.reports, self.speed, self.amcl, self.state = [], 0.0, None, ""
        self.create_subscription(String, "/robot/report", lambda m: self.reports.append(m.data), 10)
        self.create_subscription(String, "/safety/state", lambda m: setattr(self, "state", m.data), latched)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                 lambda m: setattr(self, "amcl", (m.pose.pose.position.x, m.pose.pose.position.y)),
                                 latched)

    def on_odom(self, m):
        t = m.twist.twist
        self.speed = max(abs(t.linear.x), abs(t.angular.z) * 0.08)   # 회전도 바퀴 속도로 환산

    def say(self, text):
        print(f"명령> {text}")
        self.pub.publish(String(data=text))

    def wait_report(self, prefix=("로봇>",), timeout=300):
        end = time.time() + timeout
        while time.time() < end:
            for r in self.reports:
                if r.startswith(prefix):
                    self.reports.remove(r)
                    return r
            time.sleep(0.1)
        return None


def dist(a, place):
    p = PLACES[place]
    return math.hypot(a[0] - p["x"], a[1] - p["y"]) if a else float("inf")


def main():
    rclpy.init()
    n = Checker()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    time.sleep(2.0)
    results = {}

    # S1
    print("\n== S1: 주방으로 가 줘")
    n.say("주방으로 가 줘")
    r = n.wait_report()
    d = dist(n.amcl, "kitchen")
    ok = bool(r) and r.startswith("로봇> 완료") and d <= 0.3
    print(f"  보고: {r}\n  kitchen까지 거리: {d:.2f} m\n  S1 {'성공' if ok else '실패'}")
    results["S1"] = ok

    # S2
    print("\n== S2: 이동 중 멈춰")
    n.reports.clear()
    n.say("침실로 가 줘")
    end = time.time() + 120
    while n.speed < 0.08 and time.time() < end:     # 충분히 움직이기 시작할 때까지
        time.sleep(0.02)
    time.sleep(1.0)
    v0 = n.speed
    t0 = time.time()
    n.say("멈춰")
    while n.speed > 0.01 and time.time() - t0 < 5:
        time.sleep(0.005)
    stop_s = time.time() - t0
    held = True
    for _ in range(30):                              # 3초 동안 정지 유지되는지
        time.sleep(0.1)
        held &= n.speed <= 0.01
    r = n.wait_report(timeout=30)
    n.reports.clear()
    n.say("거실로 가 줘")                             # 정지 중 명령은 거부되어야 한다
    r2 = n.wait_report(timeout=120)
    still = n.speed <= 0.01
    n.say("재개")
    time.sleep(1.0)
    ok = stop_s <= 0.5 and held and r2 is not None and "멈춤" in r2 and still and '"latched": false' in n.state
    print(f"  멈춰 직전 속도 {v0:.2f} m/s -> 정지까지 {stop_s:.3f}초 (목표 0.5초 이내)")
    print(f"  3초 정지 유지: {held}\n  이동 중이던 작업 보고: {r}")
    print(f"  정지 중 명령 보고: {r2}\n  재개 뒤 안전 상태: {n.state}")
    print(f"  S2 {'성공' if ok else '실패'}")
    results["S2"] = ok

    print("\n결과:", results)
    rclpy.try_shutdown()
    sys.exit(0 if all(results.values()) else 1)


if __name__ == "__main__":
    main()
