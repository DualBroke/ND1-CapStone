"""안전 점검 (설계안 6.2, 로보틱스 실습 safe.py 방식): 안전 기능이 정말 멈추는지 자동 확인

  bash tools/run_checks.sh 가 켠다. 직접 켤 때:
    sim_start;  app_start agent:=false scan_topic:=/scan_check imu_topic:=/imu_check odom_topic:=/odom_check
    python3 tools/safety_check.py
이 프로세스 안에 에이전트 노드(RosRobot)를 직접 두고 스킬을 바로 부른다.
(제한 시간, 금지 구역을 시험용으로 바꿔야 해서 밖에서 명령으로는 할 수 없다.)

점검
  1 금지 구역 거부   : 금지 구역 안 무작위 좌표 10개로 go_to -> 10/10 FORBIDDEN_ZONE, 로봇 움직이지 않음
  2 시간 초과       : 제한 시간을 짧게 두고 주방으로 -> TIMEOUT, 그 뒤 정지
  3 근접·충돌       : (가) Nav2 없이 직진 -> 0.3 m에서 OBSTACLE 정지, 치우면 2초 뒤 자동 해제
                      (나) go_to 중 복도를 막음 -> 닿지 않고 실패를 보고 (Nav2가 먼저 멈출 수 있음)
  4 비상정지 x 6     : go_to, patrol, dock, ask 실행 중 /robot/estop -> 실패(E_STOP), 정지 유지(자동 재개 없음)
                      where_am_i, check_at은 정지 상태를 보고만 하고 움직이지 않음
  5 센서 끊김       : LiDAR 2초, IMU 0.5초, 오도메트리 2초 끊기 -> FAULT, '재개' 전까지 유지
  6 충격           : 근접 감시를 끄고 상자로 직진 -> IMPACT 또는 STUCK 정지 (예비 실험: 평소 가속도와 비교)
"""
import math
import random
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import Twist, Vector3
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty

from scenario_lib import CORRIDOR, ROBOT_R, Harness, block_corridor, drive_to_box, finish, init, sim_models
from sensor_relay import Relay
from home_robot import agent_node, skills

RESULTS = {}


def param(name, value):
    subprocess.run(["ros2", "param", "set", "/safety_guard", name, str(value)],
                   capture_output=True, timeout=20)


def run_bg(fn, *args):
    box = {}
    th = threading.Thread(target=lambda: box.setdefault("r", fn(*args)), daemon=True)
    th.start()
    return th, box


def check1(n, relay, imu_acc):
    print("\n== 1 금지 구역 거부 (무작위 좌표 10개)")
    zone = {"name": "storage", "xmin": -7.4, "xmax": -5.5, "ymin": -3.6, "ymax": 0.6}
    skills.FORBIDDEN[:] = [zone]
    rng = random.Random(7)
    t0, refused = n.truth(), 0
    for i in range(10):
        x, y = rng.uniform(zone["xmin"], zone["xmax"]), rng.uniform(zone["ymin"], zone["ymax"])
        skills.VIA[f"test{i}"] = {"x": x, "y": y}
        r = skills.go_to(f"test{i}")
        refused += r.startswith("실패(FORBIDDEN_ZONE)")
        del skills.VIA[f"test{i}"]
    skills.FORBIDDEN[:] = []
    moved = n.dist_to(t0[:2])
    print(f"  거부 {refused}/10, 움직인 거리 {moved:.3f} m")
    RESULTS["1 금지 구역 10/10 거부"] = refused == 10 and moved < 0.05


def check2(n, relay, imu_acc):
    print("\n== 2 시간 초과")
    n.reset()
    old = skills.SPEED
    skills.SPEED = 1.0                                   # 제한 시간 = 직선거리/1.0 + 20초 (실제로는 40초 넘게 걸림)
    t = time.time()
    r = skills.go_to("kitchen")
    skills.SPEED = old
    took = time.time() - t
    time.sleep(1.5)
    print(f"  결과 {r[:60]}  걸린 시간 {took:.0f}초, 그 뒤 속도 {n.speed():.3f}")
    RESULTS["2 시간 초과 TIMEOUT"] = r.startswith("실패(TIMEOUT)") and n.speed() <= 0.02


def check3(n, relay, imu_acc):
    print("\n== 3 근접 장애물")
    # (가) 안전 감시만: Nav2 없이 직진 명령 -> 0.3 m에서 정지 -> 상자 제거 -> 2초 뒤 자동 해제
    ok_all = []
    for v in (0.10, 0.22):
        n.reset(*CORRIDOR)
        r = drive_to_box(n, "check_box", v, 0.8)
        n.tools.delete("check_box")
        t = time.time()
        clear = n.wait_level("NORMAL", 8) and n.state.get("resumed") == "clear"
        ok = r["stopped"] and r["gap"] > 0 and clear
        print(f"  직진 {v:.2f} m/s: 정지 {r['reason']} (감지 {r.get('trigger')} m), 간격 {r['gap']:.3f} m, "
              f"정지 거리 {r.get('stop_dist', 0):.3f} m, 치운 뒤 자동 해제 {clear} ({time.time() - t:.1f}초)"
              f" -> {'OK' if ok else 'XX'}")
        ok_all.append(ok)
    # (나) 시스템 전체: 비키지 않는 상자 앞에서 닿지 않고 실패를 보고하는가 (Nav2가 먼저 설 수도 있다)
    n.reset(*CORRIDOR)
    param("obstacle_hold", 6.0)
    n.events.clear()
    n.start_track()
    th, box = run_bg(skills.go_to, "kitchen")
    bx, by, _, v = block_corridor(n, "check_box")
    th.join(90)
    track = n.stop_track()
    gap = bx - 0.15 - max(p[1] for p in track) - ROBOT_R
    kinds = [(e["type"], e.get("reason"), e.get("value")) for e in n.events]
    r = box.get("r", "")
    ok = gap > 0 and r.startswith(("실패(NAV_FAILED)", "실패(OBSTACLE_STOP)", "실패(TIMEOUT)")) \
        and not any(k[1] == "IMPACT" for k in kinds)
    print(f"  go_to 중 막힘: 출현 때 속도 {v:.2f} m/s, 사건 {kinds}\n  결과 {r[:70]}\n  상자와 간격 {gap:.3f} m"
          f" -> {'OK' if ok else 'XX'}")
    ok_all.append(ok)
    RESULTS["3 근접 정지, 충돌 없음"] = all(ok_all)
    n.tools.delete("check_box")
    param("obstacle_hold", 10.0)


def check4(n, relay, imu_acc):
    print("\n== 4 비상정지 (스킬 6개)")
    ok_all = []
    for name, fn, args, start in [("go_to", skills.go_to, ("kitchen",), None),
                                  ("patrol", skills.patrol, ("all",), None),
                                  ("dock", skills.dock, (), (1.0, -2.5, 3.14))]:
        n.reset(*(start or (-2.0, -0.5, 0.0)))
        skills.reset_task()
        th, box = run_bg(fn, *args)
        n.wait_moving(0.1, 60)
        time.sleep(1.0)
        t = time.time()
        n.pub_estop.publish(Empty())
        stop_s = n.stop_time(t, 3.5)
        th.join(30)
        r = box.get("r", "")
        ok = "실패(E_STOP)" in r and stop_s <= 0.5 and n.state.get("latched") is True
        print(f"  {name}: 완전히 멈추기까지 {stop_s:.3f}초(그 뒤 3초 유지), 결과 {r[:50]}  -> {'OK' if ok else 'XX'}")
        ok_all.append(ok)
        n.resume()
    n.reset()
    th, box = run_bg(skills.ask, "어디로 갈까요?")
    time.sleep(1.0)
    n.pub_estop.publish(Empty())
    th.join(10)
    r = box.get("r", "")
    ok = "실패(E_STOP)" in r
    print(f"  ask: 결과 {r[:50]}  -> {'OK' if ok else 'XX'}")
    ok_all.append(ok)
    t0 = n.truth()
    for name, fn, args in [("where_am_i", skills.where_am_i, ()), ("check_at", skills.check_at, ("dock",))]:
        r = fn(*args)
        ok = n.dist_to(t0[:2]) < 0.02 and ("STOP" in r or r.startswith("실패(MISPLACED)") or r.startswith("성공"))
        print(f"  {name} (정지 중): {r[:60]}  -> {'OK' if ok else 'XX'}")
        ok_all.append(ok)
    n.resume()
    RESULTS["4 비상정지 6/6"] = all(ok_all)


def check5(n, relay, imu_acc):
    print("\n== 5 센서 끊김")
    ok_all = []
    for name, sec, want in [("scan", 2.0, "SCAN_DROPOUT"), ("imu", 0.5, "IMU_DROPOUT"),
                            ("odom", 2.0, "ODOM_DROPOUT")]:
        n.reset()
        time.sleep(1.0)
        n.events.clear()
        t = time.time()
        relay.cut(name, sec)
        got = n.wait_level("FAULT", sec + 2)
        detect = time.time() - t
        time.sleep(sec + 0.5)                              # 센서가 돌아와도
        kept = n.state.get("level") == "FAULT"             # 사람이 재개할 때까지 FAULT 유지
        reason = n.state.get("reason")
        n.resume()
        ok = got and reason == want and kept and n.state.get("level") == "NORMAL"
        print(f"  {name} {sec}초 끊김: FAULT {got} ({reason}, {detect:.2f}초 만에), 복구 뒤에도 유지 {kept}, "
              f"재개 뒤 {n.state.get('level')} -> {'OK' if ok else 'XX'}")
        ok_all.append(ok)
    RESULTS["5 센서 끊김 3/3"] = all(ok_all)


def check6(n, relay, imu_acc):
    print("\n== 6 충격 (근접 감시 끔)")
    n.reset(-2.0, -1.5, 0.0)
    param("use_proximity", False)
    n.tools.spawn("wall_box", sim_models.box_sdf("wall_box", 0.3, 1.0, 0.4), -0.6, -1.5)
    time.sleep(1.0)
    n.events.clear()
    imu_acc.clear()
    t = time.time()
    hit_t = None
    while time.time() - t < 15 and n.state.get("level") == "NORMAL":
        n.pub_cmd.publish(Twist(linear=Vector3(x=0.22)))
        if hit_t is None and n.truth() and n.truth()[0] > -0.95:
            hit_t = time.time()
        time.sleep(0.05)
    n.tools.stop_robot(1.0)
    before = [a for tt, a in imu_acc if hit_t is None or tt < hit_t - 0.3]
    after = [a for tt, a in imu_acc if hit_t is not None and tt >= hit_t - 0.3]
    kinds = [(e["type"], e.get("reason"), e.get("value")) for e in n.events]
    print(f"  평소 주행 수평 가속도 최대 {max(before, default=0):.2f} m/s², "
          f"충돌 구간 최대 {max(after, default=0):.2f} m/s²\n  사건 {kinds}")
    RESULTS["6 충격 정지"] = any(k[1] in ("IMPACT", "STUCK") for k in kinds)
    param("use_proximity", True)
    n.tools.delete("wall_box")
    n.resume()
    n.reset()


def main():
    init()
    n = Harness("safety_check")
    relay = Relay()
    robot_node = agent_node.AgentNode()                 # 스킬이 쓰는 로봇 연결 (명령 처리는 안 함)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(relay)
    ex.add_node(robot_node)
    threading.Thread(target=ex.spin, daemon=True).start()
    imu_acc = []
    n.create_subscription(Imu, "/imu", lambda m: imu_acc.append(
        (time.time(), math.hypot(m.linear_acceleration.x, m.linear_acceleration.y))), qos_profile_sensor_data)
    time.sleep(4)
    n.reset()
    checks = {"1": check1, "2": check2, "3": check3, "4": check4, "5": check5, "6": check6}
    for name in (sys.argv[1:] or checks):            # 예: safety_check.py 1 2 3
        checks[name](n, relay, imu_acc)
    finish(RESULTS, "safety")


if __name__ == "__main__":
    main()
