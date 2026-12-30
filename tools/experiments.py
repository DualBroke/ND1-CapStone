"""E1~E4, E6 실험 (설계안 5.2, 5.3). LLM 없이 스킬(go_to)을 직접 불러 물리와 안전 감시만 잰다.

  bash tools/run_experiments.sh            # 전부 (조건마다 시뮬레이션 한 벌, 6벌씩 동시에)
  bash tools/run_experiments.sh E1 E3      # 고른 것만
  python3 tools/experiments.py list        # 조건 목록: 이름|sim 인자|app 인자
  python3 tools/experiments.py run E1_0.1 10    # 세션 안에서 조건 하나를 10회
E3·E6은 Nav2를 빼고 직진 명령만 준다(안전 감시 자체의 정지 거리를 재려고). E1·E2·E4는 go_to로 달린다.
코스: 복도(-1.0, 0.45)에서 서쪽을 보고 출발 -> 제자리에서 돌아 -> 주방. 약 4.3 m, 회전이 꼭 들어간다.
결과: logs/experiments/runs/조건.jsonl, .npz(센서 원자료). 분석과 그래프는 tools/analyze_experiments.py
"""
import json
import math
import os
import random
import sys
import threading
import time

import numpy as np

import scenario_lib as lib

OUT = lib.ROOT / "logs" / "experiments" / "runs"
RELAY = "scan_topic:=/scan_check imu_topic:=/imu_check odom_topic:=/odom_check"


def conditions():
    """이름 -> (sim 인자, app 인자, 설정)"""
    c = {}
    for mu in ("orig", "1.0", "0.3", "0.1", "0.05", "0.02"):
        c[f"E1_{mu}"] = ("" if mu == "orig" else f"mu:={mu}", "", {"mu": mu})
    for sd in ("0.01", "0.03", "0.05", "0.10"):
        c[f"E2_{sd}"] = (f"scan_sd:={sd}", "", {"scan_sd": float(sd)})
    for v in (0.10, 0.22):
        for d in (0.35, 0.6, 0.8, 1.0):             # 0.35는 설계안에 더한 "코앞" 조건
            c[f"E3_{v:.2f}_{d}"] = ("", "", {"v": v, "d": d})
    for sd in ("0.0002", "0.002", "0.02"):
        for b in ("0.0", "0.005"):
            c[f"E4_{sd}_{b}"] = (f"gyro_sd:={sd} gyro_bias:={b}", "", {"gyro_sd": float(sd), "bias": float(b)})
    for ms in (0, 100, 300):
        c[f"E6_{ms}"] = ("", RELAY, {"v": 0.22, "d": 0.8, "delay": ms / 1000})
    # 300 ms 지연 + LiDAR 주기 200 ms = 끊김 기준 0.5초라 출발하지 못한다 -> 기준을 1초로 늘려 정지 거리를 잰다
    c["E6_300w"] = ("", RELAY, {"v": 0.22, "d": 0.8, "delay": 0.3, "scan_timeout": 1.0})
    for rng_name, (mu, sd) in DR.items():
        rng = random.Random(f"dr-{rng_name}")
        for k in range(DR_N[rng_name]):
            m, s = round(rng.uniform(*mu), 3), round(rng.uniform(*sd), 3)
            c[f"DR_{rng_name}{k}"] = (f"mu:={m} scan_sd:={s}", "", {"range": rng_name, "mu": m, "scan_sd": s})
    return c


# 도메인 랜덤화 (설계안 5.3): 범위마다 μ와 LiDAR 노이즈를 균등 무작위로 뽑는다. test는 임계값을 고를 때 쓰지 않는다
DR = {"narrow": ((0.5, 1.0), (0.01, 0.03)), "wide": ((0.02, 1.0), (0.01, 0.08)), "test": ((0.02, 1.0), (0.01, 0.08))}
DR_N = {"narrow": 6, "wide": 6, "test": 8}


def run(name, reps):
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu
    from home_robot import agent_node, skills
    from safety_check import param, run_bg
    exp, cfg = name.split("_")[0], conditions()[name][2]
    lib.init()
    n = lib.Harness("exp")
    node = agent_node.AgentNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    if exp == "E6":
        from sensor_relay import Relay
        relay = Relay()
        relay.delay["scan"] = cfg["delay"]
        ex.add_node(relay)
    threading.Thread(target=ex.spin, daemon=True).start()
    raw = {"imu": [], "odom": [], "truth": [], "cmd": [], "slip": []}
    pose = {}
    st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9      # noqa: E731
    qos = QoSProfile(depth=400, reliability=ReliabilityPolicy.BEST_EFFORT)

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        pose["odom"] = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        raw["odom"].append((st(m), m.twist.twist.linear.x, m.twist.twist.angular.z))
    n.create_subscription(Imu, "/imu", lambda m: raw["imu"].append((st(m), m.angular_velocity.z)), qos)
    n.create_subscription(Odometry, "/odom", on_odom, 50)
    n.create_subscription(Odometry, "/ground_truth", lambda m: raw["truth"].append(
        (st(m), math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), m.twist.twist.angular.z)), 50)
    n.create_subscription(Twist, "/cmd_vel", lambda m: raw["imu"] and raw["cmd"].append(
        (raw["imu"][-1][0], m.linear.x, m.angular.z)), 50)
    time.sleep(2)
    if exp in ("E4", "DR"):
        param("use_slip", False)                     # 끝까지 달려 원자료를 얻는다. 판정은 나중에 다시 계산
    if "scan_timeout" in cfg:
        param("scan_timeout", cfg["scan_timeout"])
    OUT.mkdir(parents=True, exist_ok=True)
    f = open(OUT / f"{name}.jsonl", "w", encoding="utf-8")
    spans = []
    for k in range(reps):
        n.reset(-1.0, 0.45, 0.0 if exp in ("E3", "E6") else math.pi)
        skills.reset_task()
        n.events.clear()
        w0 = time.time()
        while not (raw["odom"] and raw["truth"]):
            time.sleep(0.05)
        s0 = raw["odom"][-1][0]
        res = {"cond": name, **cfg, "rep": k}
        if exp in ("E3", "E6"):
            res.update(obstacle(n, cfg))
        else:
            t0, o0, errs = n.truth(), pose["odom"], []
            th, box = run_bg(skills.go_to, "kitchen")
            while th.is_alive():
                p, t = skills.robot.pose(), n.truth()
                if p:
                    errs.append(math.hypot(p[0] - t[0], p[1] - t[1]))
                time.sleep(0.1)
            t1, o1 = n.truth(), pose["odom"]
            # 오도메트리 누적 오차: 출발 자세 기준으로 본 이동을 정답과 비교
            rel = lambda a, b: (math.cos(-a[2]) * (b[0] - a[0]) - math.sin(-a[2]) * (b[1] - a[1]),     # noqa: E731
                                math.sin(-a[2]) * (b[0] - a[0]) + math.cos(-a[2]) * (b[1] - a[1]))
            (ax, ay), (bx, by) = rel(t0, t1), rel(o0, o1)
            end = n.dist_to(lib.place_xy("kitchen"))
            res.update(result=box["r"][:70], ok=box["r"].startswith("성공") and end <= 0.3, end=end,
                       odom_err=math.hypot(ax - bx, ay - by), loc_mean=float(np.mean(errs)), loc_max=float(max(errs)))
        res["events"] = [[e["type"], e.get("reason"), e.get("value")] for e in n.events]
        s1 = raw["odom"][-1][0]
        res.update(seconds=round(time.time() - w0, 1), rtf=round((s1 - s0) / (time.time() - w0), 3))
        spans.append((s0, s1))
        f.write(json.dumps(res, ensure_ascii=False) + "\n")
        f.flush()
        print(name, k, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in res.items()
                        if a not in ("cond", "rep")}, flush=True)
    np.savez_compressed(OUT / f"{name}.npz", spans=np.array(spans), **{k: np.array(v) for k, v in raw.items() if v})
    os._exit(0)


def obstacle(n, cfg):
    """안전 감시만으로 직진 중 상자 앞에서 서기 (scenario_lib.drive_to_box). 다음 회를 위해 상자를 치운다."""
    r = lib.drive_to_box(n, "exp_box", cfg["v"], cfg["d"])
    n.tools.delete("exp_box")
    r["impact"] = any(e.get("reason") == "IMPACT" for e in n.events)
    r["auto_resume"] = r["started"] and n.wait_level("NORMAL", 8) and n.state.get("resumed") == "clear"
    return r


if __name__ == "__main__":
    if sys.argv[1] == "list":
        want = sys.argv[2:]
        for k, (s, a, _) in conditions().items():
            if not want or k.split("_")[0] in want or k in want:
                print(f"{k}|{s}|{a}")
    else:
        run(sys.argv[2], int(sys.argv[3]))
