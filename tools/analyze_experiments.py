"""실험 결과 분석과 그래프 (설계안 5.4). ROS 없이 돌아가므로 Windows 파이썬에서도 실행된다.

  python tools/analyze_experiments.py            # 있는 자료만으로 표와 그래프를 모두 다시 만든다
입력: logs/experiments/runs/*.jsonl, *.npz, e5_llm.json, eval_시드.json
출력: results/summary.json, results/*.png  (logs/는 깃에 안 올라가므로 보고서용은 여기에 둔다)
"""
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
import numpy as np                                    # noqa: E402
from matplotlib import font_manager                   # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot.kalman import SlipDetector            # noqa: E402

EXP, OUT = ROOT / "logs/experiments", ROOT / "results"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, SUB, GRID = "#191919", "#666666", "#e4e4e4"
for f in ("C:/Windows/Fonts/malgun.ttf", "/mnt/c/Windows/Fonts/malgun.ttf"):
    if Path(f).exists():
        font_manager.fontManager.addfont(f)
        plt.rcParams["font.family"] = "Malgun Gothic"
        break
plt.rcParams.update({
    "axes.unicode_minus": False, "font.size": 10, "text.color": INK, "axes.labelcolor": SUB,
    "xtick.color": SUB, "ytick.color": SUB, "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left", "legend.frameon": False,
    "figure.dpi": 150, "lines.linewidth": 2, "lines.solid_capstyle": "round"})
S = {}


def save(fig, name):
    fig.tight_layout()
    fig.savefig(OUT / name)
    plt.close(fig)
    print("그림", name)


def rows(exp):
    d = defaultdict(list)
    for f in sorted((EXP / "runs").glob(f"{exp}_*.jsonl")):
        for x in open(f, encoding="utf-8"):
            r = json.loads(x)
            d[r["cond"]].append(r)
    return d


def ms(v):
    v = [x for x in v if x is not None]
    return (round(float(np.mean(v)), 4), round(float(np.std(v, ddof=1)), 4) if len(v) > 1 else 0.0) if v else (None, None)


def wilson(k, n, z=1.96):
    """성공률의 95% 신뢰구간 (횟수가 적어 정규근사 대신 Wilson)"""
    if n == 0:
        return 0, 1
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0, c - h), min(1, c + h)


def dots(ax, groups, labels, color, ylabel, line=None):
    """조건마다 모든 회의 값(옅은 점)과 평균(진한 점)"""
    rng = np.random.default_rng(0)
    for i, g in enumerate(groups):
        ax.scatter(i + rng.uniform(-.12, .12, len(g)), g, s=16, color=color, alpha=.35, linewidths=0)
        if len(g):
            ax.scatter([i], [np.mean(g)], s=64, color=color, edgecolors="white", linewidths=1.5, zorder=3)
            ax.annotate(f"{np.mean(g):.2f}", (i, np.mean(g)), (9, 0), textcoords="offset points", va="center",
                        fontsize=9, color=INK)
    ax.set_xticks(range(len(labels)), labels)
    ax.set_xlim(-.5, len(labels) - .3)
    ax.set_ylabel(ylabel)
    ax.set_ylim(0, None)
    ax.grid(axis="x", visible=False)


def rate(ax, ks, ns, labels, title):
    p = [k / n * 100 if n else 0 for k, n in zip(ks, ns)]
    ax.bar(range(len(p)), p, width=.4 if len(p) > 3 else .25, color=BLUE)
    ax.set_xlim(-.6, len(p) - .4)
    for i, (k, n) in enumerate(zip(ks, ns)):
        ax.annotate(f"{k}/{n}", (i, p[i]), (0, 3), textcoords="offset points", ha="center", fontsize=9)
    ax.set_xticks(range(len(labels)), labels)
    ax.set_ylim(0, 112)
    ax.set_yticks([0, 50, 100])
    ax.set_ylabel("%")
    ax.set_title(title)
    ax.grid(axis="x", visible=False)


# ---------- 센서 기록 다시 계산 ----------
def load(cond):
    f = EXP / "runs" / f"{cond}.npz"
    return dict(np.load(f)) if f.exists() else None


def replay(raw, noise=0.0, bias=0.0, seed=0, **par):
    """기록한 자이로·엔코더를 SlipDetector에 시간 순서대로 넣는다. 안전 감시와 같은 코드다.
    noise, bias: 기록한 자이로에 더하는 노이즈와 편향(합성 조건)"""
    imu, od, cmd = raw["imu"], raw["odom"], raw["cmd"]
    g = imu[:, 1] + bias + (np.random.default_rng(seed).normal(0, noise, len(imu)) if noise else 0)
    det = SlipDetector(**par)
    ci, oi, still, out = 0, 0, True, []
    for t, w in zip(imu[:, 0], g):
        while ci < len(cmd) and cmd[ci, 0] <= t:
            still = abs(cmd[ci, 1]) <= 1e-3 and abs(cmd[ci, 2]) <= 1e-3
            ci += 1
        det.imu(w, t, still)
        while oi < len(od) and od[oi, 0] <= t:
            level, r, bound, _ = det.odom(od[oi, 2])
            out.append((od[oi, 0], od[oi, 2], det.kf.x, r, bound, {"": 0, "CAUTION": 1, "STOP": 2}[level]))
            oi += 1
    return np.array(out)


def real_slip(raw, a, b, w=0.3, dur=0.3):
    """정답: 엔코더와 실제 각속도(또는 선속도) 차이가 dur초 넘게 이어졌는가."""
    od, tr = raw["odom"], raw["truth"]
    od = od[(od[:, 0] >= a) & (od[:, 0] <= b)]
    if len(od) < 5:
        return False
    dw = np.abs(od[:, 2] - np.interp(od[:, 0], tr[:, 0], tr[:, 2]))
    start = None
    for t, big in zip(od[:, 0], dw > w):
        start = (start if start is not None else t) if big else None
        if start is not None and t - start >= dur:
            return True
    return False


# ---------- 실험별 ----------
def e1():
    d, order = rows("E1"), ["orig", "1.0", "0.3", "0.1", "0.05", "0.02"]
    order = [m for m in order if d.get(f"E1_{m}")]
    if not order:
        return
    t = {}
    for m in order:
        g, raw = d[f"E1_{m}"], load(f"E1_{m}")
        slip = [real_slip(raw, *s) for s in raw["spans"]] if raw else []
        det = [any(e[1] == "SLIP" for e in r["events"]) for r in g]
        t[m] = {"n": len(g), "ok": sum(r["ok"] for r in g), "end": ms([r["end"] for r in g if r["ok"]]),
                "odom_err": ms([r["odom_err"] for r in g]),
                "real_slip": sum(slip), "detected": sum(a and b for a, b in zip(slip, det)),
                "false_alarm": sum(b and not a for a, b in zip(slip, det)),
                "slip_stop": sum(any(e[0] == "STOP" and e[1] == "SLIP" for e in r["events"]) for r in g),
                "other_stop": sum(any(e[0] in ("STOP", "FAULT") and e[1] != "SLIP" for e in r["events"]) for r in g)}
    S["E1"] = t
    lab = ["기본\n(100000)" if m == "orig" else m for m in order]
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.4))
    rate(ax[0], [t[m]["ok"] for m in order], [t[m]["n"] for m in order], lab, "이동 성공률")
    rate(ax[1], [t[m]["slip_stop"] for m in order], [t[m]["n"] for m in order], lab, "미끄러짐으로 정지한 비율")
    arrived = [m for m in order if t[m]["ok"]]           # 멈춘 주행은 거의 움직이지 않아 오차가 의미 없다
    dots(ax[2], [[r["odom_err"] for r in d[f"E1_{m}"] if r["ok"]] for m in arrived],
         [x for m, x in zip(order, lab) if m in arrived], BLUE, "m")
    ax[2].set_title("오도메트리 누적 오차 (도착한 주행)")
    for a in ax:
        a.set_xlabel("바퀴 마찰 계수 μ")
    save(fig, "e1_friction.png")


def slip_timeline():
    low = next((m for m in ("0.02", "0.05", "0.1") if S.get("E1", {}).get(m, {}).get("slip_stop")), None)
    if not low or load("E1_orig") is None:
        return
    fig, axs = plt.subplots(2, 2, figsize=(11, 5.4), sharey="row")
    for c, (m, name) in enumerate([("orig", "기본 마찰"), (low, f"μ = {low}")]):
        raw = load(f"E1_{m}")
        o = replay(raw)
        a, b = raw["spans"][1 if len(raw["spans"]) > 1 else 0]
        cut = o[(o[:, 0] >= a) & (o[:, 0] <= b)]
        mv = np.nonzero(np.abs(cut[:, 1]) > 0.05)[0]
        t0 = cut[mv[0], 0] - 1 if len(mv) else a
        cut = cut[(cut[:, 0] >= t0) & (cut[:, 0] <= t0 + 12)]
        x = cut[:, 0] - t0
        ax = axs[0, c]
        ax.plot(x, cut[:, 1], color=ORANGE, label="바퀴(엔코더) ω")
        ax.plot(x, cut[:, 2], color=BLUE, label="칼만 추정 ω (자이로)")
        ax.set_title(name)
        ax = axs[1, c]
        ax.plot(x, cut[:, 3], color=BLUE, label="차이 r")
        ax.plot(x, cut[:, 4], color=SUB, lw=1.5, ls=(0, (4, 3)), label=f"3σ 경계 ±{cut[-1, 4]:.2f}")
        ax.plot(x, -cut[:, 4], color=SUB, lw=1.5, ls=(0, (4, 3)))
        hit = np.nonzero(cut[:, 5] == 2)[0]
        if len(hit):
            ax.axvline(x[hit[0]], color=INK, lw=1.5)
            ax.annotate("정지 판정", (x[hit[0]], -0.05), (-5, -14), textcoords="offset points", fontsize=9, ha="right")
        ax.set_xlabel("시간 [s]")
    axs[0, 0].set_ylabel("rad/s")
    axs[1, 0].set_ylabel("rad/s")
    axs[0, 0].legend(fontsize=9)
    axs[1, 0].legend(fontsize=9)
    save(fig, "e1_slip_timeline.png")


def e2():
    d = rows("E2")
    if not d:
        return
    keys = sorted(d, key=lambda k: d[k][0]["scan_sd"])
    S["E2"] = {k: {"n": len(d[k]), "ok": sum(r["ok"] for r in d[k]), "loc_mean": ms([r["loc_mean"] for r in d[k]]),
                   "loc_max": ms([r["loc_max"] for r in d[k]]), "end": ms([r["end"] for r in d[k] if r["ok"]]),
                   "near_alarm": sum(any(e[1] in ("NEAR_OBSTACLE", "OBSTACLE") for e in r["events"]) for r in d[k])}
               for k in keys}
    lab = [f"{d[k][0]['scan_sd']:.2f}" for k in keys]
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.4))
    rate(ax[0], [S["E2"][k]["ok"] for k in keys], [len(d[k]) for k in keys], lab, "이동 성공률")
    dots(ax[1], [[r["loc_mean"] for r in d[k]] for k in keys], lab, BLUE, "m")
    ax[1].set_title("위치 추정 오차(주행 중 평균)")
    rate(ax[2], [S["E2"][k]["near_alarm"] for k in keys], [len(d[k]) for k in keys], lab, "근접 경보가 울린 주행")
    for a in ax:
        a.set_xlabel("LiDAR 노이즈 표준편차 [m]")
    save(fig, "e2_lidar_noise.png")


def stop_stats(g):
    st = [r for r in g if r["stopped"]]
    out = {"n": len(g), "not_started": sum(not r.get("started", True) for r in g)}
    g = [r for r in g if r.get("started", True)]
    if not g:
        return out
    why = {k: sum(r["reason"] == k for r in g) for k in {r["reason"] for r in g if r["reason"]}}
    return {**out, "stopped": len(st), "reason": why, "collision": sum(r["collision"] for r in g),
            "gap": ms([r["gap"] for r in g]), "gap_min": round(min(r["gap"] for r in g), 3),
            "ahead_real": ms([r["ahead_real"] for r in g]), "t_detect": ms([r["t_detect"] for r in st]),
            "t_halt": ms([r["t_halt"] for r in st]), "line_dist": ms([r["line_dist"] for r in st]),
            "line_max": round(max(r["line_dist"] for r in st), 3) if st else None,
            "auto_resume": sum(r["auto_resume"] for r in st)}


def e3():
    d = rows("E3")
    if not d:
        return
    S["E3"] = {k: stop_stats(g) for k, g in d.items()}
    ds = sorted({g[0]["d"] for g in d.values()})
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    rng = np.random.default_rng(0)
    for j, (v, c) in enumerate([(0.10, BLUE), (0.22, ORANGE)]):
        for i, x in enumerate(ds):
            g = [r["gap"] for r in d.get(f"E3_{v:.2f}_{x}", [])]
            if g:
                px = i + (j - .5) * .3
                ax[0].scatter(px + rng.uniform(-.06, .06, len(g)), g, s=16, color=c, alpha=.35, linewidths=0)
                ax[0].scatter([px], [np.mean(g)], s=64, color=c, edgecolors="white", linewidths=1.5, zorder=3,
                              label=f"{v:.2f} m/s" if i == 0 else None)
    ax[0].set_xticks(range(len(ds)), [str(x) for x in ds])
    ax[0].set_ylim(0, None)
    ax[0].set_xlabel("상자가 나타난 거리 [m] (로봇 중심 기준)")
    ax[0].set_ylabel("m")
    ax[0].set_title("멈춘 뒤 상자와의 간격 (0이면 충돌)")
    ax[0].legend(title="속도", fontsize=9)
    # 감지선 0.3 m를 넘은 뒤 실제로 간 거리. 코앞(0.35) 조건은 감지선 근처에서 나타나므로 뺀다
    vs = [0.10, 0.22]
    meas = [[r["line_dist"] for k, g in d.items() for r in g if r["v"] == v and r["stopped"] and r["d"] >= .6] for v in vs]
    theo = [v * 0.2 for v in vs]
    S["E3_stop"] = {f"{v:.2f}": {"n": len(m), "measured": ms(m), "max": round(max(m), 3) if m else None,
                                 "theory_reaction": round(t, 3), "theory_mu0.05": round(t + v * v / (2 * .05 * 9.81), 3)}
                    for v, m, t in zip(vs, meas, theo)}
    for i, m in enumerate(meas):
        ax[1].scatter(i + rng.uniform(-.1, .1, len(m)), m, s=16, color=BLUE, alpha=.35, linewidths=0)
        if m:
            ax[1].scatter([i], [np.mean(m)], s=64, color=BLUE, edgecolors="white", linewidths=1.5, zorder=3,
                          label="측정 (진한 점은 평균)" if i == 0 else None)
        ax[1].plot([i - .25, i + .25], [theo[i]] * 2, color=ORANGE, label="이론: 속도 × LiDAR 주기 0.2초" if i == 0 else None)
        w = S["E3_stop"][f"{vs[i]:.2f}"]["theory_mu0.05"]
        ax[1].plot([i - .25, i + .25], [w] * 2, color=AQUA, label="이론: 위 + 제동거리(μ = 0.05)" if i == 0 else None)
    ax[1].set_xticks([0, 1], ["0.10 m/s", "0.22 m/s"])
    ax[1].set_xlim(-.5, 1.5)
    ax[1].set_ylim(0, None)
    ax[1].set_ylabel("m")
    ax[1].set_title("감지선(0.3 m)을 넘은 뒤 멈출 때까지 간 거리")
    ax[1].legend(fontsize=9, loc="upper left")
    ax[1].grid(axis="x", visible=False)
    save(fig, "e3_sudden_obstacle.png")


def e4():
    d = rows("E4")
    if not d:
        return
    keys = sorted(d, key=lambda k: (d[k][0]["gyro_sd"], d[k][0]["bias"]))
    t = {}
    for k in keys:
        raw, sd = load(k), d[k][0]["gyro_sd"]
        if raw is None:
            continue
        t[k] = {"n": len(raw["spans"]), "ok": sum(r["ok"] for r in d[k])}
        for rn, r in (("R고정", 2e-4), ("R맞춤", sd)):
            for bn, bc in (("보정", True), ("보정없음", False)):
                o = replay(raw, gyro_sd=r, bias_correct=bc)
                al = [(o[(o[:, 0] >= a) & (o[:, 0] <= b)][:, 5] > 0).any() for a, b in raw["spans"]]
                t[k][f"{rn}·{bn}"] = {"alarm": int(sum(al)), "r_sd": round(float(np.std(o[:, 3])), 4)}
    S["E4"] = t
    # 설계 조건에서는 경계가 넓어 차이가 안 날 수 있다 -> 같은 기록에 더 큰 편향을 더해 어디서 무너지는지 본다(합성)
    base = next((load(k) for k in keys if d[k][0]["gyro_sd"] == 2e-4 and d[k][0]["bias"] == 0), None)
    if base is None:
        return
    bs, sweep = [0, .005, .05, .1, .15, .2, .25, .3], {}
    for bn, bc in (("편향 보정 있음", True), ("편향 보정 없음", False)):
        sweep[bn] = []
        for b0 in bs:
            o = replay(base, bias=b0, bias_correct=bc)
            sweep[bn].append(int(sum((o[(o[:, 0] >= a) & (o[:, 0] <= b)][:, 5] > 0).any() for a, b in base["spans"])))
    n = len(base["spans"])
    S["E4_bias_sweep"] = {"bias": bs, "n": n, **sweep}
    fig, ax = plt.subplots(figsize=(7, 3.6))
    for (name, v), c in zip(sweep.items(), (BLUE, ORANGE)):
        ax.plot(bs, [x / n * 100 for x in v], color=c, marker="o", ms=7, mec="white", label=name)
    ax.set_ylim(-4, 108)
    ax.set_xlabel("자이로 편향 [rad/s] (실제 주행 기록에 더한 합성 조건)")
    ax.set_ylabel("오경보가 난 주행 [%]")
    ax.set_title("편향이 커지면 보정 없이는 정상 주행도 미끄러짐으로 본다")
    ax.legend(fontsize=9)
    save(fig, "e4_gyro_bias.png")


def e5():
    f = EXP / "e5_llm.json"
    if not f.exists():
        return
    j = json.loads(f.read_text(encoding="utf-8"))
    S["E5"] = {m: v["summary"] for m, v in j["models"].items()}
    ms_ = list(S["E5"])
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.2))
    rate(ax[0], [sum(r["ok"] for r in j["models"][m]["records"]) for m in ms_],
         [S["E5"][m]["n"] for m in ms_], ms_, "지시 해석 정확도")
    dots(ax[1], [[r["ms"] / 1000 for r in j["models"][m]["records"] if r["intent"] != "STOP"] for m in ms_],
         ms_, BLUE, "초")
    ax[1].set_title("문장 하나를 해석하는 시간")
    save(fig, "e5_llm.png")


def e6():
    d = rows("E6")
    if not d:
        return
    S["E6"] = {k: stop_stats(d[k]) for k in d}
    keys = sorted((k for k in d if any(r["stopped"] for r in d[k]) and k != "E6_300"), key=lambda k: d[k][0]["delay"])
    lab = [f"{d[k][0]['delay'] * 1000:.0f} ms" for k in keys]
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.4))
    dots(ax[0], [[r["line_dist"] for r in d[k] if r["stopped"]] for k in keys], lab, BLUE, "m")
    for i, k in enumerate(keys):
        ax[0].plot([i - .25, i + .25], [0.22 * (0.2 + d[k][0]["delay"])] * 2, color=ORANGE,
                   label="이론: 0.22 m/s × (0.2초 + 지연)" if i == 0 else None)
    ax[0].legend(fontsize=9)
    ax[0].set_title("감지선을 넘은 뒤 멈출 때까지 간 거리")
    # 지연이 크면 상자를 보기 전에 센서 끊김(SCAN_DROPOUT)으로 먼저 서기도 한다. 간격은 상자 때문에 선 주행만 그린다
    dots(ax[1], [[r["gap"] for r in d[k] if r["stopped"]] for k in keys], lab, BLUE, "m")
    ax[1].set_title("멈춘 뒤 상자와의 간격 (0이면 충돌)")
    for a in ax:
        a.set_xlabel("LiDAR 지연")
    save(fig, "e6_delay.png")


def dr():
    """5.3 도메인 랜덤화: 미끄러짐 감지의 정지 조건(3σ를 연속 몇 번 넘으면 정지할지)을 범위별 자료로 고르고,
    고를 때 쓰지 않은 test 조건에서 비교한다. 미끄러짐 정지를 끄고 달린 기록을 다시 계산한다.
    정답: 그 주행이 실제로 목표에 도착하지 못했으면 '멈췄어야 하는 주행', 도착했으면 '멈추면 안 되는 주행'"""
    d = rows("DR")
    base = rows("E4").get("E4_0.0002_0.0", [])
    if not base or len({c[:6] for c in d}) < 3:           # narrow, wide, test가 다 있어야 한다
        return
    grid = [5, 8, 12, 20, 30, 45, 60, 90, 120, 200]
    data = defaultdict(list)                             # 범위 -> [(가장 긴 연속 횟수, 도착했나, μ)]
    for cond, g in list(d.items()) + [("E4_0.0002_0.0", base)]:
        raw = load(cond)
        if raw is None:
            continue
        o = replay(raw)
        rng = g[0].get("range", "basic")
        for r, (a, b) in zip(g, raw["spans"]):
            c = o[(o[:, 0] >= a) & (o[:, 0] <= b)]
            over = np.abs(c[:, 3]) > c[:, 4]
            best = run = 0
            for x in over:
                run = run + 1 if x else 0
                best = max(best, run)
            data[rng].append((best, r["ok"], r.get("mu")))

    def score(rs, n):
        hit = sum(b >= n and not ok for b, ok, _ in rs)
        fa = sum(b >= n and ok for b, ok, _ in rs)
        return hit, sum(not ok for _, ok, _ in rs), fa, sum(ok for _, ok, _ in rs)

    def acc(rs, n):
        h, H, f, F = score(rs, n)
        return (h + F - f) / len(rs)
    lie = [[r["mu"], round(r["end"], 2)] for g in d.values() for r in g if r["result"].startswith("성공") and not r["ok"]]
    t = {"false_success": lie, "total": sum(map(len, d.values())), "grid": grid, "runs": {k: [[b, ok, mu] for b, ok, mu in v] for k, v in data.items()}}
    for rng in ("basic", "narrow", "wide"):
        rs = data[rng]
        a = [acc(rs, n) for n in grid]
        best = [n for n, x in zip(grid, a) if x == max(a)]
        n = best[len(best) // 2]                         # 비기면 가운데 값
        h, H, f, F = score(data["test"], n)
        t[rng] = {"n_train": len(rs), "train_fail": sum(not ok for _, ok, _ in rs), "tie": best, "chosen": n,
                  "test_detect": [h, H], "test_false": [f, F], "test_acc": round(acc(data["test"], n), 3)}
    h, H, f, F = score(data["test"], 30)
    t["before_30"] = {"test_detect": [h, H], "test_false": [f, F], "test_acc": round(acc(data["test"], 30), 3)}
    S["DR"] = t
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    for ok, c, name in ((True, BLUE, "도착한 주행"), (False, ORANGE, "도착하지 못한 주행")):
        xy = [(mu, b) for k in ("narrow", "wide", "test") for b, o, mu in data[k] if o == ok]
        if xy:
            ax.scatter(*zip(*xy), s=40, color=c, edgecolors="white", linewidths=1, label=name)
    for n, name in ((30, "처음 기준 30번 (약 1초)"), (60, "고른 기준 60번 (약 2초)")):
        ax.axhline(n, color=SUB, lw=1.5, ls=(0, (4, 3)), zorder=1)
        ax.annotate(name, (0.14, n), (0, 4), textcoords="offset points", fontsize=9)
    ax.set_yscale("log")
    ax.set_yticks([20, 30, 60, 100, 200, 400], ["20", "30", "60", "100", "200", "400"])
    ax.minorticks_off()
    ax.set_ylim(17, 520)
    ax.set_xlim(0, 1.02)
    ax.set_xlabel("바퀴 마찰 계수 μ (무작위)")
    ax.set_ylabel("3σ를 연속으로 넘은 횟수(최대)")
    ax.set_title("마찰과 LiDAR 노이즈를 무작위로 바꾼 주행")
    ax.legend(fontsize=9, loc="upper right")
    save(fig, "dr_slip.png")


def localization():
    """지도에 없는 상자가 목표를 막은 문제에서 위치 추정이 얼마나 틀리는가 (설정을 바꾸기 전과 뒤)"""
    def worst(folder):
        out = []
        for f in sorted((EXP / folder).glob("*.npz")):
            z = np.load(f)["rows"]
            if f.stem.endswith("14"):                     # 14번 세션은 상자가 없는 문제
                continue
            for run in sorted(set(z[:, 0])):
                q = z[z[:, 0] == run][8:]                 # 처음 4초는 로봇을 시작 위치로 옮긴 직후라 뺀다
                out.append(round(float(np.hypot(q[:, 2] - q[:, 5], q[:, 3] - q[:, 6]).max()), 3))
        return out
    a, b, f = worst("loc_before"), worst("loc_after"), EXP / "amcl_replay.json"
    if not a or not b or not f.exists():
        return
    rep = [x for x in json.loads(f.read_text(encoding="utf-8")) if x["거리 배율"] == 1]
    S["localization"] = {"before": a, "after": b,
                         "replay": {x["alpha"]: sorted(x["최대 오차"].values()) for x in rep}}
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), gridspec_kw={"width_ratios": [1, 1.4]})
    dots(ax[0], [a, b], ["0.2 (기본값)", "0.02"], BLUE, "m")
    ax[0].set_title("시뮬레이션: 주행마다 가장 큰 위치 오차")
    dots(ax[1], [list(x["최대 오차"].values()) for x in rep], [str(x["alpha"]) for x in rep], BLUE, "m")
    ax[1].set_title("같은 기록을 설정만 바꿔 다시 계산")
    for x in ax:
        x.set_xlabel("AMCL alpha (작을수록 바퀴 거리를 더 믿음)")
    save(fig, "localization.png")


def evals():
    fs = sorted(EXP.glob("eval_*.json"))
    for f in fs:
        j = json.loads(f.read_text(encoding="utf-8"))
        rs = j["records"]
        k, n = sum(r["ok"] for r in rs), len(rs)
        S[f"eval_{j['seed']}"] = {"ok": k, "n": n, "ci95": [round(x, 3) for x in wilson(k, n)], "table": j["table"],
                                  "fails": [[r["kind"], r["text"], r.get("cause"), r["report"][:160]] for r in rs if not r["ok"]]}
        if f != fs[-1]:                                   # 그래프는 가장 최근 시드만
            continue
        names = list(j["table"])[::-1]
        fig, ax = plt.subplots(figsize=(7, 3.2))
        p = [j["table"][x][0] / j["table"][x][1] * 100 for x in names]
        ax.barh(range(len(names)), p, height=.45, color=BLUE)
        for i, x in enumerate(names):
            ax.annotate(f"{j['table'][x][0]}/{j['table'][x][1]}", (p[i], i), (5, 0), textcoords="offset points", va="center")
        ax.set_yticks(range(len(names)), names)
        ax.set_xlim(0, 112)
        ax.set_xticks([0, 50, 100])
        ax.set_xlabel("성공률 [%]")
        ax.grid(axis="y", visible=False)
        ax.set_title(f"시나리오 평가 (시드 {j['seed']}): {k}/{n} 성공")
        save(fig, f"eval_{j['seed']}.png")


def panel():
    """종합 4패널 (설계안 5.4의 7번): 평가, 마찰, 지연, 모델"""
    ev = sorted(k for k in S if k.startswith("eval_"))
    if not ev or not all(k in S for k in ("E1", "E5", "E6")):
        return
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.6))
    e = S[ev[-1]]
    names = list(e["table"])
    rate(ax[0, 0], [e["table"][k][0] for k in names], [e["table"][k][1] for k in names], names,
         f"시나리오 평가: {e['ok']}/{e['n']} 성공")
    ms_ = list(S["E1"])
    lab = ["기본" if m == "orig" else m for m in ms_]
    x = np.arange(len(ms_))
    ax[0, 1].bar(x - .17, [S["E1"][m]["ok"] / S["E1"][m]["n"] * 100 for m in ms_], width=.3, color=BLUE, label="도착")
    ax[0, 1].bar(x + .17, [S["E1"][m]["slip_stop"] / S["E1"][m]["n"] * 100 for m in ms_], width=.3, color=ORANGE,
                 label="미끄러짐 감지 후 정지")
    ax[0, 1].set_xticks(x, lab)
    ax[0, 1].set_xlabel("바퀴 마찰 계수 μ")
    ax[0, 1].set_ylabel("%")
    ax[0, 1].set_ylim(0, 125)
    ax[0, 1].set_yticks([0, 50, 100])
    ax[0, 1].grid(axis="x", visible=False)
    ax[0, 1].legend(fontsize=9, ncol=2, loc="upper center")
    ax[0, 1].set_title("마찰이 낮으면 감지하고 멈춘다")
    d = rows("E6")
    ks = [k for k in ("E6_0", "E6_100", "E6_300w") if k in d]
    dots(ax[1, 0], [[r["gap"] for r in d[k] if r["stopped"]] for k in ks], ["0 ms", "100 ms", "300 ms"][:len(ks)], BLUE, "m")
    ax[1, 0].set_title("LiDAR 지연이 크면 상자와의 간격이 준다")
    m5 = list(S["E5"])
    rate(ax[1, 1], [round(S["E5"][m]["decision_acc"] * S["E5"][m]["n"]) for m in m5], [S["E5"][m]["n"] for m in m5], m5,
         "모델별 지시 해석 정확도")
    save(fig, "summary_4panel.png")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for fn in (e1, slip_timeline, e2, e3, e4, e5, e6, dr, localization, evals, panel):
        fn()
    for x in ("E1", "E2", "E3", "E4", "E6", "DR"):
        rt = [r["rtf"] for g in rows(x).values() for r in g]
        if rt:
            S.setdefault("rtf", {})[x] = [round(min(rt), 3), round(float(np.mean(rt)), 3)]
    (OUT / "summary.json").write_text(json.dumps(S, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(S, ensure_ascii=False, indent=None)[:6000])
