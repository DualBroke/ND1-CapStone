"""사람형 로봇 기능의 실험과 그림 (Gazebo 없이, 여러 프로세스로 30초쯤).  python tools/human_experiments.py
 H-E1 불 알아채기: 센서 하나로 얼마나 빨리, 요리하는 열에 헛경보는 몇 번, 불의 세기는 얼마나 맞게 셈하나
 H-E2 화재 대응 순서: 불의 빠르기와 사람의 위치를 바꿔 가며, 예행연습이 고른 방법과 늘 같은 방법을 견준다
 H-E3 머리 센서: 머리 높이 물건이 있는 집 200채에서, 물건을 아는 로봇과 모르는 로봇의 안내
 H-E4 예상과 실제: 무작위 평가(run_human_eval.sh)에서 실제로 움직인 기록을 예상한 시간과 견준다. 이것만 다시: python tools/human_experiments.py real
결과: results/human.json, results/h1_fire.png, h2_strategy.png, h3_head.png, h4_rehearsal.png
H-E2, H-E3은 fire_model·rehearse의 간단한 계산 안에서 잰 값이다. Gazebo에서 확인한 값은 tools/human_check.py가 낸다.
"""
import glob
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot import fire_model as fm, map_check, paths, rehearse as rh      # noqa: E402

BLUE, ORANGE, GREEN, INK, INK2, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e7e7e7"
SPEEDS = {"slow": "천천히", "medium": "보통", "fast": "빠르게"}


# ---------- H-E1 ----------
def burn(a):
    site, speed, seed = a
    f, w, rows, found = fm.Fire(seed), fm.Watch(), [], None
    rng = np.random.default_rng(seed)
    alpha = fm.ALPHA[speed] * math.exp(rng.normal(0, 0.25))
    for t in range(90 + 200):
        if t == 90:
            f.start(site, alpha)
        for _ in range(10):
            f.step(0.1)
        got = w.add(f.t, f.read())
        if t >= 90:
            if got and found is None:
                found = t - 90
            rows.append((t - 90, f.q, w.growth(fm.SITES[site][0], site)[0] if t >= 100 else 0.0, float(f.sensor[fm.NAMES.index(fm.SITES[site][0])])))
        elif got:
            found = -1
    return site, speed, found, rows


def cook(a):
    kw, seed = a
    f, w = fm.Fire(seed), fm.Watch()
    for t in range(90 + 1200):                  # 20분 요리
        if t == 90:
            f.cook(kw)
        for _ in range(5):
            f.step(0.2)
        if w.add(f.t, f.read()):
            return kw, 1
    return kw, 0


# ---------- H-E2 ----------
def fight_out(a):
    """방법 하나를 정해 끝까지 해 본다(가상 집 한 채). (방법, 사람이 안전한가, 불을 껐는가, 끝난 시각)"""
    k, way = a
    rng = np.random.default_rng(k)
    site, speed = list(fm.SITES)[k % 2], list(fm.ALPHA)[k // 2 % 3]
    alpha, spread = fm.ALPHA[speed] * math.exp(rng.normal(0, 0.25)), float(np.clip(rng.normal(fm.SPREAD, 50), 60, 400))
    legs = {"to_ext": rng.uniform(1, 9), "ext_fire": 8.5 if site == "stove" else 2.5, "to_person": rng.uniform(0, 7), "person_exit": rng.uniform(3, 13), "exit_ext": 4.5}
    same = bool(rng.random() < 0.3)
    v, vp, grab = rng.normal(rh.PACE, 0.03), rng.uniform(0.10, 0.25), rng.normal(16, 3)      # 사람의 걸음은 느릴 수 있다. 로봇은 미리 알지 못한다
    seen = {"slow": 89, "medium": 58, "fast": 39}[speed] + rng.normal(0, 3)
    q0 = alpha * seen ** 2

    def size(t):                                # 불이 난 뒤 t초의 세기
        q = min(alpha * t * t, fm.CAP)
        late = max(0.0, t - spread)
        return q + alpha * late ** 2 + 2 * alpha * late * math.sqrt(q / alpha)
    lead = legs["to_person"] / v + legs["person_exit"] / vp + 8
    danger = spread + 10 if same else spread + math.sqrt(300 / alpha)      # 사람이 견디기 어려워지는 시각: 번지기 시작 / 옆방까지 뜨거워짐

    def fight(t):
        power, q = rng.uniform(7.7, 12.1), size(t)
        need = q / max(1.0, power - 0.6 * math.sqrt(alpha * q)) + 3
        return need < 12 and q < 120, t + need
    smart = way == "rehearse"
    guess = alpha * math.exp(rng.normal(0, 0.3))
    if smart:
        way = rh.blaze(q0 * rng.normal(1, 0.12), guess, legs, True, True, same, seen, seed=k)["pick"]
    entered = way != "leave"
    if way == "fight":
        ok, end = fight(seen + legs["to_ext"] / v + grab + legs["ext_fire"] / v + 8)
        safe = end < danger if ok else end + lead < danger
    elif way == "evacuate":
        out = seen + lead
        safe = out < danger
        if smart:                                # 밖에 나온 뒤 다시 해 본다
            entered = rh.blaze(size(out) * rng.normal(1, 0.12), guess, {"to_ext": legs["exit_ext"], "ext_fire": legs["ext_fire"]}, False, age=out, seed=k)["pick"] == "fight"
        ok, end = fight(out + legs["exit_ext"] / v + grab + legs["ext_fire"] / v + 8) if entered else (False, out)
    else:
        out = seen + lead
        ok, end, safe = False, out, out < danger
    return a[1], safe, ok, end, speed, way, entered and not ok


# ---------- H-E3 ----------
FIELD, SPOT = None, [("living_room", "kitchen"), ("living_room", "bedroom"), ("kitchen", "living_room"), ("dock", "kitchen"), ("bedroom", "living_room")]


def hang(k):
    """머리 높이 물건 하나를 길 가까이에 매단 집에서, 알고 갈 때와 모르고 갈 때"""
    global FIELD
    import yaml
    conf = yaml.safe_load(open(paths.config_dir() / "house.yaml", encoding="utf-8"))
    places = yaml.safe_load(open(paths.config_dir() / "places.yaml", encoding="utf-8"))["places"]
    if FIELD is None:
        FIELD = rh.Field(map_check.MapCheck(paths.map_yaml("home")), conf["furniture"])
    rng = np.random.default_rng(k)
    a, b = ((places[n]["x"], places[n]["y"]) for n in SPOT[k % len(SPOT)])
    straight = rh.route(FIELD, a, b, *rh.WAYS["fast"][1:])
    for _ in range(60):                          # 방 안에서, 길에서 0.4 m 안에. 비켜 갈 틈이 없는 문과 복도에는 매달지 않는다
        x, y = straight[rng.integers(8, len(straight) - 8)] + rng.normal(0, 0.2, 2)
        h = {"x": float(x), "y": float(y), "r": float(rng.uniform(0.12, 0.3)), "low": float(rng.uniform(1.2, 1.65)), "high": 1.8}
        if FIELD.clear(x, y) > 0.6 and fm.room_of(x, y) not in (None, "entrance") and math.dist((x, y), a) > 1.0 and math.dist((x, y), b) > 1.0:
            break
    else:
        return None
    blind = rh.tries(FIELD, straight, [h], True, n=40, rng=rng)["rate"]                   # LiDAR만: 물건을 몰라 빠른 길로 간다
    t = rh.trip(FIELD, a, b, [h], True, seed=k)
    best = t["ways"][t["pick"]]["path"]
    wise = rh.tries(FIELD, best, [h], True, n=40, rng=rng)
    return blind, wise["rate"], t["ways"][t["pick"]]["length"] / rh.length(straight)


def rows_real():
    """보고한 무작위 평가(results/human_eval.json의 시드)에서 실제로 움직인 기록. 없으면 run_human.sh의 기록"""
    try:
        import human_eval
        seeds = json.loads((ROOT / "results/human_eval.json").read_text(encoding="utf-8"))["seeds"]
        files = [p for s in seeds for p in human_eval.folder_of(s, True).glob("rehearsal_s*.jsonl")]
    except (OSError, ValueError):
        files = []
    files = sorted(files) or sorted(glob.glob(str(ROOT / "logs/s4[1-9]/rehearsal.jsonl")))
    return [r for p in files for r in map(json.loads, open(p, encoding="utf-8")) if r["ok"]]


def measure(real):
    """예상한 시간이 얼마나 맞는가"""
    return {"n": len(real), "inside": round(float(np.mean([r["lo"] <= r["real"] <= r["hi"] for r in real])), 3), "late": sum(r["real"] > r["hi"] for r in real),
            "error": round(float(np.median([abs(r["real"] - r["sec"]) / r["sec"] for r in real])), 3)}


# ---------- 그림 ----------
def draw_real(plt, real, folder):
    fig, ax = plt.subplots(figsize=(6.2, 5.2))
    top = max(max(r["hi"], r["real"]) for r in real) * 1.08
    ax.plot([0, top], [0, top], color="#c2c2c2", lw=1.2)
    for who, c, t in ((False, BLUE, "로봇 혼자"), (True, GREEN, "사람과 함께")):
        d = [r for r in real if ("person" in r["kind"]) == who]
        if d:
            ax.errorbar([r["sec"] for r in d], [r["real"] for r in d], xerr=[[r["sec"] - r["lo"] for r in d], [r["hi"] - r["sec"] for r in d]], fmt="o", ms=7, color=c, elinewidth=1.4, alpha=0.75, label=t)
    ax.set(xlim=(0, top), ylim=(0, top), xlabel="예행연습이 예상한 시간 [초] (가로선: 90% 범위)", ylabel="Gazebo에서 실제로 걸린 시간 [초]",
           title=f"예상과 실제 ({len(real)}번 중 {sum(r['lo'] <= r['real'] <= r['hi'] for r in real)}번이 범위 안)")
    ax.legend(frameon=False, loc="upper left")
    fig.savefig(folder / "h4_rehearsal.png")


def style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "Malgun Gothic" if sys.platform == "win32" else "NanumGothic", "axes.unicode_minus": False, "font.size": 12, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#c2c2c2", "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.titlesize": 14, "axes.titleweight": "bold", "axes.titlelocation": "left",
                         "axes.grid": True, "grid.color": GRID, "axes.axisbelow": True, "figure.dpi": 150, "savefig.bbox": "tight"})
    return plt


def main():
    out, folder = {}, ROOT / "results"
    if sys.argv[1:] == ["real"]:                       # H-E4만 다시 (몇 초)
        out, real = json.loads((folder / "human.json").read_text(encoding="utf-8")), rows_real()
        out["rehearsal"] = measure(real)
        (folder / "human.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
        print(out["rehearsal"])
        return draw_real(style(), real, folder)
    with ProcessPoolExecutor(8) as ex:
        fires = list(ex.map(burn, [(s, v, k) for s in fm.SITES for v in fm.ALPHA for k in range(30)], chunksize=6))
        cooks = list(ex.map(cook, [(kw, k) for kw in (1.5, 3.0, 5.0) for k in range(20)], chunksize=4))
        ways = list(ex.map(fight_out, [(k, w) for k in range(300) for w in ("rehearse", "fight", "evacuate", "leave")], chunksize=40))
        heads = [h for h in ex.map(hang, range(200), chunksize=10) if h]
    out["detect"] = {v: {"n": len(d := [f[2] for f in fires if f[1] == v]), "median": float(np.median(d)), "min": min(d), "max": max(d)} for v in SPEEDS}
    out["cook"] = {str(kw): {"n": 20, "false_alarm": sum(c[1] for c in cooks if c[0] == kw)} for kw in (1.5, 3.0, 5.0)}
    pairs = np.array([(r[1], r[2]) for f in fires for r in f[3] if f[2] and r[0] >= f[2] and r[1] > 5])
    out["size_error"] = {"n": len(pairs), "median": round(float(np.median(np.abs(pairs[:, 1] / pairs[:, 0] - 1))), 3), "within_25": round(float((np.abs(pairs[:, 1] / pairs[:, 0] - 1) < 0.25).mean()), 3)}
    out["strategy"] = {w: {"n": len(d := [x for x in ways if x[0] == w]), "safe": round(float(np.mean([x[1] for x in d])), 3), "out": round(float(np.mean([x[2] for x in d])), 3),
                           "both": round(float(np.mean([x[1] and x[2] for x in d])), 3), "in_vain": round(float(np.mean([x[6] for x in d])), 3), "sec": round(float(np.median([x[3] for x in d])), 1)} for w in ("rehearse", "fight", "evacuate", "leave")}
    out["picks"] = {w: sum(x[5] == w for x in ways if x[0] == "rehearse") for w in ("fight", "evacuate", "leave")}
    h = np.array(heads)
    out["head"] = {"homes": len(h), "blind": round(float(h[:, 0].mean()), 3), "wise": round(float(h[:, 1].mean()), 3), "longer": round(float(np.median(h[:, 2])), 3)}
    real = rows_real()
    if real:
        out["rehearsal"] = measure(real)
    (folder / "human.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
    print(json.dumps(out, ensure_ascii=False, indent=1))

    plt = style()
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.3))
    f = next(f for f in fires if f[0] == "stove" and f[1] == "medium")
    r = np.array(f[3])
    ax[0].plot(r[:, 0], r[:, 1], color=ORANGE, lw=2.5, label="실제 불의 세기")
    ax[0].plot(r[f[2]:, 0], r[f[2]:, 2], color=BLUE, lw=2, label="로봇이 온도로 셈한 세기")
    ax[0].axvline(f[2], color=INK2, lw=1.2, ls="--")
    ax[0].text(f[2] + 3, 4, f"{f[2]}초: 경보", color=INK)
    ax[0].set(xlabel="불이 난 뒤 [초]", ylabel="세기 [kW]", title="방 온도만으로 불의 세기를 셈한다")
    ax[0].legend(frameon=False, loc="lower right")
    for i, v in enumerate(SPEEDS):
        d = [x[2] for x in fires if x[1] == v]
        ax[1].scatter(d, i + np.random.default_rng(0).uniform(-0.16, 0.16, len(d)), s=26, color=BLUE, alpha=0.45, lw=0)
        ax[1].text(max(d) + 3, i, f"보통 {np.median(d):g}초", va="center", color=INK)
    ax[1].set(yticks=range(3), yticklabels=[f"{t} 자라는 불" for t in SPEEDS.values()], xlim=(0, max(x[2] for x in fires) + 28), ylim=(-0.5, 2.5), xlabel="불이 난 뒤 경보까지 [초]",
              title=f"경보까지 걸린 시간 (불 {len(fires)}번, 요리 60번 중 헛경보 {sum(c[1] for c in cooks)}번)")
    ax[1].grid(axis="y", visible=False)
    fig.tight_layout()
    fig.savefig(folder / "h1_fire.png")

    names = {"leave": "늘 대피만", "fight": "늘 불 먼저", "evacuate": "늘 대피 먼저, 그다음 소화", "rehearse": "예행연습으로 고름"}
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.4), sharey=True)
    for a, k, t in ((ax[0], "safe", "사람이 안전하게 나온 비율"), (ax[1], "both", "사람도 안전하고 불도 끈 비율"), (ax[2], "in_vain", "불에 들어갔다가 끄지 못한 비율")):
        v = [out["strategy"][w][k] * 100 for w in names]
        a.barh(range(4), v, height=0.55, color=["#b9c2ca"] * 3 + [BLUE])
        for i, x in enumerate(v):
            a.text(x + 1.5, i, f"{x:.1f}%" if 99 < x < 100 else f"{x:.0f}%", va="center", color=INK, fontweight="bold" if i == 3 else "normal")
        a.set(yticks=range(4), yticklabels=names.values(), xlim=(0, 112), xticks=range(0, 101, 25), title=t)
        a.grid(axis="y", visible=False)
    fig.text(0.01, -0.03, "가상의 화재 300건(불의 빠르기 세 가지, 사람과 로봇의 자리를 바꿈). Gazebo가 아닌 fire_model의 계산이다.", color=INK2, fontsize=10)
    fig.tight_layout()
    fig.savefig(folder / "h2_strategy.png")

    fig, ax = plt.subplots(figsize=(7.4, 2.7))
    v = [out["head"]["blind"] * 100, out["head"]["wise"] * 100]
    ax.barh([0, 1], v, height=0.5, color=["#b9c2ca", BLUE])
    for i, x in enumerate(v):
        ax.text(x + 1.5, i, f"{x:.0f}%", va="center", color=INK, fontweight="bold" if i else "normal")
    ax.set(yticks=[0, 1], yticklabels=["바닥의 LiDAR만", "머리 센서도 씀"], xlim=(0, 112), xticks=range(0, 101, 25), title="사람이 부딪히지 않고 도착한 비율")
    ax.grid(axis="y", visible=False)
    fig.text(0.01, -0.09, f"머리 높이(1.2~1.65 m) 물건을 길 가까이에 둔 집 {len(h)}채 x 40번. rehearse의 계산이다.", color=INK2, fontsize=10)
    fig.savefig(folder / "h3_head.png")

    if real:
        draw_real(plt, real, folder)

if __name__ == "__main__":
    main()
