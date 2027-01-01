"""예행연습: 움직이기 전에 머릿속(지도 위의 간단한 계산)에서 여러 번 해 보고, 가장 잘되는 방법을 고른다.

Gazebo나 LLM을 쓰지 않는다. 집의 지도, 지금까지 보고 기억한 물건, 불의 세기 추정값에 흔들림을 섞어(도메인 랜덤화)
방법마다 N번씩 해 본다. 결과로 성공할 비율, 걸리는 시간의 범위, 가장 많이 부딪힌 곳이 나온다.
  trip()   이동과 안내: 빠른 길, 넉넉한 길 가운데 고른다(둘 다 자주 실패하면 가지 않는다). 사람을 데리고 가면 사람의 몸과 머리도 부딪히는지 본다
  blaze()  불: 사람 먼저 대피, 불 먼저 끄기, 대피만 가운데 고른다
한 뒤에는 실제 결과와 견주어 logs/rehearsal.jsonl 에 남긴다(예상이 얼마나 맞는지: tools/human_experiments.py).

흔들림의 크기는 아래 값이다. 빠르기와 멈칫하는 시간은 시뮬레이션에서 실제로 걸린 시간 24번으로 맞췄다(2026-12-31).
"""
import heapq
import json
import math
import time

import numpy as np

from . import fire_model as fm
from . import pace
from .paths import log_dir

N = 200
BODY, SHOULDER, HEAD_R = 0.22, 0.18, 0.12        # 부딪히는 반지름: 로봇, 사람 몸, 사람 머리 [m]
LAG = 0.8                                        # 뒤따르는 사람과의 거리 [m]
ROBOT_SD, PERSON_SD, SEEN_SD = 0.05, 0.08, 0.04  # 옆으로 벗어나는 정도(로봇, 사람), 물건 위치의 오차 [m]
REAL, REAL_SD = 0.95, 0.10                       # 혼자 갈 때 실제로 내는 빠르기 / 그 자리에서 낼 수 있는 빠르기(pace.py)
WALK, WALK_SD = 0.34, 0.04                       # 사람과 함께 갈 때
PACE, LEAD = 0.40, 0.28                          # 도는 시간까지 섞은 평균 빠르기 [m/s] (불의 순서를 정할 때): 급히 혼자 갈 때, 사람을 데리고 나갈 때
SETTLE = 2.5                                     # 출발하고 멈추는 데 더 드는 시간 [s]
TURN = 1.2                                       # 제자리에서 1 rad 도는 시간 [s]
PAUSE, PAUSE_S = 0.20, 8.0                       # 도중에 무엇 때문에 멈칫하는 비율과 그 시간 [s]
GOOD = 0.03                                      # 성공률 차이가 이보다 작으면 빠른 쪽
LOG = log_dir() / "rehearsal.jsonl"


class Field:
    """지도에서 가장 가까운 막힌 곳까지의 거리 (0.1 m 격자)"""

    def __init__(self, m, furniture=()):
        k = 2
        h, w = (s // k * k for s in m.occ.shape)
        full = m.occ.copy()
        for x0, x1, y0, y1 in furniture:
            full[m.occ.shape[0] - int((y1 - m.oy) / m.res):m.occ.shape[0] - int((y0 - m.oy) / m.res), int((x0 - m.ox) / m.res):int((x1 - m.ox) / m.res)] = True
        occ = full[m.occ.shape[0] - h:, :w].reshape(h // k, k, w // k, k).any((1, 3))[::-1]        # 줄 0이 아래(y가 작은 쪽)
        self.res, self.ox, self.oy, self.shape = m.res * k, m.ox, m.oy, occ.shape
        yy, xx = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]
        edge = occ & ~(np.roll(occ, 1, 0) & np.roll(occ, -1, 0) & np.roll(occ, 1, 1) & np.roll(occ, -1, 1))
        ey, ex = (v.astype(np.float32) for v in np.nonzero(edge))
        d = np.empty(occ.shape, np.float32)
        for j in range(occ.shape[0]):                       # 한 줄씩: 메모리를 적게 쓴다
            d[j] = np.sqrt(((np.arange(occ.shape[1], dtype=np.float32)[:, None] - ex) ** 2 + (j - ey) ** 2).min(1))
        self.d = np.where(occ, 0.0, d * self.res - self.res * 0.35)
        self.x, self.y = self.ox + (xx + 0.5) * self.res, self.oy + (yy + 0.5) * self.res

    def cell(self, x, y):
        i = np.clip(((np.asarray(x) - self.ox) / self.res).astype(int), 0, self.shape[1] - 1)
        j = np.clip(((np.asarray(y) - self.oy) / self.res).astype(int), 0, self.shape[0] - 1)
        return j, i

    def clear(self, x, y):
        return self.d[self.cell(x, y)]


def route(f, a, b, margin, weight, hazards=(), least=0.30):
    """a에서 b까지의 길 [(x, y), ...]. 막힌 곳에서 margin 안쪽일수록 weight만큼 꺼린다. 길이 없으면 None"""
    d = f.d.copy()
    for z in hazards:
        d = np.minimum(d, np.hypot(f.x - z["x"], f.y - z["y"]) - z["r"])
    cost = 1 + weight * np.clip((margin - d) / margin, 0, 1) ** 2
    s, g = tuple(int(v) for v in f.cell(*a)), tuple(int(v) for v in f.cell(*b))
    ok = d >= least
    for c in (s, g):                                        # 출발점과 도착점 둘레는 좁아도 허락한다
        ok[max(0, c[0] - 2):c[0] + 3, max(0, c[1] - 2):c[1] + 3] |= d[max(0, c[0] - 2):c[0] + 3, max(0, c[1] - 2):c[1] + 3] > 0
    best, prev, todo = {s: 0.0}, {}, [(0.0, s)]
    moves = [(j, i, math.hypot(i, j)) for j in (-1, 0, 1) for i in (-1, 0, 1) if i or j]
    done = set()
    while todo:
        _, c = heapq.heappop(todo)
        if c == g:
            break
        if c in done:
            continue
        done.add(c)
        for dj, di, ln in moves:
            n = (c[0] + dj, c[1] + di)
            if not (0 <= n[0] < f.shape[0] and 0 <= n[1] < f.shape[1]) or not ok[n]:
                continue
            v = best[c] + ln * float(cost[n])
            if v < best.get(n, 1e9):
                best[n], prev[n] = v, c
                heapq.heappush(todo, (v + math.hypot(n[0] - g[0], n[1] - g[1]), n))
    if g not in prev and g != s:
        return None
    path = [g]
    while path[-1] != s:
        path.append(prev[path[-1]])
    p = np.array([(f.x[c], f.y[c]) for c in path[::-1]], float)
    p[0], p[-1] = a, b
    if len(p) > 6:                                          # 격자의 계단을 다듬는다
        k = np.ones(5) / 5
        q = np.stack([np.convolve(np.pad(p[:, i], 2, mode="edge"), k, "valid") for i in (0, 1)], 1)
        q[0], q[-1] = a, b
        p = q
    return resample(p)


def resample(p, ds=0.1):
    p = np.asarray(p, float)
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    if s[-1] < ds:
        return p[[0, -1]]
    t = np.linspace(0, s[-1], max(2, int(s[-1] / ds) + 1))
    return np.stack([np.interp(t, s, p[:, i]) for i in (0, 1)], 1)


def length(p):
    return float(np.hypot(*np.diff(np.asarray(p), axis=0).T).sum())


def wander(rng, n, k, sd):
    """한쪽으로 치우침 + 천천히 흔들리는 옆 벗어남 (n, k)"""
    e = np.zeros((n, k))
    w = rng.normal(0, sd * 0.35, (n, k))
    for i in range(1, k):
        e[:, i] = 0.93 * e[:, i - 1] + w[:, i]
    return rng.normal(0, sd * 0.7, (n, 1)) + e


def turning(path, yaw=None, end=None):
    """제자리에서 도는 각도의 합: 출발할 때와 도착해서 [rad]"""
    a = [math.atan2(q[1] - p[1], q[0] - p[0]) for p, q in ((path[0], path[min(5, len(path) - 1)]), (path[max(0, len(path) - 6)], path[-1]))]
    return sum(abs(math.remainder(u - v, 2 * math.pi)) for u, v in zip(a, (yaw, end)) if v is not None)


def tries(f, path, hazards=(), person=False, height=1.7, n=N, rng=None, turn=0.0, top=pace.USUAL):
    """길 하나를 n번 가 본다. hazards: [{"x", "y", "r", "low", "high"}] 지도에 없지만 봐서 아는 물건"""
    rng = rng or np.random.default_rng(0)
    k = len(path)
    t = np.gradient(path, axis=0)
    t /= np.maximum(np.hypot(*t.T), 1e-6)[:, None]
    side = np.stack([-t[:, 1], t[:, 0]], 1)
    ends = np.clip(np.minimum(np.arange(k), np.arange(k)[::-1]) / 5, 0, 1)      # 끝점에서는 벗어나지 않는다
    robot = path[None] + (wander(rng, n, k, ROBOT_SD) * ends)[..., None] * side[None]
    bump = f.clear(robot[..., 0], robot[..., 1]) < BODY - 0.05
    head = np.zeros((n, k), bool)
    body = np.zeros((n, k), bool)
    lag = int(LAG / 0.1)
    behind = path[np.maximum(np.arange(k) - lag, 0)]
    if k > 8:                                               # 뒤따르는 사람은 모퉁이를 조금 안쪽으로 돈다
        q = np.ones(7) / 7
        behind = np.stack([np.convolve(np.pad(behind[:, i], 3, mode="edge"), q, "valid") for i in (0, 1)], 1)
    human = behind[None] + wander(rng, n, k, PERSON_SD)[..., None] * side[None]
    if person:
        body = f.clear(human[..., 0], human[..., 1]) < SHOULDER - 0.06
        body[:, :lag] = False
    for z in hazards:
        c = np.array([z["x"], z["y"]]) + rng.normal(0, SEEN_SD, (n, 1, 2))
        bump |= (z["low"] < 1.5) & (np.hypot(*np.moveaxis(robot - c, -1, 0)) < z["r"] + BODY)
        if person and not z.get("self"):                    # self: 떠날 때 따라올 사람이 서 있는 자리. 로봇만 비켜 간다
            head |= (z["low"] < height) & (np.hypot(*np.moveaxis(human - c, -1, 0)) < z["r"] + HEAD_R)
    bump[:, -3:] = False                                    # 목적지가 받침 바로 앞일 때가 있다
    hit = bump | body | head
    first = np.where(hit.any(1), hit.argmax(1), k)
    ln = length(path)
    mid = f.clear(path[:, 0], path[:, 1])
    usual = k / sum(1 / pace.narrow(float(c), top) for c in mid)      # 좁은 곳에서 늦추는 것까지 친 평균
    v = np.clip(rng.normal(WALK, WALK_SD, n), 0.1, pace.GUIDE[1]) if person else usual * np.clip(rng.normal(REAL, REAL_SD, n), 0.4, 1.15)
    sec = SETTLE + TURN * turn + ln / v + rng.exponential(6.0 if person else PAUSE_S, n) * (rng.random(n) < (0.35 if person else PAUSE))
    ok = first == k
    worst, why = None, ""
    if not ok.all():
        i = np.nonzero(~ok)[0]
        who = np.where(head[i, first[i]], 2, np.where(body[i, first[i]], 1, 0))
        why = ["로봇이 부딪힘", "사람이 부딪힘", "사람이 머리를 부딪힘"][int(np.bincount(who, minlength=3).argmax())]
        spots = np.where((who > 0)[:, None], human[i, first[i]], robot[i, first[i]])
        worst = [round(float(v), 2) for v in np.median(spots, 0)]
    show = np.linspace(0, n - 1, 14).astype(int)
    step = max(1, k // 40)
    return {"n": n, "ok": int(ok.sum()), "rate": float(ok.mean()), "length": round(ln, 1), "turn": round(turn, 2), "sec": round(float(np.median(sec)), 1),
            "lo": round(float(np.percentile(sec, 5)), 1), "hi": round(float(np.percentile(sec, 95)), 1), "worst": worst, "why": why,
            "ghosts": [{"ok": bool(ok[i]), "path": np.round((human if person else robot)[i, :first[i] + 1:step], 2).tolist()} for i in show],
            "path": np.round(path, 2)}


#           이름, 막힌 곳에서 이만큼 안쪽이면 꺼린다 [m], 꺼리는 정도. 빠른 길은 지도만 보고, 나머지는 보고 기억한 물건도 피한다
WAYS = {"fast": ("빠른 길", 0.65, 12.0), "around": ("비켜 가는 길", 0.65, 12.0), "wide": ("넉넉한 길", 0.90, 30.0)}


def trip(f, a, b, hazards=(), person=False, height=1.7, seed=None, yaw=None, end=None, top=pace.USUAL):
    """길마다 N번씩 가 보고 고른다. {"pick", "ways": {이름: 결과}, "why"}. 길이 없으면 None"""
    rng, ways = np.random.default_rng(seed), {}
    for key, (name, margin, weight) in WAYS.items():
        p = route(f, a, b, margin, weight, () if key == "fast" else hazards)
        if key == "around" and p is not None and "fast" in ways and abs(length(p) - ways["fast"]["length"]) < 0.06 and len(p) == len(ways["fast"]["path"]) and np.abs(p - ways["fast"]["path"]).max() < 0.15:
            continue                                        # 비켜 갈 것이 없으면 빠른 길과 같다
        if p is not None and len(p) > 1:
            ways[key] = {"name": name, **tries(f, p, hazards, person, height, rng=rng, turn=turning(p, yaw, end), top=top)}
    if not ways:
        return None
    top = max(w["rate"] for w in ways.values())
    pick = min((k for k in ways if ways[k]["rate"] >= top - GOOD), key=lambda k: ways[k]["sec"])
    pick = next(k for k in ways if ways[k]["rate"] >= ways[pick]["rate"] - GOOD and ways[k]["sec"] <= ways[pick]["sec"] + 0.5)      # 비슷하면 앞의 것
    return {"kind": "trip", "pick": pick, "ways": ways, "why": reason(ways, pick)}


def lure(f, me, who, to, gap=0.8):
    """데려갈 사람 who가 하나뿐인 길목에 서 있다: 그 사람을 불러낼 넓은 자리. 사람은 로봇이 지난 길을 gap만큼 떨어져 따라온다고 본다.
    거기까지 따라온 사람을 돌아서 to로 갈 수 있는 가장 가까운 자리를 고른다. 없으면 None"""
    back = math.atan2(me[1] - who[1], me[0] - who[0])
    for d in (0.6, 0.9, 1.2, 1.6, 2.0):
        for k in (0, 1, -1, 2, -2, 3, -3, 4, -4):              # 사람의 반대쪽부터
            c, s = math.cos(back + k * math.pi / 8), math.sin(back + k * math.pi / 8)
            if any(f.clear(me[0] + v * c, me[1] + v * s) < BODY + 0.08 for v in np.arange(0.1, d + 0.01, 0.1)):
                continue
            p = me[0] + d * c, me[1] + d * s
            line = resample([p, me, who])
            q = line[min(int(gap / 0.1), len(line) - 1)]
            if route(f, p, to, 0.65, 12.0, [{"x": q[0], "y": q[1], "r": 0.25}]) is not None:
                return p
    return None


def reason(ways, pick):
    """왜 골랐는지 말로"""
    w = ways[pick]
    text = f"{w['name']}을 골랐어요. 머릿속으로 {w['n']}번 가 보니 {w['ok']}번 잘 갔어요."
    for k, o in ways.items():
        if k != pick and o["rate"] < w["rate"] - GOOD:
            text += f" {o['name']}은 {o['n'] - o['ok']}번 실패했는데, 주로 {o['why']}이었어요."
        elif k != pick and o["sec"] > w["sec"] + 1:
            text += f" {o['name']}은 {o['sec'] - w['sec']:.0f}초 더 걸려요."
    return text


# ---------------------------------------------------------------- 불
def blaze(q0, alpha, legs, person, guide=True, same_room=False, age=None, n=300, seed=None):
    """불이 났을 때의 세 방법. legs: 길이 [m] {"to_ext", "ext_fire", "to_person", "person_exit", "exit_ext"} (사람을 모르면 to_person 없음)
    person: 사람이 있는 곳을 아는가. guide: 혼자 대피하기 어려운 사람인가. age: 불이 난 뒤 지난 시간(모르면 세기에서 셈한다). same_room: 불과 같은 방에 있는가"""
    rng = np.random.default_rng(seed)
    v, vp = np.clip(rng.normal(PACE, 0.04, n), 0.12, pace.FAST), np.clip(rng.normal(LEAD, 0.04, n), 0.1, pace.GUIDE[1])
    grab, a = np.clip(rng.normal(16, 3, n), 8, 30), alpha * np.exp(rng.normal(0, 0.35, n))
    spread, power = np.clip(rng.normal(fm.SPREAD, 50, n), 60, 400), rng.uniform(7.7, 12.1, n)
    age0 = np.sqrt(max(q0, 1.0) / a) if age is None else np.clip(rng.normal(age, 0.12 * age + 5, n), 5, None)      # 불이 난 뒤 지난 시간

    def size(t):
        """t초 뒤의 세기. 한곳에서 타는 동안은 CAP에 머물다 번진다"""
        early = np.minimum(np.maximum(a * (age0 + t) ** 2, q0), max(fm.CAP, q0))      # 한곳에 머무는 동안
        late = np.maximum(t - spread + age0, 0)
        return early + a * late ** 2 + 2 * a * late * np.sqrt(early / a)

    def fight(t):
        """t초 뒤에 도착해 끈다: 껐는가, 끝나는 시각"""
        q = size(t)
        need = q / np.maximum(power - 2 * np.sqrt(a * np.maximum(q, 1)) * 0.3, 1.0) + 3
        return (need < 12) & (q < 120), t + need

    danger = np.where(same_room, np.maximum(0, np.minimum(spread - age0 + 10, np.sqrt(150 / a) - age0 + 40)), spread - age0 + np.sqrt(300 / a))
    out = {}
    walk = legs.get("to_person", 0) / v + legs.get("person_exit", 0) / vp + 8
    # 1) 불 먼저. 그동안 사람은 말로 안내한다. 혼자 대피하기 어려우면 끝날 때까지 그 자리에 있다고 본다
    ok, end = fight(legs["to_ext"] / v + grab + legs["ext_fire"] / v + 8)
    late = end + legs["ext_fire"] / v + legs.get("person_exit", 0) / vp
    safe = np.where(ok, end < danger, late < danger) if guide else rng.random(n) < 0.97
    out["fight"] = ("불 먼저 끄기", ok & safe, safe, end, size(np.minimum(end, 400)))
    if person:
        # 2) 사람을 먼저 데리고 나간 뒤 돌아와 끈다
        ok, end = fight(walk + legs["exit_ext"] / v + grab + legs["ext_fire"] / v + 8)
        out["evacuate"] = ("사람 먼저 대피", ok & (walk < danger), walk < danger, end, size(np.minimum(end, 400)))
        # 3) 대피만 하고 끄지 않는다
        out["leave"] = ("대피만 하기", walk < danger, walk < danger, walk, size(np.full(n, 300.0)))
    ways = {k: {"name": nm, "n": n, "ok": int(good.sum()), "rate": float(good.mean()), "safe": float(sf.mean()), "sec": round(float(np.median(t)), 1),
                "lo": round(float(np.percentile(t, 5)), 1), "hi": round(float(np.percentile(t, 95)), 1), "q": round(float(np.median(q)), 0)}
            for k, (nm, good, sf, t, q) in out.items()}
    top = max(w["safe"] for w in ways.values())
    able = [k for k in ways if ways[k]["safe"] >= top - 0.005 and (k == "leave" or ways[k]["rate"] >= 0.3)]      # 사람이 먼저, 그다음이 불
    if "evacuate" in ways and ways["evacuate"]["safe"] >= top - 0.05:      # 300번 계산의 오차는 5%p 안팎이다. 그 안의 차이로 사람을 남겨 두지 않는다
        able = [k for k in able if k != "leave"] + ["evacuate"]              # 데리고 나간 뒤 불을 끄러 갈지는 그때 다시 정한다. 대피만 하기로 미리 못박지 않는다
    able = [k for k in able if k != "leave"] or able or [max(ways, key=lambda k: ways[k]["safe"])]
    pick = "evacuate" if "evacuate" in able and guide else max(able, key=lambda k: (round(ways[k]["rate"], 1), -ways[k]["sec"]))      # 비슷하게 안전하면 대피가 먼저다
    if ways[pick]["rate"] < 0.6 and pick == "fight" and not person:
        pick = "alert"
        ways["alert"] = {**ways["fight"], "name": "알리고 물러나기"}
    w = ways[pick]
    text = f"{w['name']}로 정했어요. " + " ".join(f"{o['name']}는 {o['n']}번 중 사람이 안전한 것이 {round(o['safe'] * o['n'])}번, 끝까지 잘된 것이 {o['ok']}번이에요." for k, o in ways.items() if k != "alert")
    return {"kind": "blaze", "pick": pick, "ways": ways, "why": text, "q0": round(q0, 1), "alpha": round(alpha, 4)}


def remember(kind, what, plan, ok, sec):
    """예상과 실제를 한 줄로 남긴다"""
    w = plan["ways"][plan["pick"]]
    row = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "kind": kind, "what": what, "pick": plan["pick"], "rate": round(w["rate"], 3), "sec": w["sec"], "lo": w["lo"], "hi": w["hi"],
           "length": w.get("length"), "turn": w.get("turn"), "worst": w.get("worst"), "why": w.get("why"), "ok": bool(ok), "real": round(sec, 1)}
    with open(LOG, "a", encoding="utf-8") as o:
        o.write(json.dumps(row, ensure_ascii=False) + "\n")
    return row
