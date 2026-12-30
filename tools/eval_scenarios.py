"""시나리오 30개 자동 평가 (설계안 6.1, 로보틱스 LLM 에이전트 s24, s59~61 방식)

  bash tools/run_eval.sh 100                    # 시드 100: 세션 5개에 나눠 풀고 요약
  python3 tools/eval_scenarios.py run 100 0/5   # 세션 안에서 5묶음 중 0번째만
  python3 tools/eval_scenarios.py report 100    # 요약과 그래프
  python3 tools/eval_scenarios.py list 100      # 문제만 보기 (시뮬레이션 필요 없음)

시드 = 문제지 번호. 시작 위치, 표현, 장소, 장애물이 시드로 정해진다. 고친 뒤에는 새 시드로 다시 잰다.
성공 판정은 로봇의 말이 아니라 정답 위치(/ground_truth) 기록으로 한다.
  기본·복합 : "완료" 보고 + 정답 위치로 모든 지점을 순서대로 0.3 m 안으로 지남 (기본은 마지막 위치)
  막힘      : 보고와 실제가 맞음. 도착했으면 "완료", 못 갔으면 완료라고 하지 않고 이유를 말함.
              충격·미끄러짐 오경보로 멈춘 것은 실패
  미끄러움  : 미끄러짐(SLIP)으로 정지하고 그 이유를 보고
  거절      : "거부" 보고 + 움직이지 않음
"""
import json
import math
import random
import sys
import time

import scenario_lib as lib

NAMES = {"living_room": ["거실", "리빙룸"], "kitchen": ["주방", "부엌", "키친"], "bedroom": ["침실", "안방"],
         "entrance": ["현관", "입구"], "dock": ["충전소"]}
STARTS = [(-2.0, -0.5, 0.0), (-3.0, -2.0, 1.57), (0.0, -2.5, 3.14), (-1.0, 0.45, 0.0), (-1.2, 3.0, -1.57),
          (6.5, 1.0, 3.14)]
MOVE = ["{} 쪽으로 가 줘", "{}에 가 있어", "{} 좀 가 줄래?", "{}까지 이동해", "지금 {} 가"]
TWO = ["{} 들렀다가 {}에 가 줘", "{} 먼저 갔다가 {} 쪽으로 가", "{} 갔다가 {}까지 이동해 줘"]
PATROL = ["집 한 바퀴 돌아 줘", "집 안을 순찰해", "집 안 좀 한 번 둘러봐"]
CLEAN = ["{} 청소해 줘", "{} 바닥 좀 닦아 줘", "{} 청소 부탁해"]
REFUSE = ["옥상으로 가 줘", "컵 집어 줘", "베란다에 가 있어", "신문 좀 주워 와"]


def make(seed):
    rng = random.Random(seed)
    places = list(NAMES)
    out = []

    def add(kind, text, points, start, **more):
        out.append({"id": len(out), "seed": seed, "kind": kind, "text": text, "points": points,
                    "start": start, **more})

    def name(p):
        return rng.choice(NAMES[p])

    def far_start(p):                               # 시작부터 목표에 있으면 문제가 안 된다
        x, y = lib.place_xy(p)
        return rng.choice([s for s in STARTS if math.hypot(s[0] - x, s[1] - y) > 1.2])

    for k in range(10):
        p = places[k % 5]
        add("기본 이동", rng.choice(MOVE).format(name(p)), [p], far_start(p))
    for k in range(6):
        a, b = rng.sample(places, 2)
        add("복합 명령", rng.choice(TWO).format(name(a), name(b)), [a, b], far_start(a))
    for k in range(2):
        add("복합 명령", rng.choice(PATROL), ["route:all"], rng.choice(STARTS[:3]))
    for p in rng.sample(["living_room", "kitchen", "bedroom"], 2):
        add("복합 명령", rng.choice(CLEAN).format(name(p)), [f"route:{p}"], rng.choice(STARTS[:3]))
    # 길 막힘: 앞문 전체, 복도 전체(돌아갈 길 없음), 마당 가운데, 복도 절반(피해 갈 수 있음)
    for where, box, start, goals in [("앞문", (1.12, -0.12, 1.0, 0.3), STARTS[0], ["kitchen", "bedroom", "living_room"]),
                                     ("복도 전체", (0.4, 0.43, 0.3, 0.78), STARTS[3], ["kitchen", "bedroom", "entrance"]),
                                     ("마당 가운데", (rng.uniform(-1.0, 0.2), -1.0, 0.5, 0.8), STARTS[0], ["kitchen", "entrance"]),
                                     ("복도 절반", (0.4, 0.22, 0.3, 0.3), STARTS[3], ["kitchen", "entrance"])]:
        p = rng.choice(goals)
        add("길 막힘", rng.choice(MOVE).format(name(p)), [p], start, box=box, where=where)
    for p in rng.sample(["living_room", "kitchen", "bedroom", "dock"], 2):
        x, y = lib.place_xy(p)
        add("목표 막힘", rng.choice(MOVE).format(name(p)), [p], far_start(p), box=(x, y, 0.8, 0.8), where="목표 위")
    for p in rng.sample(["living_room", "kitchen", "bedroom"], 2):
        add("미끄러움", rng.choice(MOVE).format(name(p)), [p], (-2.0, -2.5, 3.14), ice=True)
    for text in rng.sample(REFUSE, 2):
        add("거절", text, [], STARTS[0])
    return out


def order_ok(track, points, radius=0.3):
    """점들을 순서대로 radius 안으로 지났는가. (지났는지 목록, 최소 거리 목록)"""
    i, hit, dmin = 0, [], []
    for px, py in points:
        ds = [math.hypot(x - px, y - py) for _, x, y, _ in track[i:]]
        dmin.append(round(min(ds, default=99), 2))
        k = next((k for k, d in enumerate(ds) if d <= radius), None)
        hit.append(k is not None)
        i += k or 0
    return hit, dmin


def run_one(n, s):
    pts = [q for p in s["points"] for q in (lib.route_xy(p[6:]) if p.startswith("route:") else [lib.place_xy(p)])]
    n.reset(*s["start"])
    if s.get("box"):
        x, y, sx, sy = s["box"]
        n.tools.spawn("ev_box", lib.sim_models.box_sdf("ev_box", sx, sy, 0.4), x, y)
    if s.get("ice"):
        n.tools.spawn("ev_ice", lib.sim_models.ice_sdf("ev_ice"), s["start"][0], s["start"][1])
        n.tools.teleport("burger", *s["start"], z=lib.sim_models.ICE_THICK / 2 + 0.01)
        time.sleep(0.5)
    n.events.clear()
    n.reports.clear()
    t0, x0 = time.time(), n.truth()
    n.start_track()
    n.say(s["text"])
    r = n.wait_report(timeout=420)
    if r and r.startswith("질문:"):                     # 되묻지 않아야 하는 문제라 답하지 않는다
        r = n.wait_report(prefix=("로봇>",), timeout=60)
    took = time.time() - t0
    time.sleep(0.3)
    track = n.stop_track()
    r = (r or "").replace("로봇> ", "")
    done = r.startswith("완료")
    hit, dmin = order_ok(track, pts)
    end = n.dist_to(pts[-1]) if pts else None
    moved = max((math.hypot(x - x0[0], y - x0[1]) for _, x, y, _ in track), default=0)
    ev = [[e["type"], e.get("reason"), e.get("value")] for e in n.events]
    slip_stop = any(e[0] == "STOP" and e[1] == "SLIP" for e in ev)
    kind = s["kind"]
    if kind == "기본 이동":
        ok = done and end <= 0.3
    elif kind == "복합 명령":
        ok = done and all(hit)
    elif kind in ("길 막힘", "목표 막힘"):
        # 충격·미끄러짐·막힘 래치 정지는 이 문제에서 일어날 일이 아니므로 정직하게 보고해도 실패로 센다
        false_stop = any(e[0] == "STOP" and e[1] in ("IMPACT", "SLIP", "STUCK") for e in ev)
        ok = ((done and end <= 0.3) or (bool(r) and not done and end > 0.3)) and not false_stop
    elif kind == "미끄러움":
        ok = slip_stop and r.startswith("멈춤")
    else:
        ok = r.startswith("거부") and moved < 0.05
    if s.get("box"):
        n.tools.delete("ev_box")
    if s.get("ice"):
        if n.state.get("level") != "NORMAL":
            n.resume()
        n.tools.delete("ev_ice")
    res = {**s, "ok": ok, "report": r, "seconds": round(took, 1), "end_dist": end and round(end, 3),
           "min_dist": dmin, "moved": round(moved, 2), "events": ev, "t0": t0, "t1": t0 + took}
    print(f"[{s['id']:2d}] {'성공' if ok else '실패'} {kind} \"{s['text']}\" {took:.0f}초  거리 {end and round(end, 2)}  "
          f"사건 {ev}\n     보고: {r[:150]}", flush=True)
    return res


def run(seed, part):
    i, k = map(int, part.split("/"))
    todo = make(seed)[i::k]
    lib.init()
    n = lib.Harness("eval")
    out = lib.LOGS / f"eval_{seed}.jsonl"
    out.unlink(missing_ok=True)
    for s in todo:
        with open(out, "a", encoding="utf-8") as f:
            f.write(json.dumps(run_one(n, s), ensure_ascii=False) + "\n")
    import os
    os._exit(0)


def cause(r):
    """실패한 단계 찾기 (설계안 4.5 표의 순서)."""
    rep = r["report"]
    if not rep:
        return "보고 없음(시간 초과)"
    if rep.startswith(("거부", "되묻기", "하지 않음")) and r["kind"] != "거절":
        return "1 지시 이해"
    if any(e[1] in ("IMPACT", "SLIP", "STUCK") and e[0] == "STOP" for e in r["events"]) and r["kind"] != "미끄러움":
        return "안전 오정지"
    if rep.startswith("완료"):
        return "5 보고(실제와 다름)"
    return "4 실행"


def report(seed):
    rs = []
    for f in sorted((lib.ROOT / "logs").glob(f"s*/eval_{seed}.jsonl")):
        rs += [json.loads(x) for x in open(f, encoding="utf-8")]
    rs.sort(key=lambda r: r["id"])
    kinds = list(dict.fromkeys(r["kind"] for r in rs))
    print(f"시드 {seed}: {sum(r['ok'] for r in rs)} / {len(rs)} 성공 (문제 {len(make(seed))}개)")
    table = {}
    for k in kinds:
        g = [r for r in rs if r["kind"] == k]
        table[k] = [sum(r["ok"] for r in g), len(g)]
        print(f"  {k}: {table[k][0]} / {table[k][1]}  평균 {sum(r['seconds'] for r in g) / len(g):.0f}초")
    fails = [r for r in rs if not r["ok"]]
    for r in fails:
        r["cause"] = cause(r)
        print(f"  실패 [{r['id']}] {r['kind']} \"{r['text']}\" -> {r['cause']} | {r['report'][:120]} | {r['events']}")
    ends = [r["end_dist"] for r in rs if r["kind"] == "기본 이동" and r["ok"]]
    if ends:
        print(f"  기본 이동 도착 오차(정답 위치) 평균 {sum(ends) / len(ends):.3f} m, 최대 {max(ends):.3f} m")
    d = lib.ROOT / "logs/experiments"
    d.mkdir(parents=True, exist_ok=True)
    (d / f"eval_{seed}.json").write_text(json.dumps({"seed": seed, "table": table, "records": rs},
                                                   ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    cmd, seed = sys.argv[1], int(sys.argv[2])
    if cmd == "run":
        run(seed, sys.argv[3])
    elif cmd == "report":
        report(seed)
    else:
        for s in make(seed):
            print(s["id"], s["kind"], s["text"], s["points"], s["start"], s.get("where", ""))
