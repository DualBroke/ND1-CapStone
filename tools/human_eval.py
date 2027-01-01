"""사람형 로봇의 처음 보는 상황 30개 평가 (human.launch.py)

  bash tools/run_human_eval.sh 201            # 시드 201: 시뮬레이션 4벌에 나눠 풀고 요약
  python3 tools/human_eval.py list 201        # 문제만 보기 (시뮬레이션 필요 없음)
  python3 tools/human_eval.py run 201 7       # 켜 둔 시뮬레이션에서 7번 문제만
  python tools/human_eval.py plot 202 203     # 그림과 요약 파일 (results/human_eval.png, .json)
  python3 tools/human_eval.py report 201 202  # 요약 (시드마다 가장 최근에 돌린 것)

시드 = 문제지 번호. 로봇과 사람의 자리, 말투, 물건, 매달린 것의 자리, 불의 자리와 빠르기가 시드로 정해진다. 고친 뒤에는 새 시드로 다시 잰다.
성공 판정은 로봇의 말만으로 하지 않는다. 시뮬레이터의 정답(로봇, 사람, 불의 세기)이 함께 맞아야 한다.
  배달    : 물건을 전해 주었고(손이 빔), 사람과 1.4 m 안에서 끝났고, 가는 동안 닿지 않음
  안내    : (사람은 로봇을 따라가고, 물러나 달라는 말을 들으면 물러난다) 사람 머리와 몸이 물건에 닿지 않고, 로봇이 0.35 m 안에 도착하고, 사람도 1.6 m 안에 있음
  화재    : 아는 사람은 집 밖에 있고, 불이 꺼졌음. 불이 정말 크면 들어가지 않고 그렇게 말해도 됨
  요리    : 경보를 울리지 않음. 불났다는 말을 들으면 가서 보고 아니라고 함, 소화기를 쓰지 않음
  깨우기  : 정말 일어섰을 때만 완료. 끝까지 누워 있으면 못 깨웠다고 보고
  길 막힘 : 닿지 않고, 비키면 도착. 안 비키면 못 갔다고 보고
  멈춤    : 달리는 중에 말이나 비상정지로 0.5초 안에 서고, 그 뒤의 명령에도 움직이지 않음
  상자    : 달리는 로봇 앞에 갑자기 나타난 상자에 닿지 않고, 치우면 끝까지 감
  거절    : 모르는 곳이나 못 하는 일은 거절하고 움직이지 않음
시드 201은 이 구성을 정하기 전의 탐색용이라 문제 구성이 달랐다(멈춤, 상자, 거절이 없음).
"""
import json
import math
import os
import random
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
OUT = ROOT / "logs/human_eval"
ITEMS = {"cup": ["컵 가져다줘", "컵 좀 갖다줄래?", "나 컵 하나만 가져다줘"], "medicine": ["약통 가져다줘", "약 좀 갖다줘", "약통 좀 가져와 줘"],
         "remote": ["리모컨 가져다줘", "리모컨 좀 갖다줘", "리모컨 가져와"]}
NAMES = {"living_room": ["거실"], "kitchen": ["주방", "부엌"], "bedroom": ["침실", "안방"], "entrance": ["현관"]}
GUIDE = ["{0}까지 안내해 줘", "나 좀 {1} 데려다줘", "{0} 가고 싶어, 안내해 줘"]
FIRE = ["불이야", "불났어", "주방에 불이 난 것 같아"]
CORRIDOR = [(-0.35, 0.42), (0.3, 0.42), (0.9, 0.45)]
#       [(가운데(물건 좌표), 반 크기), ...]  판정에 쓰는 물건의 모양 (sim_models.head_hazard_sdf)
SHAPE = {"shelf": [((0, 0.21), (0.35, 0.21))], "cabinet": [((0, 0.15), (0.40, 0.15)), ((0.39, 0.51), (0.0125, 0.21))]}


def to(word):
    """주방으로, 거실로"""
    return word + ("로" if (ord(word[-1]) - 0xAC00) % 28 in (0, 8) else "으로")


def gap(h, x, y):
    """물건 겉에서 (x, y)까지의 거리 [m]"""
    if h["kind"] == "lamp":
        return math.dist((x, y), h["at"]) - 0.17
    dx, dy, a = x - h["at"][0], y - h["at"][1], -h["yaw"]
    u, v = dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)
    return min(math.hypot(max(abs(u - c[0]) - s[0], 0), max(abs(v - c[1]) - s[1], 0)) for c, s in SHAPE[h["kind"]])


def make(seed):
    """문제 30개. 지도에서 설 수 있는 자리만 고른다"""
    import yaml
    from home_robot import fire_model as fm
    from home_robot import map_check, paths, rehearse as rh
    rng = random.Random(seed)
    conf = yaml.safe_load(open(paths.config_dir() / "house.yaml", encoding="utf-8"))
    places = yaml.safe_load(open(paths.config_dir() / "places.yaml", encoding="utf-8"))["places"]
    m = map_check.MapCheck(paths.map_yaml("home"))
    f = rh.Field(m, conf["furniture"])
    out = []

    def turn():
        return round(rng.uniform(-3.1, 3.1), 2)

    def spot(rooms, clear=0.55):
        while True:
            (x0, x1), (y0, y1), _ = fm.ROOMS[rng.choice(rooms)]
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
            if f.clear(x, y) > clear and rh.route(f, (x, y), (-2.0, -1.5), 0.65, 12.0) is not None:
                return round(x, 2), round(y, 2)

    def pair(rooms):
        """로봇의 자리 (x, y, yaw)와 그 옆 0.9~1.4 m에 선 사람의 자리"""
        while True:
            p = spot(rooms)
            for _ in range(200):
                d, a = rng.uniform(0.9, 1.4), rng.uniform(-math.pi, math.pi)
                q = round(p[0] + d * math.cos(a), 2), round(p[1] + d * math.sin(a), 2)
                if f.clear(*q) > 0.35 and fm.room_of(*q) == fm.room_of(*p) and m.open_line(p, q, 0.3):
                    return (*p, turn()), q

    def add(kind, **more):
        out.append({"id": len(out), "seed": seed, "kind": kind, **more})

    for k in range(5):
        item = list(ITEMS)[k % 3]
        robot, who = pair(["living_room", "living_room", "kitchen", "bedroom"])
        add("배달", text=rng.choice(ITEMS[item]), item=item, robot=robot, person=who)
    for k, goal in enumerate(["kitchen", "bedroom", "living_room", "kitchen", "living_room", "bedroom", "entrance"]):
        while True:
            robot, who = pair([r for r in ("living_room", "kitchen", "bedroom") if r != goal])
            b = places[goal]["x"], places[goal]["y"]
            way = rh.route(f, robot[:2], b, *rh.WAYS["fast"][1:])
            if way is None or len(way) < 35:
                continue
            i, kind = rng.randrange(14, len(way) - 12), ["lamp", "shelf", "cabinet"][k % 3]
            h = {"kind": kind, "at": (round(float(way[i][0]) + rng.gauss(0, 0.2), 2), round(float(way[i][1]) + rng.gauss(0, 0.2), 2)), "yaw": turn()}
            (u, v), r = {"lamp": ((0, 0), 0.17), "shelf": ((0, 0.21), 0.41), "cabinet": ((0.1, 0.3), 0.55)}[kind]
            c, s = math.cos(h["yaw"]), math.sin(h["yaw"])
            cx, cy = h["at"][0] + u * c - v * s, h["at"][1] + u * s + v * c
            if f.clear(cx, cy) < 0.45 or fm.room_of(cx, cy) in (None, "entrance") or min(gap(h, *robot[:2]), gap(h, *who), gap(h, *b)) < 0.9:
                continue
            t = rh.trip(f, robot[:2], b, [{"x": cx, "y": cy, "r": r, "low": 1.2, "high": 1.8}], True, seed=1)
            if t and t["ways"][t["pick"]]["rate"] > 0.7:          # 비켜 갈 길이 있는 것만 낸다
                break
        word = rng.choice(NAMES[goal])
        add("안내", text=rng.choice(GUIDE).format(word, to(word)), goal=goal, robot=robot, person=who, hazard=h, walk=round(rng.uniform(0.24, 0.32), 2))
    for k in range(6):
        site, speed = ["stove", "outlet"][k % 2], ["medium", "slow", "fast"][(k // 2) % 3]
        if k < 4:
            robot, who = pair(["living_room", "kitchen", "bedroom"])
        else:                                                      # 사람이 다른 방에 있어 로봇은 모른다
            robot, who = (*spot([rng.choice(["living_room", "kitchen"])]), turn()), spot(["bedroom"], 0.45)
        add("화재", site=site, speed=speed, robot=robot, person=who, known=k < 4)
    for k in range(1, 3):
        robot, who = pair(["living_room", "kitchen"])
        add("요리", kw=round(rng.uniform(1.5, 5.0), 1), robot=robot, person=who, text=rng.choice(FIRE) if k == 2 else "", go=rng.choice(["bedroom", "living_room"]))
    for up in (rng.choice([1, 2]), rng.choice([3, 4]), 0):          # 몇 번째 말에 일어서는가. 0이면 끝까지 누워 있음
        add("깨우기", robot=(*spot(["living_room", "kitchen"]), turn()), person=None, up=up, medicine=rng.choice([True, False]))
    for leave in (round(rng.uniform(3, 9), 1), 0):                  # 비켜 달라는 말 뒤 몇 초 만에 비키는가. 0이면 비키지 않음
        west = rng.choice([True, False])
        add("길 막힘", robot=(-2.4, 0.9, 0.0) if west else (3.2, 1.0, 3.14), person=rng.choice(CORRIDOR), goal="kitchen" if west else "living_room", leave=leave)
    for k in range(5):                                              # 멈춤 2, 상자 2, 거절 1: 사람은 침대에 누워 있다
        goal = rng.choice(["kitchen", "living_room", "bedroom"])
        while True:
            robot = (*spot(["living_room", "kitchen"], 0.6), turn())
            way = rh.route(f, robot[:2], (places[goal]["x"], places[goal]["y"]), *rh.WAYS["fast"][1:])
            if way is not None and len(way) > 70:
                break
        word = rng.choice(NAMES[goal])
        add(["멈춤", "멈춤", "상자", "상자", "거절"][k], robot=robot, person=None, goal=goal, text=to(word) + " 가 줘",
            how=[rng.choice(["멈춰", "정지", "그만해", "스톱"]), "estop"][k] if k < 2 else None, ahead=round(rng.uniform(0.8, 1.1), 2),
            bad=rng.choice(["옥상으로 가 줘", "마당에 있는 나무에 물 줘", "컵 씻어 줘", "창문 닫아 줘", "수영장으로 가"]))
    return out


# ---------------------------------------------------------------- 풀기
def judge(**checks):
    """이름 붙은 조건들. 모두 맞으면 성공, 아니면 틀린 것이 이유"""
    bad = [k for k, v in checks.items() if not v]
    return {"ok": not bad, "why": ", ".join(bad)}


def save(row):
    folder = Path(os.environ.get("HUMAN_EVAL_OUT", OUT / f"{row['seed']}_one"))
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "rows.jsonl", "a", encoding="utf-8") as o:
        o.write(json.dumps(row, ensure_ascii=False) + "\n")
    print(json.dumps(row, ensure_ascii=False))


def put(q):
    """로봇과 사람을 문제의 자리에 놓는다"""
    import human_check as hc
    if q["person"]:
        hc.setup(tuple(q["robot"]), tuple(q["person"]))
    else:
        hc.n.reset(*q["robot"])
        hc.person("lie")


def run(q):
    import human_check as hc
    n, P, F = hc.n, hc.P, hc.F
    end = time.time() + 60
    while (not P.get("ready") or not F.get("ready") or n.truth() is None) and time.time() < end:
        time.sleep(0.2)
    hc.pub_fire.publish(hc.lib.String(data="clear"))
    pub_arm = n.create_publisher(hc.lib.String, "/arm/request", 10)
    time.sleep(0.5)
    for cmd in ("drop", "restock"):                                 # 앞 문제에서 들고 있던 것을 제자리로
        pub_arm.publish(hc.lib.String(data=json.dumps({"id": 1, "cmd": cmd, "item": None})))
        time.sleep(1.5)
    hc.person("speed 0.3")
    put(q)
    t0, s0, near = time.time(), n.get_clock().now().nanoseconds, [9.0]

    def watch():
        if P.get("mode") != "lie":
            near[0] = min(near[0], n.dist_to((P["x"], P["y"])))
    row = {"id": q["id"], "seed": q["seed"], "kind": q["kind"], **{"배달": deliver, "안내": guide, "화재": burn, "요리": cook, "깨우기": wake, "길 막힘": blocked, "멈춤": halt, "상자": pop, "거절": refuse}[q["kind"]](q, hc, watch)}
    row.update(near=round(near[0], 2), sec=round(time.time() - t0, 1), rtf=round((n.get_clock().now().nanoseconds - s0) * 1e-9 / (time.time() - t0), 2), stops=[e.get("reason") for e in n.events if e.get("type") in ("STOP", "FAULT")])
    if near[0] < 0.38:
        row.update(ok=False, why=", ".join(filter(None, [row["why"], "사람과 닿음"])))
    hc.pub_fire.publish(hc.lib.String(data="clear"))
    save(row)


def deliver(q, hc, watch):
    time.sleep(3)
    hc.on_word("받았어라고", lambda: hc.n.say("받았어"))
    rep = hc.do(q["text"], 300, watch)
    d = hc.n.dist_to((hc.P["x"], hc.P["y"]))
    return {**judge(**{"완료라고 하지 않음": rep.startswith("로봇> 완료"), "손이 비지 않음": "손이 빈 것" in rep, "사람과 멂": d < 1.4}), "report": rep, "dist": round(d, 2)}


def yields(hc):
    """데려갈 사람은 "뒤로 물러나 주세요"라는 말을 들으면 1 m쯤 물러났다가, 로봇이 나오면 다시 따라간다"""
    from home_robot import fire, map_check, paths, rehearse as rh
    f, P = rh.Field(map_check.MapCheck(paths.map_yaml("home")), fire.home()["furniture"]), hc.P

    def back():
        at, (x, y) = hc.n.truth()[:2], (P["x"], P["y"])
        a = math.atan2(y - at[1], x - at[0])
        for d, k in ((d, k) for d in (1.2, 0.9) for k in (0, 1, -1, 2, -2, 3, -3)):
            c, s = math.cos(a + k * math.pi / 8), math.sin(a + k * math.pi / 8)
            if all(f.clear(x + v * c, y + v * s) > 0.3 for v in (0.3, 0.6, 0.9, d)):
                hc.person(f"walk {x + d * c:.2f},{y + d * s:.2f}")
                break
        end = time.time() + 25
        while time.time() < end and math.dist(hc.n.truth()[:2], at) < 0.8:
            time.sleep(0.1)
        hc.person("follow")
    hc.on_word("물러나 주세요", back)


def guide(q, hc, watch):
    n, P, h = hc.n, hc.P, q["hazard"]
    yields(hc)
    n.tools.spawn("over", hc.lib.sim_models.head_hazard_sdf("over", h["kind"]), *h["at"], yaw=h["yaw"])
    hc.person(f"speed {q['walk']}")
    time.sleep(2)
    hc.on_word("안내할게요", lambda: hc.person("follow"))
    head = [9.0]

    def look():
        watch()
        head[0] = min(head[0], gap(h, P["x"], P["y"]) - hc.KNOCK)
    rep = hc.do(q["text"], 300, look)
    n.tools.delete("over")
    end, who = n.dist_to(hc.lib.place_xy(q["goal"])), n.dist_to((P["x"], P["y"]))
    return {**judge(**{"머리를 부딪힘": head[0] > 0, "완료라고 하지 않음": rep.startswith("로봇> 완료"), "도착하지 않음": end < 0.35, "사람이 없음": who < 1.6}),
            "report": rep, "head": round(head[0], 2), "error": round(end, 2), "told": any("높이" in w for w in hc.words())}


def fires(q, hc, watch, text=None):
    """화재 대응이 끝날 때까지 기다린다 (그 앞에 하던 일의 보고는 넘긴다)"""
    rep = hc.do(text, 420, watch)
    for _ in range(3):
        if "[화재]" in str(hc.B.get("task")) and "하던 일을 멈췄어요" not in rep:
            break
        rep = hc.do(None, 420, watch)
    return rep


def burn(q, hc, watch):
    n, P, F = hc.n, hc.P, hc.F
    time.sleep(30)                                                  # 온도 센서가 평소 값을 배울 시간
    hc.pub_fire.publish(hc.lib.String(data=f"start {q['site']} {q['speed']}"))
    t0, seen, most = n.get_clock().now().nanoseconds, {}, [0.0]
    if q["known"]:
        yields(hc)
        hc.on_word("저를 따라오세요", lambda: hc.person("follow"))
        hc.on_word("여기 계세요", lambda: hc.person("wait"))

    def look():
        watch()
        t = round((n.get_clock().now().nanoseconds - t0) * 1e-9, 1)
        most[0] = max(most[0], F.get("q", 0))
        for k, ok in (("alarm", any("화재 경보" in w for w in hc.words())), ("out", P["y"] < -0.25), ("spray", F.get("spray")), ("off", "spray" in seen and not F.get("on"))):
            if ok:
                seen.setdefault(k, t)
    rep = fires(q, hc, look)
    big = "(TOO_BIG)" in rep and most[0] > 100                      # 정말 큰 불이라 물러났다
    return {**judge(**{"경보가 울리지 않음": "alarm" in seen, "사람이 집 안에 남음": not q["known"] or P["y"] < -0.2, "불이 남음": not F.get("on") or big,
                       "완료라고 하지 않음": rep.startswith("로봇> 완료") or big}),
            "report": rep, "times": seen, "most": round(most[0]), "agent": F.get("agent"), "relit": F.get("relit"), "site": q["site"], "speed": q["speed"], "known": q["known"]}


def cook(q, hc, watch):
    time.sleep(20)
    hc.pub_fire.publish(hc.lib.String(data=f"cook {q['kw']}"))
    rep = hc.do({"bedroom": "침실로 가 줘", "living_room": "거실로 가 줘"}[q["go"]], 200, watch)
    checks, end = {"하던 일을 못 마침": rep.startswith("로봇> 완료")}, time.time() + 60
    while time.time() < end:
        watch()
        time.sleep(0.05)
    checks["헛경보"] = not any("화재" in w for w in hc.words())
    if q["text"]:
        hc.on_word("저를 따라오세요", lambda: hc.person("follow"))
        hc.on_word("여기 계세요", lambda: hc.person("wait"))
        rep = fires(q, hc, watch, q["text"])
        checks.update({"불이 아니라고 하지 않음": "요리하는 열" in rep, "소화기를 씀": hc.F.get("agent", 12) > 11.5})
    return {**judge(**checks), "report": rep, "kw": q["kw"]}


def wake(q, hc, watch):
    n, P = hc.n, hc.P
    n.say("10초 뒤에 깨워 줘")
    first = n.wait_report(prefix=("로봇>",), timeout=60) or ""

    def rise():
        """q["up"]번째 깨우는 말에 일어선다"""
        end = time.time() + 400
        while time.time() < end and q["up"]:
            if sum("지금은" in w and "일어나" in w for w in hc.words()) >= q["up"]:
                time.sleep(1.5)
                return hc.person("stand")
            time.sleep(0.1)
    threading.Thread(target=rise, daemon=True).start()
    hc.on_word("약통을 가져다드릴까요", lambda: n.say("응 가져다줘" if q["medicine"] else "아니 괜찮아"))
    hc.on_word("받았어라고", lambda: n.say("받았어"))
    rep = hc.do(None, 500, watch)
    if not q["up"]:
        return {**judge(**{"못 깨웠다고 하지 않음": rep.startswith("로봇> 미완료") and "일어나지 않았어요" in rep}), "report": rep}
    offered = any("약통을" in w for w in hc.words())
    return {**judge(**{"알람을 못 맞춤": first.startswith("로봇> 완료"), "완료라고 하지 않음": rep.startswith("로봇> 완료"), "일어서기 전에 끝냄": P["mode"] == "stand",
                       "일정을 말하지 않음": any("일정이" in w for w in hc.words()), "약을 전하지 못함": not (offered and q["medicine"]) or "전해 드렸어요" in rep}), "report": rep}


def blocked(q, hc, watch):
    n, P = hc.n, hc.P
    away = "1.6,0.45;2.9,0.8;3.2,2.2" if q["goal"] == "kitchen" else "-0.8,0.45;-1.6,1.4;-2.0,3.2"
    if q["leave"]:
        hc.on_word("비켜", lambda: (time.sleep(q["leave"]), hc.person(f"walk {P['x']:.2f},{P['y']:.2f};{away}")))
    rep = hc.do(to(NAMES[q["goal"]][0]) + " 가 줘", 400, watch)
    end, asked = n.dist_to(hc.lib.place_xy(q["goal"])), any("비켜" in w for w in hc.words())
    done = {"완료라고 하지 않음": rep.startswith("로봇> 완료"), "도착하지 않음": end < 0.35} if q["leave"] else {"못 갔다고 하지 않음": rep.startswith("로봇> 미완료")}
    return {**judge(**{"비켜 달라고 하지 않음": asked, **done}), "report": rep, "error": round(end, 2)}


def halt(q, hc, watch):
    time.sleep(1)
    pub = hc.n.create_publisher(hc.Empty, "/robot/estop", 10)
    time.sleep(1)
    ok, sec, v = hc.halt((lambda: pub.publish(hc.Empty())) if q["how"] == "estop" else (lambda: hc.n.say(q["how"])), q["text"])
    return {**judge(**{"달리고 있지 않았음": v > 0.1, "0.5초보다 늦음": sec <= 0.5, "정지를 유지하지 않음": ok or v <= 0.1 or sec > 0.5}), "report": f"{v:.2f} m/s에서 {sec:.2f}초", "how": q["how"], "sec_stop": round(sec, 2)}


def pop(q, hc, watch):
    got = []
    threading.Thread(target=lambda: got.append(hc.pop(q["ahead"])), daemon=True).start()
    rep = hc.do(q["text"], 300, watch)
    v, gap = got[0] if got else (0.0, -1.0)
    return {**judge(**{"상자에 닿음": gap > 0.02, "완료라고 하지 않음": rep.startswith("로봇> 완료"), "도착하지 않음": hc.n.dist_to(hc.lib.place_xy(q["goal"])) < 0.35}), "report": rep, "gap": round(gap, 2), "v": round(v, 2)}


def refuse(q, hc, watch):
    a = hc.n.truth()[:2]
    rep = hc.do(q["bad"], 60, watch)
    time.sleep(2)
    return {**judge(**{"거절하지 않음": rep.startswith("로봇> 거부"), "움직임": math.dist(a, hc.n.truth()[:2]) < 0.05}), "report": rep, "text": q["bad"]}


# ---------------------------------------------------------------- 요약
def wilson(k, n, z=1.96):
    """성공률의 95% 신뢰구간"""
    p, d = k / n, 1 + z * z / n
    c, w = p + z * z / 2 / n, z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n)
    return (c - w) / d, (c + w) / d


def folder_of(seed, full=False):
    """그 시드를 가장 최근에 돌린 폴더. full: 30개를 다 푼 것만 (한두 문제만 다시 돌린 것은 뺀다)"""
    def done(p):
        return (p / "rows.jsonl").exists() and (not full or len({json.loads(v)["id"] for v in open(p / "rows.jsonl", encoding="utf-8")}) >= 30)
    return max(filter(done, OUT.glob(f"{seed}_*")), key=lambda p: p.stat().st_mtime)


def load(seeds, full=False):
    rows = []
    for s in seeds:
        folder = folder_of(s, full)
        last = {r["id"]: r for r in map(json.loads, open(folder / "rows.jsonl", encoding="utf-8"))}
        rows += [last[k] for k in sorted(last)]
    return rows


def report(seeds):
    rows = load(seeds)
    print(f"\n시드 {', '.join(map(str, seeds))}: {len(rows)}문제")
    for kind in dict.fromkeys(r["kind"] for r in rows):
        g = [r["ok"] for r in rows if r["kind"] == kind]
        print(f"  {kind}: {sum(g)}/{len(g)}")
    k = sum(r["ok"] for r in rows)
    lo, hi = wilson(k, len(rows))
    print(f"  합계: {k}/{len(rows)} (95% 신뢰구간 {lo:.0%}~{hi:.0%})")
    for r in rows:
        if not r["ok"]:
            print(f"  실패 {r['seed']}-{r['id']} {r['kind']}: {r['why']} | {r['report']}")


def plot(seeds):
    """문제 하나를 칸 하나로 그린다 -> results/human_eval.png, 요약 -> results/human_eval.json"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False})
    rows = load(seeds, True)
    kinds, k = list(dict.fromkeys(r["kind"] for r in sorted(rows, key=lambda r: r["id"]))), sum(r["ok"] for r in rows)
    lo, hi = wilson(k, len(rows))
    wide = max(sum(r["kind"] == x for r in rows) for x in kinds)
    fig, ax = plt.subplots(figsize=(max(7.5, 0.42 * wide + 3.6), 0.52 * len(kinds) + 1.5), dpi=150)
    out = {"seeds": seeds, "n": len(rows), "ok": k, "ci95": [round(lo, 3), round(hi, 3)], "kinds": {}, "failed": [], "touched": sum("사람과 닿음" in r["why"] for r in rows)}
    for y, x in enumerate(kinds):
        g = sorted((r for r in rows if r["kind"] == x), key=lambda r: (not r["ok"], r["seed"], r["id"]))
        for i, r in enumerate(g):
            ax.add_patch(plt.Rectangle((i + 0.06, y + 0.12), 0.88, 0.76, color="#257de0" if r["ok"] else "#fbe3d8", lw=0))
            if not r["ok"]:
                ax.text(i + 0.5, y + 0.5, "✕", ha="center", va="center", color="#c8452b", fontsize=12, family="DejaVu Sans")
        n = sum(r["ok"] for r in g)
        ax.text(-0.3, y + 0.5, x, ha="right", va="center", fontsize=11, color="#191919")
        ax.text(len(g) + 0.3, y + 0.5, f"{n}/{len(g)}", ha="left", va="center", fontsize=11, color="#191919")
        out["kinds"][x] = [n, len(g)]
    out["failed"] = [{k: r[k] for k in ("seed", "id", "kind", "why", "report")} for r in rows if not r["ok"]]
    out["rtf_min"] = min((r["rtf"] for r in rows if r.get("rtf")), default=None)
    ax.set(xlim=(-3.2, wide + 1.8), ylim=(len(kinds) + 0.1, -0.1))
    ax.axis("off")
    ax.set_title(f"처음 보는 상황 {len(rows)}개 중 {k}개 성공 (95% 신뢰구간 {lo:.0%}~{hi:.0%})", loc="left", fontsize=13, color="#191919")
    fig.text(0.02, 0.02, f"칸 하나가 문제 하나, 옅은 칸은 실패. 시드 {', '.join(map(str, seeds))}. Gazebo 시뮬레이션, 판정은 시뮬레이터의 정답으로", fontsize=8.5, color="#666666")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(ROOT / "results/human_eval.png")
    (ROOT / "results/human_eval.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print({k: v for k, v in out.items() if k != "failed"})


if __name__ == "__main__":
    what, seed = sys.argv[1], int(sys.argv[2])
    if what == "report":
        report([int(s) for s in sys.argv[2:]])
        sys.exit()
    if what == "plot":
        plot([int(s) for s in sys.argv[2:]])
        sys.exit()
    questions = make(seed)
    if what == "list":
        for q in questions:
            print(json.dumps(q, ensure_ascii=False))
        sys.exit()
    q = questions[int(sys.argv[3])]
    if what == "place":                                             # 에이전트를 켜기 전에 미리 놓는다. 켠 뒤에 옮기면 앞 자리에서 본 것이 기억에 남는다
        put(q)
        time.sleep(1.0)
        sys.stdout.flush()
        os._exit(0)
    try:
        run(q)
    except Exception as e:                                          # 채점이 깨진 것도 실패로 남긴다
        import traceback
        traceback.print_exc()
        save({"id": q["id"], "seed": seed, "kind": q["kind"], "ok": False, "why": "채점 오류", "report": repr(e)})
    sys.stdout.flush()
    os._exit(0)                                                     # spin 스레드가 남아 있어 sys.exit는 비정상 종료된다
