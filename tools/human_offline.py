"""사람형 로봇의 새 기능을 ROS 없이 시험한다 (몇 초).  python3 tools/human_offline.py
예행연습, 머리 센서, 빠른 명령, 말없이 쓰러진 사람, 화재 대응 순서, 손으로 물건 가져다주기, 약 챙기기, 일정과 온도 말하기"""
import contextlib
import io
import math
import os
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "home_robot"))
os.environ["CAPSTONE_LOG_DIR"], os.environ["ROBOT"] = "/tmp/capstone_offline_logs/human", "human"
from home_robot import assist, care, fall, fetch, fire, fire_model as fm, map_check, order, overhead, pace, paths, planner, rehearse, skills, speech      # noqa: E402
from home_robot.fake_robot import FakeRobot      # noqa: E402
from home_robot.person import Seer      # noqa: E402

bad = []


def check(name, ok, info=""):
    print(f"  {'OK ' if ok else 'XX '} {name} {'' if ok else info}")
    if not ok:
        bad.append(name)


def quiet(f, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return f(*a, **k)


skills.load_places()
P = {k: (v["x"], v["y"]) for k, v in {**skills.PLACES, **skills.VIA}.items()}

print("== 상황에 맞는 속도")
usual, rush = pace.choose(clear=0.8), pace.choose(True, clear=0.8)
check("트인 길은 빠르게, 급하면 더 빠르게", usual["v"] == pace.USUAL and rush["v"] == pace.FAST and rush["why"] == "급한 일", (usual, rush))
slow = {"좁은 길": pace.choose(clear=0.35), "앞에 사람": pace.choose(person=1.0, clear=0.8), "물컵을 들고 감": pace.choose(cup=True, clear=0.8), "사람 걸음에 맞춤": pace.choose(guide=1.2, clear=0.8)}
check("좁은 길, 사람 앞, 물컵, 안내는 천천히. 까닭도 맞음", all(v["why"] == k and v["v"] <= (pace.CUP if "물컵" in k else pace.BASE) for k, v in slow.items()), slow)
check("급해도 사람 곁과 좁은 길에서는 늦춤", pace.choose(True, person=1.0, clear=0.8)["v"] == pace.BASE == pace.choose(True, clear=0.3)["v"])
check("안내: 바짝 따라오면 조금 빨리, 뒤처지면 천천히", pace.choose(guide=0.8)["v"] > pace.choose(guide=1.15)["v"] > pace.choose(guide=1.4)["v"])
check("앞이 막힐수록 늦춤: 멈추는 거리(반응 0.3초, 감속 1.8 m/s²)가 정지선 밖", all((v := pace.ahead(d, 0.60)) * 0.3 + v * v / 3.6 < d - 0.36 for d in np.arange(0.62, 1.4, 0.05)))
check("119는 일일구로 읽음", speech.sound("119에 신고할게요. 119 신고 화면, 1190원, 3.119") == "일일구에 신고할게요. 일일구 신고 화면, 1190원, 3.119", speech.sound("119에 신고할게요. 119 신고 화면, 1190원, 3.119"))

print("== 예행연습")
r = FakeRobot(hand=True)
t = rehearse.trip(r.field, P["living_room"], P["kitchen"], (), True, seed=1)
check("거실 -> 주방: 고른 길은 거의 성공", t["ways"][t["pick"]]["rate"] > 0.9, t["ways"])
lamp = [{"x": 3.6, "y": 0.7, "r": 0.25, "low": 1.45, "high": 1.75}]
t = rehearse.trip(r.field, (2.0, 0.42), (5.6, 1.0), lamp, True, seed=1)
clear = min(math.dist(p, (3.6, 0.7)) for p in t["ways"][t["pick"]]["path"].tolist())
check("머리 높이 물건을 비켜 가는 길을 고름", t["pick"] in ("around", "wide") and t["ways"][t["pick"]]["rate"] > t["ways"].get("fast", {"rate": 0})["rate"] and clear > 0.45, (t["pick"], clear))
high = rehearse.tries(r.field, np.linspace((2.85, 1.3), (4.8, 1.3), 20), [{**lamp[0], "y": 1.3, "low": 1.6}], True, 1.70, rng=np.random.default_rng(0))
check("로봇은 지나가도 키 큰 사람은 부딪힘을 앎", high["rate"] < 0.1 and "머리" in high["why"], high["why"])

me, who, out = (1.2, 4.09), (1.88, 4.79), P["outside"]         # 침실의 좁은 길목에 사람이 서 있다 (평가 시드 203의 14번)
stand = [{"x": who[0], "y": who[1], "r": 0.25, "low": 0.0, "high": 1.7, "self": True}]
t = rehearse.trip(r.field, me, out, stand, True, seed=1)
spot = rehearse.lure(r.field, me, who, out)
check("하나뿐인 길목에 선 사람: 막힌 것을 알고, 불러낼 자리를 찾음", (t is None or t["ways"][t["pick"]]["rate"] < 0.2) and spot is not None and math.dist(spot, who) > 1.3, (t and t["pick"], spot))
legs = {"to_ext": 6.0, "ext_fire": 3.0, "exit_ext": 1.0, "to_person": 0.0, "person_exit": 11.0}
b = [rehearse.blaze(13.0, fm.ALPHA["medium"], legs, True, True, False, 40.0, seed=k) for k in range(20)]
near = [w for w in b if abs(w["ways"]["fight"]["safe"] - w["ways"]["evacuate"]["safe"]) < 0.05]
check("안전한 정도가 비슷하면 사람부터 대피", near and all(w["pick"] == "evacuate" for w in near), [w["pick"] for w in near])

print("== 머리 센서")
o = overhead.Overhead(r.map)
g = np.stack(np.meshgrid(np.linspace(1.4, 1.6, 6), np.linspace(-0.2, 0.2, 9), [0.05, 0.15]), -1).reshape(-1, 3)
for _ in range(4):
    o.add(g, (3.0, 1.0, 0.0), 1.47)
h = o.things()
check("매달린 물건 하나를 찾음", len(h) == 1 and math.dist((h[0]["x"], h[0]["y"]), (4.5, 1.0)) < 0.12 and 1.5 < h[0]["low"] < 1.55, h)
for _ in range(40):
    o.add(np.zeros((0, 3)), (3.0, 1.0, 0.0), 1.47)
check("치우면 잊음", not o.things(), o.things())
o.add(g, (3.0, 1.0, 0.0), 1.47, [(4.5, 1.0)])
check("사람은 물건으로 치지 않음", not o.cells, len(o.cells))

print("== 빠른 명령 (LLM 없이)")
for text, want in [("불이야", "fire"), ("주방에 불났어", "fire"), ("연기가 나", "fire"), ("왜 그 길로 왔어?", "why"), ("왜 돌아서 갔어?", "why"), ("집 안 온도 알려 줘", "temp"),
                   ("지금 몇 도야?", "temp"), ("불 꺼 줘", None), ("불나면 어떻게 해?", None), ("주방으로 가 줘", None), ("7시에 깨워 줘", None), ("컵 가져다줘", None)]:
    q = order.quick(text)
    check(f"{text} -> {want}", (q and q["steps"][0][0]) == want, q)

print("== 화재 대응")


def burn(site, speed, person=None, works=True, cook=None, seed=0, xy=(-2.0, -1.5), ghost=None):
    f = fm.Fire(seed)
    bot = FakeRobot(*xy, hand=True, fire=f, person=lambda t: ghost if ghost and fire.last.get("agent", 12) < 12 else tuple(who) if who else None)      # ghost: 불을 끈 뒤 사람으로 잘못 본 가구
    bot.works, bot.notes = works, []
    bot.notice = bot.notes.append
    who = list(person) if person else None
    go, esc = bot.navigate, bot.escort

    def escort(x, y, *a):                       # 사람이 따라온다
        out = esc(x, y, *a)
        who[:] = (x - 0.8, y)
        a[-1].__self__.track.xy = tuple(who)
        return out
    bot.escort = escort
    skills.bind(bot)
    bot.pass_time(80)
    f.cook(cook) if cook else f.start(site, fm.ALPHA[speed])
    t0 = bot.t
    while not bot.alarm and bot.t - t0 < 300:
        bot.pass_time(1.0)
    found = bot.t - t0 if bot.alarm else None
    room = bot.alarm[0] if bot.alarm else "none"
    out = quiet(planner.execute, "[화재]", planner.fire_order(room))
    return bot, f, found, out


bot, *_ = burn("stove", "medium", (-3.5, 1.2), ghost=(-3.2, 3.0))
check("집 안의 가구를 사람으로 잘못 보아도 대피한 사람 곁에서 설명", bot.pose()[1] < -0.3, [round(v, 1) for v in bot.pose()])
for name, a, want, dead in [("작은 불, 사람은 거실", ("stove", "medium", (-3.5, 1.2)), "완료", True), ("거실 콘센트, 사람은 침실", ("outlet", "medium", (1.2, 3.2)), "완료", True),
                            ("천천히 타는 불, 사람을 모름", ("stove", "slow"), "완료", True), ("빠른 불, 사람은 주방", ("stove", "fast", (3.4, 1.6)), None, None)]:
    bot, f, found, out = burn(*a)
    print("     ", {k: (round(v["rate"], 2), round(v["safe"], 3), v["sec"]) for k, v in bot.shown["rehearsal"]["ways"].items()} if "blaze" in str(bot.shown.get("rehearsal", {}).get("kind")) else "")
    print(f"     알아챔 {found:.0f}초, 고름 {fire.last.get('pick')}, 불 {f.q:.0f} kW, 끝 {bot.t:.0f}초, {out}")
    check(name, (want is None or out.startswith(want)) and (dead is None or (not f.on) == dead) and bot.tray == "", out)
    if want:
        said = " ".join(t[2] for t in bot.told)
        check("  소화기를 갖다 놓고 사람 곁에서 설명, 119 신고와 추가 신고(모의)", "불은 다 꺼졌어요" in said and "다치거나" in said and said.index("불을 껐어요") < said.index("불은 다 꺼졌어요")
              and (len(a) < 3 or math.dist(bot.xy, bot.person(0)) < 1.3) and bot.notes[0].startswith("[모의] 119 신고: ") and "행복로" in bot.notes[0]
              and sum("119 추가 신고" in x for x in bot.notes) == (2 if len(a) > 2 else 1) and all("실제로 전화하지 않음" in x for x in bot.notes if "119" in x), (bot.notes, said, bot.xy))
    if len(a) > 2:
        check("  사람이 먼저 밖으로", fire.last.get("led") and math.dist(bot.person(0), P["outside"]) < 1.0, fire.last)
bot, f, found, out = burn("stove", "medium", (-3.5, 1.2), works=False)
check("소화기 밸브가 답하지 않으면 가지러 가지 않고 대피만, 다시 신고", "답하지 않아요" in out and bot.tray == "" and fire.last.get("led") and "끄지 못함" in bot.notes[-1] and math.dist(bot.xy, bot.person(0)) < 1.3, (out, bot.notes))
bot, f, found, out = burn(None, None, cook=4.0)
check("요리하는 열은 경보를 울리지 않거나 가서 보고 아니라고 함", found is None or "요리" in out, (found, out))
bot, f, found, out = burn("stove", "fast", None)
bot.stop_for_fire = True
check("불이 나면 하던 일을 멈춤", "실패(FIRE)" in quiet(skills.go_to, "kitchen"))

print("== 불부터 껐을 때, 작업대에 바짝 섰을 때")
real = rehearse.blaze
rehearse.blaze = lambda *a, **k: {**(b := real(*a, **k)), "pick": "fight"}      # 불부터 끄기로 정한 경우
bot, f, found, out = burn("outlet", "medium", (1.2, 3.2))
rehearse.blaze = real
check("불을 끈 뒤 사람을 데리고 나감", out.startswith("완료") and "밖으로 데리고 나갔어요" in out and math.dist(bot.person(0), P["outside"]) < 1.0, out)
bot, back = FakeRobot(*P["counter"], hand=True), []
arm, bot.back_off = bot.arm, back.append
bot.creep = lambda d: back.append(-d)
for shift, want in ((-0.13, 0.13), (0.17, -0.17)):
    back.clear()
    bot.tray = ""
    bot.arm = lambda cmd, item, sec: ("COLLISION", f"counter, shift={shift:+.2f}") if cmd == "load" and not back else arm(cmd, item, sec)
    skills.bind(bot)
    out = quiet(fetch.load_item, "remote")
    check(f"작업대에서 {abs(shift)} m {'가깝게' if shift < 0 else '멀리'} 섰으면 옮겨 서서 다시 집음", out.startswith("성공") and back == [want], (out, back))

print("== 소화제가 모자랄 때")


def sprayed(hot):
    """hot(뿌린 시간, 지난 시간): 불꽃이 보이는가. (fight의 결과, 뿌린 시간)"""
    bot = FakeRobot(*P["kitchen"], hand=True, fire=fm.Fire(0))
    bot.tray, used, bot.growth = "extinguisher", [0.0], lambda room, site: (30.0, fm.ALPHA["medium"])
    go = bot.pass_time

    def pass_time(sec):
        used[0] += sec * bot.sprayed
        go(sec)
    bot.pass_time = pass_time
    bot.thermal = lambda: (400.0 if hot(used[0], bot.t) else 80.0, 0.0)
    skills.bind(bot)
    fire.last.clear()
    fire.last.update(t0=0.0, room="kitchen", site="stove", on=True)
    return quiet(fire.fight, "kitchen", "stove"), used[0]


out, used = sprayed(lambda used, t: used < 11.0)
check("소화제가 끝나기 직전에 꺼진 불은 껐다고 함", out == "" and used < 12.6, (out, used))
again = [None]


def relight(used, t):
    if used > 5 and again[0] is None:
        again[0] = t + 8                       # 한 번 꺼졌다가 8초 뒤 다시 붙어 계속 탄다
    return again[0] is None or t > again[0]


out, used = sprayed(relight)
check("다시 붙은 불에는 남은 소화제만 쓰고 물러남", "FIRE_LEFT" in out and used < 12.6, (out, used))

print("== 말없이 쓰러진 사람")
beds = [(0.08, 1.02, 1.13, 2.77)]
head = np.array([[x, 0.11 * s, z] for x in np.linspace(0, 0.7, 15) for s in (-1, 1) for z in (0.16, 0.21)] + [[x, y, 0.16 + math.sqrt(max(0, 0.0256 - y * y))] for x in np.linspace(0.7, 1.5, 17) for y in np.linspace(-0.14, 0.14, 5)])


def see(seer, body, me, sec=5.0, more=None, **kw):
    """body 점들을 sec초 보여 주고 쓰러진 사람으로 알아챘는지"""
    w, got, t = fall.Watch(seer, kw.get("beds", beds)), None, 0.0
    while t < sec:
        got = w.add(t, np.concatenate([body + np.random.default_rng(int(t * 10)).normal(0, 0.01, body.shape)] + ([more] if more is not None else [])), me) or got
        t += 0.4
    return got, w


def put(body, x, y, a):
    c, s = math.cos(a), math.sin(a)
    return np.stack([x + c * body[:, 0] - s * body[:, 1], y + s * body[:, 0] + c * body[:, 1], body[:, 2]], 1)


seer = Seer(map_check.MapCheck(paths.map_yaml("home")))
box = np.array([[x, y, z] for x in np.linspace(0, 0.5, 11) for y in np.linspace(-0.25, 0.25, 11) for z in (0.15, 0.4)])
table = np.array([[x, y, z] for x in np.linspace(0, 1.3, 27) for y in np.linspace(0, 0.3, 7) for z in (0.57, 0.62)] + [[x, 0.0, z] for x in np.linspace(0, 1.3, 27) for z in (0.3, 0.43)])      # 식탁 상판의 앞쪽과 그 아래 가로대. 지도에는 다리만 있다
stand = np.array([[0.05 * math.cos(a), s + 0.05 * math.sin(a), z] for s in (-0.11, 0.11) for a in np.linspace(0, 6, 8) for z in np.linspace(0.1, 1.5, 12)])
for name, pts, want in [("거실 바닥에 누운 사람", put(head, -3.6, 1.0, 0.3), True), ("다른 방향", put(head, -2.0, 0.6, 2.6), True), ("서 있는 사람", put(stand, -2.6, 1.0, 0.0), False), ("상자", put(box, -2.6, 1.0, 0.4), False), ("식탁 상판", put(table, -3.6, 0.9, 0.0), False),
                        ("식탁 바로 옆에 누운 사람", np.concatenate([put(table, -3.6, 0.9, 0.0), put(head, -3.7, 1.3, 0.0) - [0, 0.68, 0]]), True),
                        ("침대에 누운 사람", put(head, 0.55, 2.65, -math.pi / 2) + [0, 0, 0.36], False), ("벽을 따라 보이는 띠", np.stack([np.linspace(-5, -3.6, 40), np.full(40, -0.02), np.full(40, 0.3)], 1), False)]:
    got, _ = see(seer, pts, (-3.0, 2.2, -1.5) if "침대" not in name else (0.9, 3.2, -1.9))
    check(f"{name}: {'알아챔' if want else '아님'}", bool(got) == want, got)
got, w = see(seer, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5))
check("누운 자리와 길이", math.dist((got["x"], got["y"]), (-2.88, 1.22)) < 0.15 and 1.3 < got["long"] < 1.7, got)
check("3초가 안 되면 아직 아님", see(seer, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5), 2.5)[0] is None)
check("요를 펴는 자리에서는 묻지 않음", see(seer, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5), beds=[(-4.0, -1.9, 0.6, 1.8)])[0] is None)
passing, hit = fall.Watch(seer, beds), None
for k in range(60):                          # 지나가는 길 옆에서 넘어진다: 시야(좌우 48도)에서 금방 벗어난다
    me, pts = (-4.2 + 0.25 * 0.3 * k, 1.2, 0.0), put(head, -2.2, 1.9, math.pi)
    seen = np.abs(np.arctan2(pts[:, 1] - me[1], pts[:, 0] - me[0])) < math.radians(48)
    hit = hit or (passing.add(k * 0.3, pts[seen], me) and k * 0.3)
check("지나가다가 옆에 쓰러진 사람을 봄", hit and hit < 6, hit)
up = put(stand, -2.9, 1.3, 1.2)
risen = [(w.add(5 + k * 0.4, up, (-3.0, 2.2, -1.5)), w.lying(5 + k * 0.4, (-3.0, 2.2, -1.5)))[1] for k in range(14)]
check("일어서면 4초 뒤에 일어난 것으로 봄", risen[0] is True and risen[-1] is False, risen)
w.hush(10.5)
check("일어난 뒤 곧 같은 자리에서 다시 쓰러지면 묻는다", any(w.add(16 + k * 0.4, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5)) for k in range(12)))
got, w = see(seer, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5))
none = [(w.add(5 + k * 0.4, np.zeros((0, 3)), (-3.0, 2.2, -1.5)), w.lying(5 + k * 0.4, (-3.0, 2.2, -1.5)))[1] for k in range(14)]
check("아무것도 안 보이면 일어났다고 하지 않음", none[-1] is None, none)
w.hush(5.0)
check("괜찮다고 하면 얼마 동안 다시 묻지 않음", not any(w.add(5 + k * 0.4, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5)) for k in range(20)))
for k in range(30):
    w.add(20 + k * 0.4, np.zeros((0, 3)), (-3.0, 2.2, -1.5))
check("일어났다가 같은 자리에서 다시 쓰러지면 또 알아챔", any(w.add(40 + k * 0.4, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5)) for k in range(12)))
check("LiDAR에 낯선 것이 보이면 한 번만 돌아봄", [w.hint([(-4.5, 2.0, 0.9)], (-3.0, 2.2), t) for t in (1, 2)] == [(-4.5, 2.0), None])
check("  서 있던 자리에 길게 누우면 다시 돌아봄", [w.hint([(-4.5, 2.0, 1.4)], (-3.0, 2.2), t) for t in (3, 4)] == [(-4.5, 2.0), None])
jump = fall.Watch(seer, beds)
far = [jump.add(k * 0.3, put(head, -3.6, 1.0, 0.3), (-3.0, 2.2, -1.5)) for k in range(6)] + [jump.add(1.8 + k * 0.3, np.zeros((0, 3)), (1.5, 3.9, -2.1)) for k in range(4)]
check("로봇의 위치를 새로 잡으면 그 전에 보던 것은 버림", not any(far), far)
ends = np.array([(-2.24, 1.51), (-2.28, 1.56), (-2.49, 1.55), (-2.64, 1.55), (-2.92, 1.50), (-2.95, 1.62), (-2.95, 1.37)])      # 시뮬레이션에서 발을 로봇 쪽으로 두고 누운 몸이 LiDAR에 보인 모양
legs = np.array([[x + 0.05 * math.cos(a), 1.5 + 0.05 * math.sin(a)] for x in (-3.0, -2.8) for a in np.linspace(2, 4, 5)])
check("LiDAR에 조각으로만 보이는 누운 몸도 돌아볼 것으로 봄, 서 있는 다리는 아님", len(fall.spread(ends)) == 1 and not fall.spread(legs) and not fall.spread([]), (fall.spread(ends), fall.spread(legs)))
wrong = [t for t, v in {"괜찮아": "fine", "아니야 괜찮아": "fine", "안 괜찮아": "hurt", "못 일어나겠어": "hurt", "일어날 수가 없어": "hurt", "응": "", "119 불러 줘": "hurt", "신고하지 마": "fine", "그냥 누워 있는 거야": "fine", "안 아파 괜찮아": "fine", "아니": "hurt", "도와줘": "hurt"}.items() if fall.state(t) != v]
check("대답 알아듣기", not wrong, wrong)
body = {"x": -2.9, "y": 1.2, "a": 0.3, "long": 1.5}
for name, opt, down, want, mock in [("대답이 없음", {}, lambda t: True, "미완료", True), ("괜찮다고 함", {"replies": {0: "응 괜찮아 그냥 누워 있는 거야"}}, lambda t: True, "완료", False), ("못 일어나겠다고 함", {"replies": {0: "못 일어나겠어"}}, lambda t: True, "미완료", True),
                                    ("스스로 일어남", {}, lambda t: t < 20, "완료", False), ("신고한 뒤에 일어남", {}, lambda t: t < 120, "완료", True)]:
    bot = FakeRobot(hand=True, **opt)
    bot.down, notes = down, []
    bot.notice = notes.append
    skills.bind(bot)
    out = quiet(planner.execute, "[도움]", planner.fall_order(body))
    check(f"쓰러짐: {name} -> {out}", out.startswith(want) and any("119 신고:" in x for x in notes) == mock and 0.8 < math.dist(bot.xy, (-2.9, 1.2)) < 1.7, (notes, bot.told, bot.xy))
    if mock:
        check("  신고 내용에 주소, 자리, 모의 표시", all(k in "".join(notes) for k in ("행복로", "거실", "실제로 걸지 않음")) and any("실제로 걸리지는 않아요" in x[2] for x in bot.told), notes)
bot = FakeRobot(hand=True)
bot.state, bot.down = {"level": "STOP", "reason": "USER_STOP", "latched": True}, lambda t: True
skills.bind(bot)
at, out = list(bot.xy), quiet(planner.execute, "[도움]", planner.fall_order(body))
check("멈춘 상태면 움직이지 않고 말과 신고만", bot.xy == at and "119" in out, (out, bot.xy))
for name, opt, bed, want in [("거실에 계심", {"person": lambda t: (-3.4, 1.2)}, False, "잘 계신"), ("침대에 누워 계심", {}, True, "깨우지 않고"), ("대답만 들림", {"replies": {1: "나 여기 있어"}}, False, "대답을 들었어요"), ("아무도 없음", {}, False, "아무도 안 보이고")]:
    bot = FakeRobot(hand=True, **opt)
    bot.bed = bed
    skills.bind(bot)
    out = quiet(planner.execute, "[안부]", planner.checkin_order())
    check(f"안부 확인: {name} -> {out}", want in out, (out, bot.told))
for text, want in {"할머니 잘 계신지 보고 와 줘": "checkin", "안부 확인해 줘": "checkin", "할머니가 쓰러졌는지 봐 줘": "checkin", "할머니가 거실에 쓰러졌어": "help", "안부 전해 줘": None}.items():
    q = order.quick(text)
    check(f"{text} -> {want}", (q["steps"][0][0] if q else None) == want or (want == "help" and care.is_help(text)), q)

print("== 손으로 가져다주기, 비서")
base = {"missing": [], "feasible": True, "reason": ""}
for name, opt, want in [("컵", {"replies": {0: "받았어"}}, "완료"), ("아무도 안 받음", {}, "미완료")]:
    bot = FakeRobot(hand=True, **opt)
    skills.bind(bot)
    out = quiet(planner.execute, "배달", {**base, "steps": [("fetch", "none")], "items": ["cup"]})
    check(f"배달 {name}", out.startswith(want) and "쟁반" not in str(bot.told) + out, out)
    check("  상황판 단계", [s["state"] for s in bot.shown["steps"]] == (["done"] * 4 if want == "완료" else ["done"] * 3 + ["fail"]), bot.shown["steps"])
bot = FakeRobot(hand=True, person=lambda t: (1.4, 2.5) if t > 6 else None, replies={8: "응 가져다줘", 60: "받았어", 61: "고마워"})
bot.temp = dict.fromkeys(fm.ROOMS, 22.4)
skills.bind(bot)
old = assist.events
(assist.log_dir() / "care.json").unlink(missing_ok=True)
assist.events = lambda d: [("", "저녁 약 먹기")]
out = quiet(planner.execute, "[알람]", planner.wake_order(datetime.now()))
assist.events = old
check("깨운 뒤 일정과 집 온도를 말함", any("22도" in t[2] and "일정이 1개" in t[2] for t in bot.told), bot.told)
check("약을 여쭙고 가져다드림", out.startswith("완료") and any("약통을 가져다드릴까요" in t[2] for t in bot.told), (out, bot.told))
quiet(fire.explain)
check("이유 설명", True)
print("전부 통과" if not bad else f"실패 {len(bad)}개: {bad}")
sys.exit(bool(bad))
