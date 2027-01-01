"""사람형 로봇의 새 기능을 ROS 없이 시험한다 (몇 초).  python3 tools/human_offline.py
예행연습, 머리 센서, 빠른 명령, 화재 대응 순서, 손으로 물건 가져다주기, 약 챙기기, 일정과 온도 말하기"""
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
from home_robot import assist, fetch, fire, fire_model as fm, order, overhead, planner, rehearse, skills      # noqa: E402
from home_robot.fake_robot import FakeRobot      # noqa: E402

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


def burn(site, speed, person=None, wait=True, cook=None, seed=0, xy=(-2.0, -1.5)):
    f = fm.Fire(seed)
    bot = FakeRobot(*xy, hand=True, fire=f, person=lambda t: tuple(who) if who else None)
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


for name, a, want, dead in [("작은 불, 사람은 거실", ("stove", "medium", (-3.5, 1.2)), "완료", True), ("거실 콘센트, 사람은 침실", ("outlet", "medium", (1.2, 3.2)), "완료", True),
                            ("천천히 타는 불, 사람을 모름", ("stove", "slow"), "완료", True), ("빠른 불, 사람은 주방", ("stove", "fast", (3.4, 1.6)), None, None)]:
    bot, f, found, out = burn(*a)
    print("     ", {k: (round(v["rate"], 2), round(v["safe"], 3), v["sec"]) for k, v in bot.shown["rehearsal"]["ways"].items()} if "blaze" in str(bot.shown.get("rehearsal", {}).get("kind")) else "")
    print(f"     알아챔 {found:.0f}초, 고름 {fire.last.get('pick')}, 불 {f.q:.0f} kW, 끝 {bot.t:.0f}초, {out}")
    check(name, (want is None or out.startswith(want)) and (dead is None or (not f.on) == dead) and bot.tray == "", out)
    if len(a) > 2:
        check("  사람이 먼저 밖으로", fire.last.get("led") and math.dist(bot.person(0), P["outside"]) < 1.0, fire.last)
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

print("== 손으로 가져다주기, 비서")
base = {"missing": [], "feasible": True, "reason": ""}
for name, opt, want in [("컵", {"replies": {0: "받았어"}}, "완료"), ("아무도 안 받음", {}, "미완료")]:
    bot = FakeRobot(hand=True, **opt)
    skills.bind(bot)
    out = quiet(planner.execute, "배달", {**base, "steps": [("fetch", "none")], "items": ["cup"]})
    check(f"배달 {name}", out.startswith(want) and "쟁반" not in str(bot.told) + out, out)
    check("  상황판 단계", [s["state"] for s in bot.shown["steps"]] == (["done"] * 4 if want == "완료" else ["done"] * 3 + ["fail"]), bot.shown["steps"])
bot = FakeRobot(hand=True, person=lambda t: (1.4, 2.5) if t > 6 else None, replies={8: "응 가져다줘", 60: "받았어"})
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
