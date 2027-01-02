"""사람형 로봇 기능 점검 (human.launch.py). 판정은 로봇의 말이 아니라 정답(위치, 불의 세기)으로 한다.

  bash tools/run_human.sh                  # 전부 (여러 벌 동시)
  python3 tools/human_check.py f1 h1       # 켜 둔 시뮬레이션에서 고른 것만
f1 컵 가져다주기 · h1 매달린 등을 비켜 안내 · h2 튀어나온 선반 · w1 깨우고 일정, 약까지 · b1 가스레인지 불 · b2 콘센트 불, 이동 중 경보 · b3 소화기 밸브 고장
p1 길을 막은 사람 · c1 요리하는 열은 불이 아님 · z1 "이제 잘게": 충전소에서 기다리다 깨우러 감 · k1 미끄러운 화장실에 들어갔다 나오기 · k2 화장실 문 앞까지 안내 · m1 약과 물을 한 번에, 두 번째 약은 되묻기 · m2 넘어졌다는 말에 하던 일을 멈추고 도우러 감 · m3 바쁠 때 부탁은 나중에 · m4 약 시간이 되면 먼저 찾아옴(CAPSTONE_CLOCK=07:58로 켠다) · d1 말없이 쓰러지고 대답이 없음: 119(모의) · d2 등 뒤에서 쓰러짐: 돌아보고, 괜찮다고 하면 그만둠 · d3 이동 중에 쓰러진 사람을 봄 · d4 침대에 누운 사람은 쓰러진 것이 아님, 안부 확인 · q1 이유와 온도, 이동 중에 시각 묻기 · f2 나 따라와 · f3 침실로 약통 갖다주기 · l1 주변 설명과 일정 · t1 여러 곳을 오가며 예행연습의 예상과 실제 비교
s1 이동 중 "멈춰"와 비상정지 · s2 갑자기 나타난 상자 · s3 되묻기와 거절
"""
import json
import math
import sys
import threading
import time

import scenario_lib as lib
from home_robot.paths import log_dir
from std_msgs.msg import Empty

LIVING, BEHIND = (-3.5, 1.2, 0.0), (-4.3, 1.2)
COOK = (4.4, 1.3)                               # 주방에 서 있는 사람 (의자에서 0.7 m)
KNOCK = 0.12                                    # 사람 머리의 반지름 [m]
lib.init()
n = lib.Harness("human_check")
P, F, B = {}, {}, {}
n.create_subscription(lib.String, "/sim/person_state", lambda m: P.update(json.loads(m.data)), 10)
n.create_subscription(lib.String, "/sim/fire_state", lambda m: F.update(json.loads(m.data)), 10)
n.create_subscription(lib.String, "/robot/brain", lambda m: B.update(json.loads(m.data)), 10)
pub, pub_fire, pub_arm = (n.create_publisher(lib.String, t, 10) for t in ("/sim/person", "/sim/fire", "/arm/request"))


def person(cmd):
    print(f"  사람> {cmd}")
    pub.publish(lib.String(data=cmd))
    time.sleep(0.5)


def words():
    return [r[3:] for r in n.all_reports() if r.startswith("말> ")]


def on_word(part, act, timeout=400):
    """그 말을 들으면 사람이 할 일"""
    def run():
        end = time.time() + timeout
        while time.time() < end:
            if any(part in w for w in words()):
                time.sleep(1.0)
                return act()
            time.sleep(0.05)
    threading.Thread(target=run, daemon=True).start()


def do(text=None, timeout=300, watch=None):
    """시키고 끝날 때까지 기다린다. 그동안 watch()를 0.05초마다 부른다"""
    if text:
        n.say(text)
    out = []
    threading.Thread(target=lambda: out.append(n.wait_report(prefix=("로봇>",), timeout=timeout)), daemon=True).start()
    t0 = time.time()
    while not out:
        if watch:
            watch()
        time.sleep(0.05)
    for r in n.all_reports():
        if not r.startswith(("명령", "계획", "지시")):
            print("   ", r)
    print(f"    {out[0]}  ({time.time() - t0:.0f}초)  머리 센서가 본 것 {[(h['x'], h['y'], h['r'], h['low'], h['high']) for h in B.get('hazards', [])]}")
    return out[0] or ""


def restock():
    """앞 장면에서 사람에게 준 물건을 작업대로 돌려놓고, 약을 드렸다는 기록도 지운다. 같은 장면을 되풀이할 수 있게"""
    (log_dir() / "care.json").unlink(missing_ok=True)
    pub_arm.publish(lib.String(data=json.dumps({"id": "restock", "cmd": "restock", "item": ""})))


def setup(robot=LIVING, who=BEHIND):
    restock()
    if P.get("mode") and n.dist_to(who) < 0.9:      # 로봇 위에 사람을 놓지 않는다: 부딪힌 것으로 알고 멈춘다
        n.reset(*robot)
    person("at %.2f %.2f" % who)
    n.reset(*robot)
    time.sleep(0.7)
    P["mode"] = ""


def f1():
    setup(LIVING, (-2.4, 1.2))
    on_word("받았어라고", lambda: n.say("받았어"))
    near = [9.0]
    rep = do("컵 가져다줘", watch=lambda: near.__setitem__(0, min(near[0], n.dist_to((P["x"], P["y"])))))
    print(f"    사람과 가장 가까웠을 때 {near[0]:.2f} m (닿으면 0.38 m)")
    d = n.dist_to((P["x"], P["y"]))
    print(f"    사람과의 거리 {d:.2f} m")
    return {"F1 컵을 손으로 집어 가져다줌": rep.startswith("로봇> 완료") and d < 1.3 and near[0] > 0.42 and "손이 빈 것" in rep}


def f2():
    """거실에서 주방까지 걷는 사람을 따라간다"""
    setup(LIVING, (-2.6, 1.2))
    n.say("나 따라와")
    end = time.time() + 60
    while not any("따라갈게요" in w for w in words()) and time.time() < end:
        time.sleep(0.05)
    ok, gaps = time.time() < end, []
    person("walk -1.0,0.8;-0.6,0.45;1.2,0.4;2.8,0.5;3.6,1.0")
    goal, end = (3.6, 1.0), time.time() + 120
    while math.dist((P["x"], P["y"]), goal) > 0.15 and time.time() < end:
        gaps.append(n.dist_to((P["x"], P["y"])))
        time.sleep(0.05)
    time.sleep(8)
    last = n.dist_to((P["x"], P["y"]))
    rep = do("됐어", 30)
    print(f"    걷는 동안 사람과의 거리 {min(gaps):.2f}~{max(gaps):.2f} m (닿으면 0.38 m), 사람이 선 뒤 {last:.2f} m")
    return {"F2 따라다니기: 방을 옮겨도 놓치지 않고 닿지 않음": ok and rep.startswith("로봇> 완료") and last < 1.5 and min(gaps) > 0.42}


def f3():
    """부른 자리가 아니라 말한 곳으로 가져간다"""
    setup(LIVING, (6.0, 1.6))
    on_word("먼저 물컵을", lambda: n.say("받았어"))
    on_word("약통이에요", lambda: n.say("고마워"))
    rep = do("침실로 약통 갖다줘")
    d = n.dist_to(lib.place_xy("bedroom"))
    print(f"    침실과의 거리 {d:.2f} m")
    return {"F3 말한 곳(침실)으로 가져다줌": rep.startswith("로봇> 완료") and d < 1.5}


def l1():
    setup(LIVING, (-2.5, 0.63))
    near, plan = do("주변에 뭐가 있어?", 60), do("오늘 일정 알려 줘", 60)
    return {"L1 주변 설명: 한 시 방향 사람": "한 시 방향 1.1미터에 사람" in near, "L1 일정": plan.startswith("로봇> 보고") and "일정" in plan}


def guide(name, hazard, kind, r, yaw=0.0):
    """물건을 매달아 두고 안내시킨다. 사람 머리와 물건 사이의 가장 가까운 거리"""
    setup()
    n.tools.spawn(name, lib.sim_models.head_hazard_sdf(name, kind), *hazard, yaw=yaw)
    time.sleep(1)
    on_word("안내할게요", lambda: person("follow"))
    near = [9.0, 9.0]

    def watch():
        near[0] = min(near[0], math.dist((P["x"], P["y"]), hazard) - r - KNOCK)
        near[1] = min(near[1], n.dist_to(hazard) - r)
    rep = do("주방까지 안내해 줘", watch=watch)
    n.tools.delete(name)
    told = [w for w in words() if "높이" in w]
    end = n.dist_to(lib.place_xy("kitchen"))
    print(f"    머리와의 틈 {near[0]:.2f} m, 로봇과의 틈 {near[1]:.2f} m, 도착 오차 {end:.2f} m, 예행연습 {B.get('compare', [])[-2:]}")
    return rep, near[0], told, end


def h1():
    rep, gap, told, end = guide("lamp", (-1.9, 0.85), "lamp", 0.17)
    return {"H1 매달린 등: 알려 주고 비켜 안내": rep.startswith("로봇> 완료") and gap > 0 and bool(told) and end < 0.35}


def h2():
    rep, gap, told, end = guide("shelf", (-2.2, 0.35), "shelf", 0.35)
    return {"H2 튀어나온 선반: 알려 주고 비켜 안내": rep.startswith("로봇> 완료") and gap > 0 and bool(told) and end < 0.35}


def w1():
    restock()
    n.reset(-1.0, 0.45, 0.0)
    person("lie")
    n.say("10초 뒤에 깨워 줘")
    first = n.wait_report(prefix=("로봇>",), timeout=60) or ""
    on_word("일어나", lambda: person("stand"))
    on_word("약통을 가져다드릴까요", lambda: n.say("응 가져다줘"))
    on_word("먼저 물컵을", lambda: n.say("받았어"))
    on_word("약통이에요", lambda: n.say("받았어"))
    rep = do(None, 400)
    return {"W1 깨우고 일정 안내, 약까지": first.startswith("로봇> 완료") and rep.startswith("로봇> 완료") and P["mode"] == "stand" and any("일정이" in w for w in words())
            and ("함께 전해 드렸어요" in rep or not any("약통을" in w for w in words()))}


def z1():
    """충전소에 가 있다가 깨울 시각에 맞춰 침대로 오는가. 자는 동안 소리를 내지 않는가"""
    setup()
    person("lie")
    t0 = time.time()
    rep = do("나 이제 잘게, 4분 뒤에 깨워 줘")
    quiet, at = words(), n.truth()[:2]
    far = math.dist(at, (-2.0, -1.5))
    print(f"    충전소와의 거리 {far:.2f} m, 말 {quiet}")
    n.events.clear()
    left = came = None                               # 충전소를 떠난 때, 침대 옆에 온 때
    while time.time() - t0 < 300 and not any("일어나" in w for w in words()):
        now, xy = time.time() - t0, n.truth()[:2]
        left = left or (now if math.dist(xy, (-2.0, -1.5)) > 0.6 else None)
        came = came or (now if math.dist(xy, (0.9, 3.2)) < 0.35 else None)
        time.sleep(0.2)
    woke, bed = time.time() - t0, math.dist(n.truth()[:2], (0.9, 3.2))
    time.sleep(2)
    person("stand")
    on_word("약통을 가져다드릴까요", lambda: n.say("아니 괜찮아"))
    end = n.wait_report(prefix=("로봇>",), timeout=150) or ""
    print(f"    출발 {left or 0:.0f}초, 침대 옆 도착 {came or 0:.0f}초, 알람 240초쯤")
    print(f"    {woke:.0f}초 뒤 첫 깨우는 말, 침실과의 거리 {bed:.2f} m, {end}")
    return {"Z1 잘게: 충전소에서 기다리다 제때 깨움": rep.startswith("로봇> 완료") and far < 0.4 and len(quiet) == 1 and abs(woke - 240) < 15 and came and came > 205 and bed < 1.0 and end.startswith("로봇> 완료")}


def m4():
    """약 시간이 되면 시키지 않아도 사람에게 와서 묻고, 약과 물을 가져다준다"""
    setup((-2.0, -1.5, 0.0), (-3.4, 1.2))
    n.say("거실로 가 줘")                         # 사람을 한 번 보게 한다
    do(None, 200)
    n.say("충전하러 가")
    do(None, 200)
    on_word("약통을 가져다드릴까요", lambda: n.say("응 가져다줘"))
    on_word("먼저 물컵을", lambda: n.say("받았어"))
    on_word("약통이에요", lambda: n.say("고마워"))
    rep = do(None, 420)
    return {"M4 약 시간에 먼저 찾아와 약과 물을 챙김": rep.startswith("로봇> 완료") and "함께 전해 드렸어요" in rep}


def wet(goal, who_at, robot):
    """시키고, 화장실 안에서 가장 빨랐던 속도를 함께 돌려준다"""
    setup(robot, who_at)
    got = {"fast": 0.0}

    def watch():
        x, y, a, v, w = n.truth()
        if y > 5.9:
            got["fast"] = max(got["fast"], abs(v))
    return do(goal, 200, watch), got


def k1():
    """화장실: 미끄러운 바닥에서 천천히 움직여 들어갔다가 나온다"""
    out = {}
    rep, got = wet("화장실로 가 줘", (-5.4, 1.2), LIVING)
    d = n.dist_to((-1.85, 6.85))
    slow = any("미끄러워" in r for r in n.all_reports())
    slips = [e["type"] for e in n.events if e.get("reason") == "SLIP"]
    print(f"    도착 오차 {d:.2f} m, 화장실에서 가장 빠를 때 {got['fast']:.2f} m/s, 미끄러짐 {slips}")
    out["K1 화장실로 감: 천천히, 멈추지 않고 도착"] = rep.startswith("로봇> 완료") and d < 0.35 and slow and got["fast"] < 0.2 and "STOP" not in slips
    n.events.clear()
    rep = do("거실로 가 줘", 200)
    slips = [e["type"] for e in n.events if e.get("reason") == "SLIP"]
    print(f"    돌아서 나오는 동안 미끄러짐 {slips}")
    out["K1 화장실에서 돌아서 나옴"] = rep.startswith("로봇> 완료") and n.dist_to(LIVING[:2]) < 0.4 and "STOP" not in slips
    return out


def k2():
    """사람을 화장실까지 안내: 바닥이 미끄럽다고 말하고, 로봇은 안에 들어가지 않는다"""
    setup((-2.4, 4.4, 0.0), (-3.0, 4.2))
    on_word("안내할게요", lambda: person("follow"))
    said = []

    def watch():
        if not said and any("미끄러" in w for w in words()):
            said.append(n.truth()[1])
    rep = do("화장실까지 안내해 줘", 200, watch)
    gap = math.dist((P["x"], P["y"]), (-1.9, 5.82))
    print(f"    미끄럽다고 말한 자리 y {said} (문은 5.82), 사람과 문의 거리 {gap:.2f} m, 로봇 {n.truth()[:2]}")
    return {"K2 화장실 문 앞까지 안내: 미끄럽다고 알리고 밖에서 기다림": rep.startswith("로봇> 완료") and bool(said) and said[0] < 5.6 and n.truth()[1] < 5.6 and gap < 1.5}


def m1():
    """약만 들고 오면 드실 수 없다: 약통은 받침에, 물컵은 손에 들고 한 번에 가져온다. 금방 또 달라고 하면 되묻는다"""
    setup(LIVING, (-2.4, 1.2))
    on_word("먼저 물컵을", lambda: n.say("받았어"))
    on_word("약통이에요", lambda: n.say("고마워"))
    trips, t0 = [False, 0], time.time()

    def watch():                                   # 작업대 앞에 몇 번 갔는가
        there = n.dist_to(lib.place_xy("counter")) < 0.5
        trips[1] += there and not trips[0]
        trips[0] = there
    rep = do("약 가져다줘", 400, watch)
    print(f"    작업대에 간 횟수 {trips[1]}, {time.time() - t0:.0f}초")
    print("   ", (log_dir() / "care.json").read_text(encoding="utf-8").replace("\n", " "))
    n.say("약 먹었어")
    time.sleep(2)
    n.say("약통 좀 가져다줘")
    ask = n.wait_report(prefix=("질문:",), timeout=60) or ""
    n.say("아니")
    no = n.wait_report(prefix=("로봇>",), timeout=60) or ""
    print("   ", ask, "|", no)
    return {"M1 약과 물을 한 번에 가져다드림": rep.startswith("로봇> 완료") and "함께 전해" in rep and trips[1] == 1 and n.dist_to((P["x"], P["y"])) < 1.3,
            "M1 약을 또 달라고 하면 되묻고 그만둠": "드셨다고 하셨어요" in ask and "하지 않음" in no}


def m2():
    """주방으로 가던 중에 거실에 있는 사람이 넘어졌다고 한다"""
    setup((-2.4, 1.2, 3.14), (-3.6, 1.2))
    time.sleep(3)
    n.say("주방으로 가 줘")
    n.wait_moving(0.15)
    time.sleep(4)
    t0 = time.time()
    on_word("이제 괜찮으세요", lambda: n.say("응 이제 괜찮아"))
    n.say("나 넘어졌어 도와줘")
    first = n.wait_report(prefix=("말> 괜찮으세요",), timeout=20)
    sec = time.time() - t0
    rep = do(None, 200)
    while "도와드리기" not in rep and "곁에" not in rep and time.time() - t0 < 200:
        rep = do(None, 200)
    d = n.dist_to((P["x"], P["y"]))
    print(f"    {sec:.1f}초 만에 대답, 사람과의 거리 {d:.2f} m, 알림 {[r for r in n.all_reports() if r.startswith('[모의]')]}")
    return {"M2 넘어졌다는 말: 하던 일을 멈추고 곁으로 감": bool(first) and sec < 5 and rep.startswith("로봇> 완료") and d < 1.3}


def m3():
    """가는 중에 시킨 일은 잊지 않고 마친 뒤에 한다"""
    setup((-2.4, 1.2, 0.0), (-5.4, 4.0))
    n.say("현관으로 가 줘")
    n.wait_moving(0.15)
    n.say("거실로 가 줘")
    one = do(None, 200)
    two = do(None, 200)
    return {"M3 바쁠 때 부탁한 일을 마친 뒤에 함": "현관" in one and "거실 도착" in two and any("마치고 할게요" in w for w in words()) and n.dist_to(LIVING[:2]) < 0.4}


def body_gap():
    """쓰러진 사람의 몸(발에서 머리까지 1.5 m)과 로봇 가운데의 거리"""
    x, y = n.truth()[:2]
    dx, dy = x - P["x"], y - P["y"]
    t = min(1.5, max(0.0, dx * math.cos(P["yaw"]) + dy * math.sin(P["yaw"])))
    return math.hypot(dx - t * math.cos(P["yaw"]), dy - t * math.sin(P["yaw"]))


def fell(part="괜찮으세요", limit=60):
    """쓰러지게 하고, 로봇이 알아채고 말할 때까지 [초]"""
    person("fall")
    t0 = time.time()
    while time.time() - t0 < limit and not any(part in w for w in words()):
        time.sleep(0.05)
    return time.time() - t0


def called():
    return [r for r in n.all_reports() if "119 신고:" in r]


def d1():
    """말없이 쓰러져 대답도 없다: 곁으로 가서 세 번 묻고 119에 신고한다(모의). 나중에 일어나면 다시 알린다"""
    setup(LIVING, (-1.9, 1.3))
    time.sleep(3)
    sec, t0, near = fell(), time.time(), [9.0]

    def watch():
        near[0] = min(near[0], body_gap())
        if called() and not near[1:]:
            near.extend((time.time() - t0, body_gap()))
            threading.Timer(15, lambda: person("wait")).start()
    rep = do(None, 300, watch)
    print(f"    알아채기 {sec:.0f}초, 신고 {near[1:2]}초, 그때 몸과의 거리 {near[2:]}, 가장 가까웠을 때 {near[0]:.2f} m, {called()}")
    return {"D1 말없이 쓰러짐: 알아채고 곁으로 감": sec < 15 and near[0] > 0.42 and len(near) > 2 and near[2] < 1.5,
            "D1 대답이 없으면 119(모의), 일어나면 다시 알림": bool(called()) and rep.startswith("로봇> 완료")}


def d2():
    """로봇의 등 뒤에서 쓰러진다: LiDAR에 보인 낯선 것을 돌아본다. 괜찮다고 하면 신고하지 않고 다시 묻지 않는다"""
    setup((-4.6, 1.2, 3.14), (-2.9, 1.5))
    time.sleep(3)
    sec = fell()
    on_word("쓰러지신 것 같아서", lambda: n.say("응 괜찮아 그냥 누워 있는 거야"))
    rep = do(None, 200)
    asked = len(words())
    time.sleep(25)
    print(f"    알아채기 {sec:.0f}초, 그 뒤 25초 동안 한 말 {words()[asked:]}")
    return {"D2 등 뒤에서 쓰러짐: 돌아보고, 괜찮다면 그만둠": sec < 25 and rep.startswith("로봇> 완료") and not called() and len(words()) == asked}


def d3():
    """주방으로 가던 중에 앞에서 쓰러진다: 하던 일을 멈추고, 못 일어나겠다고 하면 바로 신고한다"""
    setup((-4.2, 1.2, 0.0), (-2.4, 0.5))       # 식탁 의자와 겹치지 않는 자리
    n.say("주방으로 가 줘")
    n.wait_moving(0.15)
    sec, near = fell(), [9.0]
    on_word("쓰러지신 것 같아서", lambda: n.say("다리가 아파서 못 일어나겠어"))
    threading.Thread(target=lambda: (time.sleep(70), person("wait")), daemon=True).start()
    rep, t0 = "", time.time()
    while "쓰러지신 분" not in rep and time.time() - t0 < 250:
        rep = do(None, 250, lambda: near.__setitem__(0, min(near[0], body_gap())))
    print(f"    알아채기 {sec:.0f}초, 가장 가까웠을 때 {near[0]:.2f} m, {called()}")
    return {"D3 이동 중에 쓰러진 사람: 멈추고 도움, 바로 119(모의)": sec < 20 and near[0] > 0.42 and bool(called()) and "못 일어나겠어" in called()[0] and "119" in rep}


def d4():
    """침대에 누워 있는 것은 쓰러진 것이 아니다. 안부를 확인하러 가면 깨우지 않고 나온다"""
    setup((1.5, 3.9, -2.2), (0.9, 3.4))
    person("lie")
    time.sleep(12)
    rep = do("할머니 잘 계신지 보고 와 줘", 300)
    end = do("집 한 바퀴 돌아 줘", 400)
    alarm = [w for w in words() if "쓰러" in w or "괜찮으세요" in w]
    return {"D4 침대에 누운 사람: 안부만 확인하고 나옴": "깨우지 않고" in rep, "D4 집을 도는 동안 잘못 알아챈 일 없음": end.startswith("로봇> 완료") and not alarm}


def burn(site, speed, robot, who, text=None, broken=False):
    setup(robot, who)
    pub_fire.publish(lib.String(data="clear"))
    if broken:
        time.sleep(0.5)
        pub_fire.publish(lib.String(data="valve off"))
    time.sleep(25)                                  # 온도 센서가 평소 값을 배울 시간
    pub_fire.publish(lib.String(data=f"start {site} {speed}"))
    t0, most, seen, fast = n.get_clock().now().nanoseconds, [0.0], {}, [0.0]
    on_word("저를 따라오세요", lambda: person("follow"))
    on_word("여기 계세요", lambda: person("wait"))
    on_word("다치거나", lambda: n.say("응 괜찮아"))
    if text:
        threading.Timer(36.0, lambda: n.say(text)).start()

    def watch():
        most[0] = max(most[0], F.get("q", 0))
        t = (n.get_clock().now().nanoseconds - t0) * 1e-9
        for k, ok in (("경보", any("화재 경보" in w for w in words())), ("대피", any("여기 계세요" in w for w in words())), ("뿌림", F.get("spray")), ("꺼짐", "뿌림" in seen and not F.get("on")), ("설명", any("다치거나" in w for w in words()))):
            if ok:
                seen.setdefault(k, round(t, 1))
        if "설명" in seen:
            seen.setdefault("설명할 때 사람과의 거리", round(n.dist_to((P["x"], P["y"])), 2))
        if "경보" in seen:
            fast[0] = max(fast[0], n.truth()[3])
        if n.truth()[1] < -0.4 and "대피" not in seen:
            seen.setdefault("문을 나설 때 사람과의 거리", round(n.dist_to((P["x"], P["y"])), 1))
    rep = do(None, 400, watch)
    while "[화재]" not in str(B.get("task")) or rep.startswith("로봇> 미완료") and "하던 일을 멈췄어요" in rep or "도착을 확인" in rep:      # 경보와 거의 동시에 하던 일이 끝나기도 한다
        rep = do(None, 400, watch)
    print(f"    불이 난 뒤 [초]: {seen}, 가장 큰 세기 {most[0]:.0f} kW, 남은 소화제 {F.get('agent')}초, 다시 붙음 {F.get('relit')}, 사람 ({P['x']:.1f}, {P['y']:.1f}), 가장 빠를 때 {fast[0]:.2f} m/s, 119 {[r for r in n.all_reports() if '[모의] 119' in r]}")
    return rep, seen


def told(seen):
    """소화기를 갖다 놓고 사람 곁에서 설명했는가, 상황이 바뀔 때마다 119에 알렸는가(모의)"""
    return seen.get("설명할 때 사람과의 거리", 9) < 1.6 and sum("[모의] 119" in r for r in n.all_reports()) >= 3


def b1():
    rep, seen = burn("stove", "medium", (-1.0, 1.0, 3.14), (-2.2, 1.0))
    return {"B1 가스레인지 불: 대피시키고 끔": rep.startswith("로봇> 완료") and not F["on"] and P["y"] < -0.2 and "꺼짐" in seen and seen.get("문을 나설 때 사람과의 거리", 9) < 2.0, "B1 사람 곁에서 상황 설명, 119 이어서 알림(모의)": told(seen)}


def b2():
    rep, seen = burn("outlet", "medium", (3.2, 1.0, 0.0), COOK, "침실로 가 줘")
    return {"B2 일하던 중 콘센트 불: 멈추고 대응": rep.startswith("로봇> 완료") and not F["on"] and "꺼짐" in seen and seen.get("문을 나설 때 사람과의 거리", 9) < 2.0, "B2 사람 곁에서 상황 설명, 119 이어서 알림(모의)": told(seen)}


def b3():
    """소화기 밸브가 답하지 않는다: 가지러 가지 않고, 사람 곁에서 못 껐다고 설명한다"""
    rep, seen = burn("outlet", "slow", (-3.0, 1.0, 3.14), (-4.2, 1.2), broken=True)
    pub_fire.publish(lib.String(data="clear"))
    return {"B3 소화기 고장: 불에 다가가지 않고 대피, 설명": "답하지 않아요" in rep and "뿌림" not in seen and P["y"] < -0.2 and told(seen)}


def c1():
    setup((3.2, 1.0, 0.0), COOK)
    pub_fire.publish(lib.String(data="clear"))
    pub_fire.publish(lib.String(data="cook 4"))
    time.sleep(60)
    calm = not any("화재" in w for w in words())
    on_word("저를 따라오세요", lambda: person("follow"))
    on_word("여기 계세요", lambda: person("wait"))
    on_word("다치거나", lambda: n.say("응 괜찮아"))
    rep = do("주방에 불났어")
    pub_fire.publish(lib.String(data="clear"))
    return {"C1 요리하는 열: 스스로는 경보 없음": calm, "C1 불났다는 말에 가서 보고 아니라고 함": "요리하는 열" in rep and not F.get("spray")}


def q1():
    setup()
    asked, told = [0.0], [""]
    def ask():                                  # 가는 도중에 시각을 묻는다: 멈추지 않고 바로 대답해야 한다
        if not asked[0] and n.dist_to(LIVING) > 1.0:
            asked[0] = time.time()
            n.say("지금 몇 시야?")
        if asked[0] and not told[0]:
            told[0] = next((w for w in words() if w.startswith("지금은 ")), "")
            if told[0]:
                print(f"    이동 중 시각: {time.time() - asked[0]:.2f}초 만에 \"{told[0]}\"  (PC 시계 {time.strftime('%H:%M')})")
    a, b, c = do("주방으로 가 줘", watch=ask), do("왜 그 길로 왔어?"), do("지금 집 온도가 몇 도야?")
    return {"Q1 이유와 온도": a.startswith("로봇> 완료") and "머릿속으로" in b and "도" in c,
            "Q1 이동 중에 시각을 물으면 멈추지 않고 대답": a.startswith("로봇> 완료") and "시" in told[0]}


def p1():
    """좁은 현관 복도 한가운데에 사람이 서 있다: 비켜 달라고 하고, 비키면 지나간다"""
    setup((-2.4, 0.9, 0.0), (-0.35, 0.42))
    near = [9.0]
    on_word("비켜", lambda: (time.sleep(6), person("walk -0.35,0.42;1.6,0.45;2.9,0.8;3.2,2.2")))
    rep = do("주방으로 가 줘", watch=lambda: near.__setitem__(0, min(near[0], n.dist_to((P["x"], P["y"])))))
    print(f"    사람과 가장 가까웠을 때 {near[0]:.2f} m (닿으면 0.38 m)")
    return {"P1 길을 막은 사람: 닿지 않고 비켜 달라고 함": rep.startswith("로봇> 완료") and near[0] > 0.42 and any("비켜" in w for w in words())}


def t1():
    ok = 0
    setup((-2.0, -1.5, 0.0), (6.5, 1.2))
    for p in ("거실", "주방", "침실", "현관", "거실", "충전소"):
        ok += do(f"{p}{'로' if p in ('거실', '충전소', '침실') else '으로'} 가 줘").startswith("로봇> 완료")
    for c in B.get("compare", []):
        print("    ", c)
    return {"T1 여섯 곳 이동": ok == 6}


def halt(act, goal="침실로 가 줘"):
    """달리는 중에 act()로 세운다. (그때 속도, 멈추기까지 [초], 정지 유지, 정지 중 명령 거절)"""
    n.say(goal)
    n.wait_moving(0.15)
    time.sleep(1.0)
    v, t = n.speed(), time.time()
    act()
    sec = n.stop_time(t)
    n.wait_report(prefix=("로봇>",), timeout=30)
    n.say("거실로 가 줘")
    rep = n.wait_report(prefix=("로봇>",), timeout=60) or ""
    held = n.state.get("latched") is True and n.speed() < 0.02
    n.resume()
    print(f"    {v:.2f} m/s에서 {sec:.2f}초 만에 정지, 정지 유지 {held}, 정지 중 명령: {rep[:60]}")
    return v > 0.1 and sec <= 0.5 and held and "로봇> 완료" not in rep, sec, v


def s1():
    estop = n.create_publisher(Empty, "/robot/estop", 10)
    out = []
    for act in (lambda: n.say("멈춰"), lambda: estop.publish(Empty())):
        setup((-3.5, 1.2, 0.0), (6.5, 1.2))
        out.append(halt(act)[0])
    return {"S1 이동 중 멈춰, 비상정지: 0.5초 안에 정지하고 유지": all(out)}


def pop(ahead=0.9, stay=6.0, half=0.15):
    """달리는 로봇 앞 ahead m에 상자가 나타났다가 stay초 뒤 치워진다. 상자와 가장 가까웠을 때 몸 앞면과의 틈 [m]"""
    n.wait_moving(0.15)
    time.sleep(1.0)
    x, y, yaw, v = n.truth()[:4]
    bx, by = x + ahead * math.cos(yaw), y + ahead * math.sin(yaw)
    n.tools.spawn("pop", lib.sim_models.box_sdf("pop"), bx, by, yaw=yaw)
    gap, end = 9.0, time.time() + stay
    while time.time() < end:
        dx, dy = n.truth()[0] - bx, n.truth()[1] - by
        u, w = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
        gap = min(gap, math.hypot(max(abs(u) - half, 0), max(abs(w) - half, 0)) - 0.22)
        time.sleep(0.01)
    n.tools.delete("pop")
    return v, gap


def s2():
    ok = []
    for goal in ("주방으로 가 줘", "거실로 가 줘"):
        setup((-3.0, 1.0, 0.0) if "주방" in goal else (3.2, 1.0, 3.14), (-5.5, 4.0))
        got = []
        threading.Thread(target=lambda: got.append(pop()), daemon=True).start()
        rep = do(goal)
        v, gap = got[0] if got else (0, -1)
        print(f"    {v:.2f} m/s로 가던 중 0.9 m 앞에 상자: 가장 가까울 때 틈 {gap:.2f} m, {rep[:50]}, 사건 {[e.get('reason') for e in n.events if e.get('type') in ('STOP', 'FAULT')]}")
        ok.append(rep.startswith("로봇> 완료") and gap > 0.02 and not any(e.get("reason") == "IMPACT" for e in n.events))
    return {"S2 갑자기 나타난 상자: 닿지 않고, 끝까지 감": all(ok)}


def s3():
    setup()
    n.say("저기로 가")
    ask = n.wait_report(prefix=("질문:",), timeout=60)
    n.say("주방")
    went = n.wait_report(prefix=("로봇>",), timeout=200) or ""
    no = [do(x, 60) for x in ("옥상으로 가 줘", "피아노 옮겨 줘")]
    return {"S3 모르는 곳은 되묻고, 못 하는 일은 거절": bool(ask) and went.startswith("로봇> 완료") and all(r.startswith("로봇> 거부") for r in no)}


if __name__ == "__main__":
    results = {}
    for part in sys.argv[1:]:
        print(f"== {part}")
        t = time.time()
        while not P.get("ready") and time.time() - t < 60:
            time.sleep(0.2)
        try:
            results.update({part: False} if not P else globals()[part]())
        except Exception as e:
            print("  Error", repr(e))
            results[part] = False
    lib.finish(results, "human_" + "_".join(sys.argv[1:]))
