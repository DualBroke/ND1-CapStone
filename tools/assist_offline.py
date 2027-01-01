"""생활 도움 기능을 ROS 없이 시험한다.  python3 tools/assist_offline.py [logic|hear|intent]
  logic : 시각 읽기, 지금 시각 묻는 말 알아듣기, 깨우기 상황 7가지, 다시 말 거르기 (LLM 없음, 몇 초)
  hear  : 잘못 들은 말 바로잡기, 소리의 문제 찾기 (마이크, LLM 없음, 몇 초)
  intent: 새 명령 문장을 LLM이 알아듣는가 (Ollama 필요)
"""
import contextlib
import io
import math
import os
import sys
from datetime import timedelta
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "home_robot"))
os.environ["CAPSTONE_LOG_DIR"] = "/tmp/capstone_offline_logs"
os.environ["ROBOT"] = "burger"      # 기본 로봇으로 시험한다. 정하지 않으면 마지막에 켠 시뮬레이션의 로봇을 따른다
from home_robot import assist, fetch, hear, order, person, planner, skills, speech, things, when      # noqa: E402
from home_robot.demo_time import datetime                                  # noqa: E402
from home_robot.fake_robot import FakeRobot                              # noqa: E402
from home_robot.voice import sound_problem                               # noqa: E402

bad = []


def check(name, ok, info=""):
    print(f"  {'OK ' if ok else 'XX '} {name} {'' if ok else info}")
    if not ok:
        bad.append(name)


def quiet(f, *a):
    with contextlib.redirect_stdout(io.StringIO()):
        return f(*a)


def logic():
    n = datetime(2026, 12, 31, 22, 10)
    for text, want in [
            ("7시에 깨워 줘", (1, 7, 0)), ("내일 아침 일곱시 반에 깨워줘", (1, 7, 30)), ("10분 뒤에 깨워 줘", (0, 22, 20)),
            ("한 시간 반 뒤에 깨워", (0, 23, 40)), ("오후 3시에", (1, 15, 0)), ("내일 3시", (1, 15, 0)), ("모레 여덟 시 이십오 분", (2, 8, 25)),
            ("밤 12시에", (1, 0, 0)), ("내일 정오에", (1, 12, 0)), ("깨워 줘", None), ("11시에 깨워줘", (0, 23, 0)),
            ("19시 30분", (1, 19, 30)), ("다섯시에 깨워줘", (1, 5, 0)), ("내일 25시", None)]:
        t = when.parse(text, n)
        got = t and ((t.date() - n.date()).days, t.hour, t.minute)
        check(f"시각 {text}", got == want, got)

    for text in ("지금 몇 시야?", "몇 시야", "몇 시예요?", "지금이 몇 시지?", "지금 몇 시쯤 됐어?", "몇 시나 됐어?", "몇 시인지 알려 줘", "몇 시인지 모르겠어",
                 "시간 좀 알려 줘", "지금 시간", "시간이 어떻게 돼요?", "혹시 지금 몇 시인지 알 수 있을까요?", "시계 좀 봐 줘", "로봇아, 몇 시니?",
                 "오늘 며칠이야?", "오늘 몇 월 며칠이지?", "오늘이 무슨 요일이야?", "지금 아침이야 저녁이야?", "낮인지 밤인지 모르겠어", "지금 시간 알려 주세요"):
        check(f"지금 시각을 물음: {text}", when.asks_now(text))
    for text in ("약속이 몇 시야?", "몇 시에 약 먹어야 돼?", "몇 시에 깨워 줄 거야?", "내일 무슨 요일이야?", "병원 예약 며칠이야?", "시간 되면 깨워 줘",
                 "한 시간 뒤에 깨워 줘", "7시에 깨워 줘", "오늘 일정 알려 줘", "시간이 얼마나 걸려?", "지금 어디야?", "오전에 깨워 줘", "아침이야", "저녁 약 가져다줘",
                 "몇 시까지 청소해?", "지금 몇 도야?", "됐어", "응", "시간", "알람 몇 시야?", "몇 시에 일정 있어?", ""):
        check(f"지금 시각을 물은 것이 아님: {text}", not when.asks_now(text))
    for h, m, want in [(0, 0, "새벽 12시예요."), (3, 5, "새벽 3시 5분이에요."), (7, 0, "오전 7시예요."), (12, 30, "낮 12시 30분이에요."),
                       (15, 42, "오후 3시 42분이에요."), (19, 0, "저녁 7시예요."), (23, 59, "밤 11시 59분이에요.")]:
        said = when.now_spoken(datetime(2027, 1, 1, h, m))
        check(f"시각 말하기 {h:02}:{m:02}", said == "지금은 1월 1일 금요일, " + want, said)

    fail = "로봇> 멈춤: go_to {'place': 'kitchen'}에서 실패(E_STOP): 이동 중 안전 정지가 걸려 멈췄다(USER_STOP). 사람이 '재개'라고 말할 때까지 움직이지 않는다."
    temp = "거실 22도, 주방 22도예요. 이상 없어요."
    for name, got, want in [
            ("멈춰", speech.safety({"type": "STOP", "reason": "USER_STOP", "latched": True}), "멈췄어요."),
            ("멈춘 작업의 결과", speech.report(fail), ""),
            ("멈춘 채로 명령", speech.report("로봇> 멈춤: 안전 정지 상태라 하지 않았어요. 확인한 뒤 '재개'라고 말해 주세요."), "아직 멈춘 상태예요." + speech.AGAIN),
            ("재개", speech.safety({"type": "RESUME", "resumed": "user"}), "정지를 풀었어요."),
            ("속도 줄임", speech.safety({"type": "CAUTION", "reason": "NEAR_OBSTACLE"}), ""),
            ("이미 말한 온도", speech.report("로봇> 보고: " + temp, [temp]), ""),
            ("말하지 않은 결과", speech.report("로봇> 완료: 주방 도착을 확인했어요.", ["두 시 방향에 상자가 있어요."]), "완료: 주방 도착을 확인했어요."),
            ("되묻기", speech.report("질문: 어디로 갈까요? (거실, 주방)"), "어디로 갈까요?"),
            ("안전 기록", speech.report("[안전] [16:01:36] 현관 부근에서 사용자의 정지 명령을 감지해 정지했어요."), ""),
            ("침대 앞 정지", speech.safety({"type": "STOP", "reason": "OBSTACLE", "what": "침대"}), "침대 앞이라 멈췄어요.")]:
        check(f"소리로 할 말: {name}", got == want, got)

    down = -math.pi / 2                                      # 침실에 서서 침대를 보는 방향
    for name, pose, d, side, want in [
            ("침대를 봄", (0.8, 3.4, down), 0.6, 0.0, "침대"), ("침대를 비스듬히 봄", (1.5, 2.6, math.pi), 0.55, 0.3, "침대"), ("등지고 섬", (0.8, 3.4, -down), 0.6, 0.0, ""),
            ("침대 앞에 놓인 상자", (0.8, 3.9, down), 0.6, 0.0, ""), ("아무것도 없음", (0.8, 3.4, down), math.inf, 0.0, ""), ("위치를 모름", None, 0.6, 0.0, "")]:
        check(f"가구 알아보기: {name}", things.ahead(pose, d, side) == want, things.ahead(pose, d, side))
    for text, want in (("거실 도착을 확인했어요", "거실 도착을 확인했고"), ("컵을 전해 주었어요(손이 빈 것을 확인했어요)", "컵을 전해 주었고(손이 빈 것을 확인했어요)"), ("저녁이에요", "저녁이에요")):
        check(f"이어 말하기: {text}", planner.also(text) == want, planner.also(text))

    up, bed = (1.4, 2.5), None
    cases = [   # 이름, 시각 t에 사람이 서 있는 자리, 대답, 기대하는 보고의 앞부분, 말 수의 최소·최대
        ("바로 일어남", lambda t: up if t > 6 else bed, {}, "완료", (3, 4)),
        ("세 번째에 일어남", lambda t: up if t > 40 else bed, {}, "완료", (5, 6)),
        ("안 일어남", lambda t: bed, {}, "미완료", (7, 7)),
        ("대답만 하고 안 일어남", lambda t: bed, {8: "어 일어났어"}, "미완료", (8, 8)),
        ("잠깐 섰다가 다시 누움", lambda t: up if 5 < t < 9 or t > 50 else bed, {}, "완료", (5, 9)),
        ("5분만 더", lambda t: up if t > 330 else bed, {6: "5분만 더 잘게"}, "완료", (4, 6)),
        ("일정 듣고 다시 누움", lambda t: up if 5 < t < 30 or t > 60 else bed, {}, "완료", (5, 9))]
    for name, who, replies, want, (lo, hi) in cases:
        r = FakeRobot(person=who, replies=replies)
        skills.bind(r)
        out = quiet(planner.execute, "[알람]", planner.wake_order(datetime.now()))
        check(f"깨우기: {name}", out.startswith(want) and lo <= len(r.told) <= hi, f"{len(r.told)}번 말함, {out}\n      {r.told}")
        if name == "안 일어남":
            v = [x[1] for x in r.told[:6]]
            check("점점 크게 말함", v == sorted(v) and v[0] < v[-1] == 100, v)

    quiet(assist.cancel_alarm)
    now = datetime.now()
    quiet(assist.set_alarm, (now + timedelta(hours=1)).isoformat())
    check("먼 알람은 아직", assist.due() is None and not assist.ready_alarms())
    check("알람은 보기만 해서는 없어지지 않음", len(assist.ready_alarms(now + timedelta(minutes=59))) == 1 and len(assist.alarms()) == 1)
    check("출발할 때가 된 알람", assist.due(now + timedelta(minutes=59)) is not None and not assist.alarms())
    quiet(assist.set_alarm, (now - timedelta(minutes=30)).isoformat())
    check("오래 지난 알람은 버림", assist.due() is None and not assist.alarms())

    path = [(x / 20, 0.0) for x in range(41)] + [(2.0, y / 20) for y in range(1, 41)] + [(2 + x / 20, 2.0) for x in range(1, 41)]
    check("꺾는 곳", [c[2] for c in assist.corners(path)] == ["왼쪽", "오른쪽"], assist.corners(path))
    check("시계 방향", [person.clock(a) for a in (0, -0.52, -1.57, 1.57, 3.14)] == ["열두 시", "한 시", "세 시", "아홉 시", "여섯 시"])


    skills.load_places()
    base = {"missing": [], "feasible": True, "reason": ""}
    for name, opt, steps, items, want, xy in [
            ("부른 곳으로 배달", {"replies": {0: "받았어"}}, [("fetch", "none")], ["cup"], "완료", (-2.0, -0.5)),
            ("침실로 배달", {"replies": {0: "고마워"}}, [("fetch", "bedroom")], ["medicine"], "완료", (0.9, 3.2)),
            ("팔이 닿지 않아 다시 섬", {"arm": ["OUT_OF_REACH"], "replies": {0: "받았어"}}, [("fetch", "none")], ["cup"], "완료", (-2.0, -0.5)),
            ("집지 못함", {"arm": ["GRASP_FAILED"]}, [("fetch", "none")], ["cup"], "미완료", (4.2, 0.9)),
            ("아무도 안 가져감", {}, [("fetch", "none")], ["cup"], "미완료", (-2.0, -0.5)),
            ("두 개", {"replies": {0: "받았어", 1: "응"}}, [("fetch", "none")] * 2, ["cup", "remote"], "완료", (-2.0, -0.5)),
            ("팔이 없음", {"arm": None}, [("fetch", "none")], ["cup"], "거부", (-2.0, -0.5))]:
        r = FakeRobot(**opt)
        skills.bind(r)
        out = quiet(planner.execute, "배달", {**base, "steps": steps, "items": items})
        check(f"배달: {name}", out.startswith(want) and math.dist(r.xy, xy) < 0.01, f"{out} {r.xy}")
    check("물건 이름", [fetch.items_in(t) for t in ("약 좀 갖다줘", "리모콘이랑 컵 가져와", "가져와")] == [["medicine"], ["remote", "cup"], []])


INTENTS = [("내일 아침 7시에 깨워 줘", "wake"), ("30분 뒤에 나 좀 깨워", "wake"), ("일곱 시 반에 알람 맞춰 줘", "wake"),
           ("깨워 줘", "wake?"), ("알람 취소해 줘", "cancel_wake"), ("내일 안 깨워도 돼", "cancel_wake"),
           ("오늘 일정 알려 줘", "brief"), ("내일 뭐 해야 돼?", "brief"), ("오늘 약속 있어?", "brief"),
           ("주방까지 안내해 줘", "guide:kitchen"), ("화장실로 안내해 줘", "거절"), ("나를 거실로 데려다줘", "guide:living_room"),
           ("현관까지 앞장서 줘", "guide:entrance"), ("안내해 줘", "guide?"), ("나 따라와", "follow"), ("내 뒤를 따라다녀 줘", "follow"),
           ("주변에 뭐 있는지 알려 줘", "look"), ("앞에 뭐가 있어?", "look"), ("지금 어디야?", "status"),
           ("주방으로 가 줘", "go_to:kitchen"), ("침실로 와 줘", "go_to:bedroom"), ("주방 청소해 줘", "clean:kitchen"),
           ("집 한 바퀴 돌아 줘", "patrol:all"), ("충전하러 가", "dock:dock"), ("컵 집어 줘", "거절"), ("노래 불러 줘", "거절"),
           ("컵 가져다줘", "fetch"), ("침실로 약통 갖다줘", "fetch:bedroom"), ("주방에서 리모컨 좀 가져와", "fetch"), ("물건 하나 가져다줘", "fetch?"),
           ("우산 가져다줘", "거절"), ("컵이랑 리모컨 거실로 가져다줘", "fetch:living_room,fetch:living_room")]


def hearing():
    for text, want in [
            ("주방우로 가 저", ("send", "주방으로 가 줘")), ("두방 거 가지고", ("ask", "주방으로 가 줘")),
            ("지금 몇 시야?", ("send", "지금 몇 시야?")), ("몇 시쯤 됐어?", ("send", "몇 시쯤 됐어?")), ("지금 몇 씨야", ("send", "지금 몇 시야?")),
            ("지금 어디야", ("send", "지금 어디야?")), ("무슨 귀하고", ("again", "")), ("재게", ("send", "재개")), ("그만해", ("send", "그만해")),
            ("7시 반에 깨워 줘", ("send", "7시 반에 깨워 줘")), ("침실로 약통 갖다줘", ("send", "침실로 약통 갖다줘")),
            ("거실 들렀다가 침실로 가 줘", ("send", "거실 들렀다가 침실로 가 줘"))]:
        got = hear.understand(text)
        check(f"{text} -> {got}", got == want, f"(기대 {want})")
    t = np.arange(32000) / 16000
    v = np.sin(2 * np.pi * 200 * t) * (np.sin(4 * np.pi * t) > 0)
    hiss = np.random.default_rng(0).normal(size=len(t)) * 0.03
    for name, a, noise, want in [("좋은 소리", v * 0.2, 0.001, ""), ("작은 소리", v * 0.005, 0.001, "작음"),
                                 ("찌그러진 소리", np.clip(v * 3, -1, 1), 0.001, "찌그러짐"), ("시끄러운 곳", v * 0.05 + hiss, 0.03, "소음")]:
        got = sound_problem(a.astype(np.float32), noise)
        check(f"{name} -> {got or '문제 없음'}", want in got if want else not got)


def intent():
    for text, want in INTENTS:
        o = quiet(order.understand, text)
        s = ",".join(a + ("" if p == "none" else f":{p}") for a, p in o["steps"])
        got = "거절" if not o["feasible"] else s.split(":")[0] + "?" if o["missing"] else s
        check(f"{text} -> {got}", got == want, f"(기대 {want}) {o}")


for part in sys.argv[1:] or ["logic", "hear", "intent"]:
    print(f"== {part}")
    {"logic": logic, "hear": hearing, "intent": intent}[part]()
print("전부 통과" if not bad else f"실패 {len(bad)}개: {bad}")
sys.exit(bool(bad))
