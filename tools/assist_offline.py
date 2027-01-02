"""생활 도움 기능을 ROS 없이 시험한다.  python3 tools/assist_offline.py [logic|hear|daily|intent|bath]
  logic : 시각 읽기, 지금 시각 묻는 말 알아듣기, 깨우기 상황 7가지, 다시 말 거르기 (LLM 없음, 몇 초)
  hear  : 잘못 들은 말 바로잡기, 소리의 문제 찾기 (마이크, LLM 없음, 몇 초)
  daily : 실제로 쓸 때 생기는 일 (약과 물, 급한 말, 놓친 알람, Ollama가 꺼짐. LLM 없음)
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
os.environ["CAPSTONE_LOG_DIR"] = "/tmp/capstone_offline_logs/" + ("_".join(sys.argv[1:]) or "all")      # 여러 벌을 함께 돌려도 기록이 섞이지 않게
os.environ["CAPSTONE_WORLD"] = "house"
os.environ["ROBOT"] = "burger"      # 기본 로봇으로 시험한다. 정하지 않으면 마지막에 켠 시뮬레이션의 로봇을 따른다
from home_robot import agent, assist, care, fetch, hear, order, person, phrases, planner, skills, speech, things, when      # noqa: E402
import command_table                                                     # noqa: E402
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
    for steps, items, want in [
            ([("fetch", "none")], ["remote"], "네, 리모컨 가져다드릴게요."), ([("fetch", "bedroom")] * 2, ["cup", "medicine"], "네, 침실로 컵, 약통 가져다드릴게요."),
            ([("go_to", "living_room"), ("dock", "dock")], [], "네, 거실로 갈게요. 그다음 충전하러 갈게요."), ([("clean", "kitchen")], [], "네, 주방을 청소할게요."),
            ([("patrol", "all")], [], "네, 집을 한 바퀴 돌게요."), ([("guide", "kitchen")], [], ""), ([("look", "none")], [], "")]:
        got = planner.ack({"steps": steps, "items": items})
        check(f"알아들었다는 대답: {got or '(없음)'}", got == want, got)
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
    for name, at, place in (("충전소", (-2.0, -1.5), "dock"), ("침실 앞", (1.6, 4.2), "near")):       # 멀리 있으면 더 일찍 떠난다
        skills.bind(FakeRobot(*at))
        need = assist.lead()
        go = next(s for s in range(600, 0, -1) if assist.ready_alarms(now + timedelta(hours=1, seconds=-s)))
        check(f"떠날 때: {name}에서는 알람 {go}초 전", abs(go - need) <= 1 and (go > 40 if place == "dock" else 12 < go < 40), need)
    check("알람은 보기만 해서는 없어지지 않음", len(assist.ready_alarms(now + timedelta(minutes=59, seconds=55))) == 1 and len(assist.alarms()) == 1)
    check("출발할 때가 된 알람", assist.due(now + timedelta(minutes=59, seconds=55)) is not None and not assist.alarms())
    quiet(assist.set_alarm, (now - timedelta(minutes=30)).isoformat())
    check("오래 지난 알람은 울리지 않고 놓쳤다고 적음", assist.due() is None and not assist.alarms() and len(assist.missed) == 1, assist.missed)

    bedtime()
    path = [(x / 20, 0.0) for x in range(41)] + [(2.0, y / 20) for y in range(1, 41)] + [(2 + x / 20, 2.0) for x in range(1, 41)]
    check("꺾는 곳", [c[2] for c in assist.corners(path)] == ["왼쪽", "오른쪽"], assist.corners(path))
    check("시계 방향", [person.clock(a) for a in (0, -0.52, -1.57, 1.57, 3.14)] == ["열두 시", "한 시", "세 시", "아홉 시", "여섯 시"])


    skills.load_places()
    (assist.log_dir() / "care.json").unlink(missing_ok=True)      # 앞서 돌린 시험에서 약을 드린 기록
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


def bedtime():
    yes = ["잘게", "이제 잘게", "나 잘 거야", "이제 자러 갈게", "나 이제 잘래", "잘 거니까 조용히 해 줘", "한숨 잘게", "낮잠 좀 잘게", "이제 자야겠다", "졸려서 먼저 잔다", "잘 자", "잘 자요.", "눈 좀 붙일게",
           "이제잘게", "자려고 해", "30분만 잘게", "잘 거니까 7시에 깨워 줘", "내일 7시에 깨워 줘 이제 잘게", "나 잘 건데 7시에 깨워 줄래?", "취침할게", "잠자리에 들게"]
    no = ["잘 잤어", "잘 잤어?", "잘했어", "잘 했어", "잘 가", "언제 잘 거야?", "11시에 잘 거야", "이따 잘 거야", "내일 일찍 잘 거야", "안 잘 거야", "아직 안 잘래", "아기가 잘 거야", "잘게 썰어 줘", "남자려고", "자려고 했는데 잠이 안 와",
          "내가 잘 때 청소해", "자고 있어?", "청소 잘 해 줘", "잘 거면 말할게", "7시에 깨워 줘", "침실로 가 줘", "잘 보여?", "이 일 잘 할 거야", "자러 가면 알려 줄게", "잘 들려?"]
    check("자겠다는 말", [t for t in yes if not when.off_to_bed(t)] == [], [t for t in yes if not when.off_to_bed(t)])
    check("자겠다는 말이 아님", [t for t in no if when.off_to_bed(t)] == [], [t for t in no if when.off_to_bed(t)])
    now = datetime(2027, 1, 1, 22, 0)
    for text, want in [("30분만 잘게", 30), ("한 시간만 잘게", 60), ("한 시간 반 정도 잘게", 90), ("20분 낮잠 좀 잘게", 20), ("두 시간 잘 거야", 120)]:
        t = when.parse(text, now)
        check(f"얼마나 잘지: {text}", t == now + timedelta(minutes=want), t)
    dock = (-2.0, -1.5)
    for text, steps, alarms, xy, words in [
            ("이제 잘게", "sleep", 0, dock, "맞춰 둔 알람은 없어요"), ("나 이제 잘 거야, 7시에 깨워 줘", "wake,sleep", 1, dock, "7시에 깨워"), ("한 시간만 잘게", "wake,sleep", 1, dock, "깨워 드릴게요"),
            ("1분만 잘게", "wake,sleep", 1, (-3.5, 1.2), "여기서 기다릴게요"), ("나 잘 거니까 깨워 줘", "wake,sleep?", 0, None, "")]:
        quiet(assist.save_alarms, [])
        o = quiet(order.understand, text)
        got = ",".join(a for a, _ in o["steps"]) + ("?" if o["missing"] else "")
        check(f"잠자리: {text}", got == steps, o)
        if o["missing"]:
            continue
        r = FakeRobot()
        r.xy = (-3.5, 1.2)
        skills.bind(r)
        out = quiet(planner.execute, text, o)
        said = " ".join(x[2] for x in r.told)
        check(f"  -> {out}", out.startswith("완료") and len(assist.alarms()) == alarms and math.dist(r.xy, xy) < 0.01 and words in said and speech.report("로봇> " + out) == "", f"{r.xy} {said}")
    quiet(assist.save_alarms, [])
    quiet(assist.set_alarm, (datetime.now() + timedelta(hours=8)).isoformat())
    r = FakeRobot()
    skills.bind(r)
    out = quiet(planner.execute, "잘게", quiet(order.understand, "잘게"))
    check("잠자리: 미리 맞춘 알람을 알려 줌", "에 깨워 드릴게요" in r.told[0][2] and len(assist.alarms()) == 1, r.told)
    quiet(assist.save_alarms, [])


INTENTS = [("내일 아침 7시에 깨워 줘", "wake"), ("30분 뒤에 나 좀 깨워", "wake"), ("일곱 시 반에 알람 맞춰 줘", "wake"),
           ("깨워 줘", "wake?"), ("알람 취소해 줘", "cancel_wake"), ("내일 안 깨워도 돼", "cancel_wake"),
           ("오늘 일정 알려 줘", "brief"), ("내일 뭐 해야 돼?", "brief"), ("오늘 약속 있어?", "brief"),
           ("주방까지 안내해 줘", "guide:kitchen"), ("화장실로 안내해 줘", "거절"), ("나를 거실로 데려다줘", "guide:living_room"),
           ("현관까지 앞장서 줘", "guide:entrance"), ("안내해 줘", "guide?"), ("나 따라와", "follow"), ("내 뒤를 따라다녀 줘", "follow"),
           ("주변에 뭐 있는지 알려 줘", "look"), ("앞에 뭐가 있어?", "look"), ("지금 어디야?", "status"),
           ("주방으로 가 줘", "go_to:kitchen"), ("침실로 와 줘", "go_to:bedroom"), ("주방 청소해 줘", "clean:kitchen"),
           ("집 한 바퀴 돌아 줘", "patrol:all"), ("충전하러 가", "dock:dock"), ("컵 집어 줘", "거절"), ("노래 불러 줘", "거절"),
           ("침실로 안내해 줘, 이제 잘 거야", "guide:bedroom,sleep"), ("이제 잘 건데 거실 청소해 줘", "clean:living_room,sleep"), ("30분만 잘게, 그때 깨워 줘", "wake,sleep"), ("컵 가져다줘", "fetch"), ("침실로 약통 갖다줘", "fetch:bedroom"), ("주방에서 리모컨 좀 가져와", "fetch"), ("물건 하나 가져다줘", "fetch?"),
           ("우산 가져다줘", "거절"), ("물 좀 줘", "fetch"), ("목말라", "fetch"), ("거실로 물 좀 가져다줘", "fetch:living_room"), ("컵이랑 리모컨 거실로 가져다줘", "fetch:living_room,fetch:living_room")]


def listed_words():
    """config/commands.yaml: Runbook의 표와 같은가, 마이크 문장을 바르게 적었는가, 잘못 적으면 켤 때 알리는가"""
    check("Runbook의 명령 표가 commands.yaml과 같음", command_table.same(), "python3 tools/command_table.py 로 다시 만든다")
    wrong = [(s, hear.understand(s)) for _, s, _ in hear.commands() if hear.understand(s) != ("send", s)]
    check(f"마이크 문장 {len(hear.commands())}개를 그대로 알아들음", not wrong, wrong)
    for bad in ("", "불이야|", "불(이", None, 119):
        try:
            phrases._checked("시험", ["불이야", bad])
            check(f"잘못 적은 낱말 {bad!r}", False, "받아들였다")
        except ValueError as e:
            check(f"잘못 적은 낱말 {bad!r}를 알림", "commands.yaml" in str(e))


def hearing():
    listed_words()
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


BATH = [("화장실로 가 줘", "go_to:bathroom"), ("화장실까지 안내해 줘", "guide:bathroom"), ("욕실 청소해 줘", "clean:bathroom"), ("화장실에 좀 데려다줘", "guide:bathroom"), ("화장실 들렀다가 거실로 가", "go_to:bathroom,go_to:living_room"),
        ("화장실 가고 싶어 안내해 줘", "guide:bathroom"), ("나 화장실 급해", "guide:bathroom"), ("화장실 좀 가야겠어", "guide:bathroom"), ("화장실로 리모컨 갖다줘", "fetch:bathroom"), ("화장실 한번 둘러봐", "patrol:bathroom"), ("베란다로 가 줘", "거절"), ("거실로 가 줘", "go_to:living_room"), ("저기로 가", "go_to?")]


def bath():
    """마당이 있는 집(home)의 화장실. 기본 집에서는 거절한다(INTENTS)"""
    os.environ["CAPSTONE_WORLD"] = "home"
    skills.load_places()
    check("화장실이 있는 집", "bathroom" in skills.PLACES and skills.slippery_at(-1.9, 6.5) == "bathroom" and skills.slippery_at(-1.9, 5.0) is None and "화장실" in skills.rooms())
    for text, want in BATH:
        o = quiet(order.understand, text)
        s = ",".join(a + ("" if p == "none" else f":{p}") for a, p in o["steps"])
        got = "거절" if not o["feasible"] else s.split(":")[0] + "?" if o["missing"] else s
        check(f"{text} -> {got}", got == want, f"(기대 {want}) {o}")
    os.environ["CAPSTONE_WORLD"] = "house"
    skills.load_places()


def daily_use():
    """실제로 쓸 때 생기는 일: 약과 물, 두 번 드시지 않게, 급한 말, 못 가는 곳의 알람, 되풀이하는 알람, Ollama가 꺼졌을 때"""
    log = assist.log_dir() / "care.json"
    for want, lines in {"help": ["도와줘", "살려 줘!", "나 좀 도와주세요", "넘어졌어", "나 넘어져서 못 일어나겠어", "숨을 못 쉬겠어", "숨이 차", "가슴이 너무 아파", "어지러워", "119 불러 줘", "배가 아파", "피가 나", "무릎이 아파요", "화장실에서 미끄러졌어"],
                        "fire": ["불이야", "주방에 불났어", "연기가 나"],
                        "": ["청소 좀 도와줘야 해", "컵 가져다줘", "아프면 말할게", "안 아파", "아파트로 가", "불 꺼 줘", "넘어졌을 때 어떻게 해?", "짐 옮기는 거 도와줘", "이제 괜찮아", "119가 몇 번이야?", "수고했어", "주방으로 가 줘", "배고파", "숨바꼭질 하자"]}.items():
        wrong = [x for x in lines if care.shout(x) != want]
        check(f"급한 말 {want or '아님'} {len(lines)}개", not wrong, wrong)
    log.unlink(missing_ok=True)
    for text, want in [("나 약 먹었나?", "기록은 없어요"), ("약 먹었어", "적어 둘게요"), ("내가 약을 먹었던가", "드셨다고"), ("아직 약 안 먹었어", "안 드신"), ("약 먹었어?", "기록은 없어요"), ("혈압약 방금 먹었어요", "적어 둘게요"),
                       ("알람 몇 시야?", "알람이 없어요"), ("내일 알람 맞춰져 있어?", "알람이 없어요"), ("약속 있어?", None), ("약 가져다줘", None), ("밥 먹었어", None), ("7시에 알람 맞춰 줘", None), ("알람 꺼 줘", None), ("약 먹을 시간이야?", None)]:
        got = care.reply(text)
        check(f"바로 대답: {text} -> {got}", want in got if want and got else want is got, got)
    base = {"missing": [], "feasible": True, "reason": ""}
    dose = lambda: {**base, "steps": [("fetch", "none")], "items": ["medicine"]}      # noqa: E731
    for name, opt, want, words in [
            ("한 번에 둘 다 꺼내 감", {"replies": {0: "둘 다 받았어"}}, "완료", "약통과 물컵을 함께 전해"), ("둘 다 받음", {"replies": {0: "받았어", 1: "고마워"}}, "완료", "약통과 물컵을 함께 전해"), ("물은 됐다고 함", {"replies": {0: "물은 됐어", 1: "받았어"}}, "완료", "약통을 전해 드리고, 물컵은 안 받으셔서"),
            ("약은 이따 드시겠다고 함", {"replies": {0: "받았어", 1: "이따 먹을게"}}, "완료", "물컵은 드렸고, 약통은 안 받으셔서"), ("작업대에 컵이 없음", {"replies": {0: "받았어"}, "arm": ["OK", "NO_ITEM"]}, "완료", "컵은 가져오지 못했어요"),
            ("둘 다 안 받음", {"replies": {0: "필요 없어", 1: "이따 먹을게"}}, "완료", "약통과 물컵을 작업대에 도로"), ("아무도 안 가져감", {}, "미완료", "약통과 물컵을 가져왔지만"), ("약통이 없음", {"arm": ["NO_ITEM"]}, "미완료", "작업대에 약통이 없어요")]:
        log.unlink(missing_ok=True)
        r = FakeRobot(hand=True, person=lambda t: (-1.5, -0.5), **opt)
        skills.bind(r)
        out = quiet(planner.execute, "약", dose())
        trips = sum(math.dist(p, (4.2, 0.9)) < 0.3 for p in r.trace)
        check(f"약과 물: {name} -> {out}", out.startswith(want) and words in out and not r.tray and not r.deck and (trips == 1 or "도로" in out), (r.told, r.trace, r.tray, r.deck))
    log.unlink(missing_ok=True)
    r = FakeRobot(hand=True, person=lambda t: (-1.5, -0.5), replies={0: "받았어", 1: "받았어", 2: "받았어"})
    skills.bind(r)
    out = quiet(planner.execute, "약이랑 리모컨이랑 컵", {**base, "steps": [("fetch", "none")] * 3, "items": ["medicine", "remote", "cup"]})
    check(f"셋을 시키면 두 번에 -> {r.told[0][2]} {out}", "약통과 물컵을 같이, 리모컨" in r.told[0][2] and out.startswith("완료") and sum(math.dist(p, (4.2, 0.9)) < 0.3 for p in r.trace) == 2, (r.told, r.trace))
    for ans, want in ((["아니"], "하지 않음"), (["응 또 줘"], "완료"), ([], "하지 않음")):
        log.unlink(missing_ok=True)
        care.write("given", "medicine")
        r = FakeRobot(hand=True, person=lambda t: (-1.5, -0.5), answers=list(ans), replies={0: "받았어", 1: "받았어"})
        skills.bind(r)
        out = quiet(planner.execute, "약", dose())
        check(f"약을 또 달라고 함, {ans} -> {out}", out.startswith(want), r.told)
    r = FakeRobot(hand=True, person=lambda t: (-1.5, -0.5), replies={0: "받았어"})
    skills.bind(r)
    out = quiet(planner.execute, "약이랑 컵", {**base, "steps": [("fetch", "none")] * 2, "items": ["medicine", "cup"]})
    check(f"약은 빼고 컵만 -> {out}", out.startswith("완료") and "컵을 전해" in out and "약통을 전해" not in out and "이미 가져다드렸어요" in out, r.told)
    log.unlink(missing_ok=True)
    far = lambda t: (-3.2, 3.6)      # noqa: E731
    r = FakeRobot(-2.0, -1.5, hand=True, person=lambda t: (-3.4, 1.2))
    skills.bind(r)
    out = quiet(planner.execute, "거실로 와 줘", {**base, "steps": [("go_to", "living_room")]})
    check(f"가려는 자리에 사람이 서 있으면 그 앞에 섬 -> {out}", out.startswith("완료") and 0.8 < math.dist(r.xy, (-3.4, 1.2)) < 1.0, r.xy)
    r = FakeRobot(-2.0, -1.5, hand=True, person=far, replies={0: "받았어"})
    skills.bind(r)
    out = quiet(planner.execute, "컵", {**base, "steps": [("fetch", "none")], "items": ["cup"]})
    check("충전소에서 불려도 사람에게 가져감", out.startswith("완료") and math.dist(r.xy, far(0)) < 1.3, (out, r.xy))
    r = FakeRobot(-2.0, -1.5, hand=True, answers=["침실에 있어"], replies={0: "받았어"})
    skills.bind(r)
    out = quiet(planner.execute, "컵", {**base, "steps": [("fetch", "none")], "items": ["cup"]})
    check("안 보이면 어디로 가져갈지 여쭘", out.startswith("완료") and math.dist(r.xy, (0.9, 3.2)) < 0.01, (out, r.xy))
    r = FakeRobot(hand=True, person=lambda t: (-1.5, -0.5), replies={40: "침실에 있어", 70: "받았어"})
    skills.bind(r)
    out = quiet(planner.execute, "컵", {**base, "steps": [("fetch", "none")], "items": ["cup"]})
    check("가져왔는데 다른 방에 계시면 그리로", out.startswith("완료") and math.dist(r.xy, (0.9, 3.2)) < 0.01, (out, r.xy, r.told))

    for name, opt, want in [("괜찮다고 함", {"person": far, "replies": {1: "응 이제 괜찮아"}}, "완료"), ("대답이 없음", {"person": far}, "미완료"), ("안 괜찮다고 함", {"person": far, "replies": {1: "아니 너무 아파"}}, "미완료"),
                            ("어디 계신지 모름: 방 이름을 들음", {"replies": {1: "침실", 20: "괜찮아"}}, "완료"), ("아무도 못 찾음", {}, "미완료")]:
        r = FakeRobot(-2.0, -1.5, hand=True, **opt)
        skills.bind(r)
        out = quiet(planner.execute, "[도움]", planner.help_order("넘어졌어"))
        check(f"급할 때: {name} -> {out}", out.startswith(want) and r.told[0][1] == 100 and any("119" in x[2] for x in r.told) and any("119 신고 화면" in x[2] for x in r.told) == (want == "미완료"), r.told)
    r = FakeRobot(person=far)
    r.state = {"level": "STOP", "reason": "USER_STOP", "latched": True}
    skills.bind(r)
    quiet(planner.execute, "[도움]", planner.help_order("넘어졌어"))
    check("멈춘 상태에서도 말로는 도움", any("재개라고 말하면" in x[2] for x in r.told) and r.xy == [-2.0, -0.5], r.told)
    r.told.clear()
    out = quiet(planner.execute, "[알람]", planner.wake_order(datetime.now()))
    check(f"멈춘 상태에서도 알람은 울림 -> {out}", len(r.told) == 4 and "일어나실 시간" in r.told[0][2], r.told)
    r = FakeRobot(fail=["bedroom", "bedroom"], replies={0: "일어났어"})
    skills.bind(r)
    out = quiet(planner.execute, "[알람]", planner.wake_order(datetime.now()))
    check(f"침실에 못 가면 제자리에서 깨움 -> {out}", "제자리에서" in out and "대답을 들었어요" in out, r.told)

    quiet(assist.cancel_alarm)
    for text, want in [("매일 7시에 깨워 줘", "월화수목금토일"), ("평일 아침 6시 반에 깨워 줘", "월화수목금"), ("월요일 수요일마다 8시에 깨워 줘", "월수"), ("주말에는 9시에 깨워 줘", "토일"), ("내일 7시에 깨워 줘", ""), ("월요일 7시에 깨워 줘", "")]:
        check(f"되풀이: {text}", when.every(text) == want, when.every(text))
    now = datetime.now()
    out = quiet(assist.set_alarm, now.replace(second=0, microsecond=0).isoformat(), "월화수목금토일")
    first = assist.alarms()[0]
    woke = assist.due(first - timedelta(seconds=5))
    check(f"매일 알람은 울린 뒤 다음 날 것이 생김: {out}", woke == first and assist.alarms() == [first + timedelta(days=1)], assist.alarms())
    quiet(assist.cancel_alarm)
    check("취소하면 되풀이도 없어짐", not assist.alarms() and not assist.daily())

    real, agent.PATIENCE = os.environ.get("OLLAMA_HOST"), 3
    os.environ["OLLAMA_HOST"] = "127.0.0.1:9"
    for text, want in [("주방으로 가 줘", "go_to:kitchen"), ("침실까지 안내해 줘", "guide:bedroom"), ("리모컨 가져다줘", "fetch"), ("집 한 바퀴 돌아 줘", "patrol:all"), ("7시에 깨워 줘", "wake"), ("알람 꺼 줘", "cancel_wake"),
                       ("오늘 일정 알려 줘", "brief"), ("충전하러 가", "dock:dock"), ("노래 불러 줘", "거절"), ("우산 가져다줘", "거절")]:
        o = quiet(order.understand, text)
        s = ",".join(a + ("" if p == "none" else f":{p}") for a, p in o["steps"])
        check(f"Ollama가 꺼졌을 때: {text} -> {s} {o['reason']}", ("거절" if not o["feasible"] else s) == want, o)
    r = FakeRobot(fail=["kitchen"])
    skills.bind(r)
    out = quiet(planner.work, "주방으로 가 줘")
    check(f"Ollama가 꺼진 채 길이 막힘 -> {out}", out.startswith("미완료"), out)
    os.environ.pop("OLLAMA_HOST")
    if real:
        os.environ["OLLAMA_HOST"] = real
    log.unlink(missing_ok=True)


for part in sys.argv[1:] or ["logic", "hear", "daily", "intent", "bath"]:
    print(f"== {part}")
    {"logic": logic, "hear": hearing, "intent": intent, "bath": bath, "daily": daily_use}[part]()
print("전부 통과" if not bad else f"실패 {len(bad)}개: {bad}")
sys.exit(bool(bad))
