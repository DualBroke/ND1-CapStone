"""물건 배달 스킬: 주방 작업대로 가서 팔이 물건을 쟁반에 싣고, 부른 사람에게 가져간다.
사람형 로봇은 몸에 팔이 있다(arm_state()의 hand가 True). 직접 집어 손에 들고 가서 사람 앞에 내민다.
약과 물은 한 번에 가져간다: 뚜껑이 있는 약통은 팔 옆의 받침(deck)에 올리고, 쏟아지면 안 되는 물컵은 손에 똑바로 든다.

skills.py와 같은 약속: 결과는 "성공: ..." 또는 "실패(코드): ...". 실었는지, 받아 갔는지는 쟁반의 실제 상태로 판정한다.
robot에 더 필요한 것 (agent_node.RosRobot, fake_robot.FakeRobot)
  arm_state() -> {"tray": 쟁반(손)의 물건 이름 또는 "", "deck": 받침에 올린 물건(사람형만)} 또는 None(팔이 없음)
  arm(cmd, item, timeout) -> (code, detail)   cmd: load 싣기, take 사람이 가져감 (손이 있으면 stash 받침에 올리기, lift 받침의 것을 다시 들기, offer 내밀기, stow 접기, place 제자리에 놓기도). code: OK 또는 오류 코드
"""
import math
import re

from . import care, skills
from .arm_items import KO
from .hear import ro
from .phrases import words
from .when import spoken

WAIT = 60.0           # 물건을 가져가기를 기다리는 시간 [초]
WORDS = [(k, words(k)) for k in ("cup", "medicine", "remote")]      # config/commands.yaml
SMALL = (r"물건|뭐|뭘|아무|나한테|저한테|나에게|저에게|나|저|좀|지금|빨리|하나|것|거|를|을|으로|로|에서|에|까지|한테|이랑|랑|하고"
         r"|거실|주방|부엌|침실|안방|방|현관|입구|충전소|가져와|가져다|가져|갖다|갖고|와|다|주세요|줄래|줘|줄|수|있어|할|래|요|[\s?!.,~]")


def items_in(text):
    """말에 나온 물건 [cup, ...] (나온 순서). 이름은 LLM이 아니라 코드가 찾는다."""
    found = [(m.start(), k) for k, w in WORDS if (m := re.search(w, text))]
    return [k for _, k in sorted(found)]


def other_thing(text):
    """물건 이름을 말했는데 목록에 없는 것인가 (아예 말하지 않았으면 '')"""
    return re.sub(SMALL, "", text)


def put_back() -> str:
    """손과 받침에 남아 있는 물건을 작업대 제자리에 돌려놓는다. 남은 것이 없으면 ''"""
    r = skills.robot
    st = r.arm_state()
    if st and st.get("hand") and not st["tray"] and st.get("deck"):
        code, detail = r.arm("lift", st["deck"], 40.0)
        if code != "OK":
            return f"실패({code}): 받침에 올려 둔 {KO[st['deck']]}을 들지 못했어요({detail})."
        st = r.arm_state()
    if not st or not st.get("hand") or not st["tray"]:
        return ""
    if (got := skills.go_to("extinguisher" if st["tray"] == "extinguisher" else "counter")).startswith("실패"):
        return got
    code, detail = r.arm("place", st["tray"], 60.0)
    return put_back() if code == "OK" else f"실패({code}): 들고 있던 {KO[st['tray']]}을 내려놓지 못했어요({detail})."


def load_item(item: str) -> str:
    """주방 작업대에서 물건을 집는다(사람형) 또는 작업대의 로봇 팔이 쟁반에 싣는다. 로봇이 작업대 앞(counter)에 있어야 한다."""
    if blocked := skills.stopped():
        return blocked
    r, name, detail = skills.robot, KO[item], ""
    st = r.arm_state()
    if st is None:
        return "실패(NO_ARM): 로봇 팔이 켜져 있지 않아요."
    hand = st.get("hand")
    if st["tray"] == item:
        return f"성공: {name}이 이미 {'손' if hand else '쟁반'}에 있어요."
    if item == st.get("deck") and not st["tray"] and r.arm("lift", item, 40.0)[0] == "OK":
        return f"성공: 받침에 있던 {name}을 들었어요."
    if st["tray"] and hand and (fail := put_back()):
        return fail
    st = r.arm_state()
    if st["tray"]:
        return f"실패(TRAY_FULL): 쟁반에 {KO[st['tray']]}이 있어 더 실을 수 없어요. 먼저 가져가야 해요."
    for k in range(3 if hand else 2):
        code, detail = r.arm("load", item, 90.0)
        if code == "OK":
            return f"성공: {name}을 집어 들었어요." if hand else f"성공: {name}을 쟁반에 실었어요."
        if blocked := skills.stopped():
            return blocked
        if hand and k < 2 and restand(code, detail):
            continue
        if code in ("OUT_OF_REACH", "TRAY_MOVED", "COLLISION") and k == 0:      # 로봇이 팔에서 멀게 섰거나 비스듬하다: 다시 맞춰 선다
            if (back := skills.go_to("counter")).startswith("실패"):
                return back
            continue
        break
    was = care.recent(item, 24, ("given",)) if code == "NO_ITEM" else None
    why = {"NO_ITEM": f"작업대에 {name}이 없어요" + (f". {spoken(was[0])}에 가져다드렸으니 근처를 찾아봐 주세요" if was else ""), "GRASP_FAILED": f"{name}을 집지 못했어요", "PLACE_FAILED": f"{name}을 옮기다가 떨어뜨렸어요" if hand else f"{name}을 쟁반에 제대로 놓지 못했어요",
           "OUT_OF_REACH": f"팔이 {name}에 닿지 않아요" if hand else "팔이 쟁반에 닿지 않아요", "COLLISION": f"팔이 다른 것({str(detail).split(',')[0]})에 닿아 멈췄어요", "NO_ARM": "로봇 팔이 답하지 않아요",
           "TRAY_MOVED": "싣는 동안 로봇이 움직여 팔을 멈췄어요"}.get(code, detail)
    return f"실패({code}): {why}."


def together():
    """약과 물을 한 번에 가져갈 수 있는가: 받침이 있는 로봇이고, 컵에 늘 물이 담겨 있고, 조금 전에 물을 드리지 않았다"""
    st = skills.robot.arm_state() or {}
    return bool(st.get("hand") and "deck" in st and care.conf()["water"]["cup"] and not care.recent("cup", 0.5, ("given",)))


def load_both() -> str:
    """약통을 집어 받침에 올리고 물컵을 손에 든다. 컵이 없으면 약통만 가져간다. 로봇이 작업대 앞(counter)에 있어야 한다."""
    r = skills.robot
    if (r.arm_state() or {}).get("deck") != "medicine":
        if (got := load_item("medicine")).startswith("실패"):
            return got
        for k in range(3):
            code, detail = r.arm("stash", "medicine", 60.0)
            if code == "OK" or k == 2 or not restand(code, detail):
                break
        if blocked := skills.stopped():
            return blocked
        if code != "OK" and not r.arm_state()["tray"]:
            return "실패(PLACE_FAILED): 약통을 받침에 올리다가 떨어뜨렸어요."
        if code != "OK":
            return "성공: 약통을 받침에 올리지 못해서 손에 들었어요. 물컵은 못 들었어요."
    got = load_item("cup")
    if got.startswith("실패") and not skills.stopped():
        return "성공: 약통만 실었어요. " + got.split("): ", 1)[-1]
    return got if got.startswith("실패") else "성공: 약통은 받침에 올리고 물컵은 손에 들었어요."


def restand(code, detail):
    """너무 바짝 섰거나 멀리 섰으면 팔이 알려 준 만큼(shift) 앞이나 뒤로 옮겨 선다. 다시 찾아가면 도착 오차 때문에 비슷한 자리에 또 선다"""
    m = re.search(r"shift=([+-][0-9.]+)", str(detail))
    if code not in ("COLLISION", "OUT_OF_REACH") or not m:
        return False
    d = max(-0.25, min(0.25, float(m[1])))
    if d > 0.03:
        skills.robot.creep(d)
    elif d < -0.03:
        skills.robot.back_off(-d)
    return True


def step_up(who):
    """who에게서 0.85 m 떨어진 곳까지 간다. (갔는가, code, detail, 제한 시간)"""
    r = skills.robot
    me = r.pose()[:2]
    route = r.path(me, who) or [me, who]
    to = next((q for q in reversed(route) if math.dist(q, who) > 0.85), me)
    limit = skills.travel(me, to) / skills.SPEED + 20
    code, detail = r.navigate(*to, math.atan2(who[1] - to[1], who[0] - to[0]), limit)
    return code == "SUCCEEDED" or code == "TIMEOUT" and math.dist(r.pose()[:2], to) < skills.ARRIVE, code, detail, limit


def bring(place: str) -> str:
    """물건을 들고 place에 있는 사람 앞으로 간다. 사람을 본 적이 있으면 그 사람에게서 0.85 m 떨어진 곳에 선다."""
    r, p = skills.robot, skills.target(place)
    who = r.person_at()
    if p is None or who is None or place != "start" and math.dist(who, (p["x"], p["y"])) > 2.0:      # "가져다줘"는 부른 자리가 아니라 그 사람에게 간다
        got = skills.go_to(place)
    else:
        there, code, detail, limit = step_up(who)
        if there:
            return "성공: 부르신 분 앞에 도착했어요."
        got = skills.nav_failure(code, detail, place, limit)
    if any(c in got for c in ("(OBSTACLE_STOP)", "(PERSON_BLOCKS)")) and any(q[2] and math.dist(q[:2], r.pose()[:2]) < 1.3 for q in r.people()):
        return "성공: 길 앞에서 사람을 만났어요."        # 마중 나온 사람 앞에서 멈춘 것이다
    return got


def hand_both(asked: str = "") -> str:
    """물컵을 먼저 건네고, 받침의 약통을 들어 건넨다. asked: 물컵도 시키신 것이면 yes (없을 때 못 한 일로 알린다)"""
    r, st = skills.robot, skills.robot.arm_state() or {}
    cup = st.get("tray") == "cup"
    if cup and not st.get("deck"):
        return "실패(DROPPED): 도착했지만 받침에 약통이 없어요."
    if cup:
        got = hand_over("cup", "약통과 물컵을 가져왔어요. 먼저 물컵을 드릴게요.", False)
        if got.startswith("실패"):
            return got
        water = not care.recent("cup", 0.1, ("given",))      # 물은 안 받으셨다: 손에 그대로 있으니 약통은 받침에서 꺼내시게 한다
        if water:
            r.arm("stow", "cup", 15.0)
        if not r.arm_state().get("deck"):
            r.tell("네, 필요하면 또 불러 주세요.")
            return "성공: 약통과 물컵을 함께 전해 드렸어요(손이 빈 것을 확인했어요)."
    if (st := r.arm_state())["tray"] == "" and st.get("deck"):
        r.tell("약통도 드릴게요. 잠깐만요.")
        code, detail = r.arm("lift", "medicine", 40.0)
        if code != "OK":
            if blocked := skills.stopped():
                return blocked
    end = hand_over("medicine", "" if not cup else "약통이에요.")
    if end.startswith("실패"):
        return end.replace("): ", "): 물컵은 드렸어요. ", 1) if cup and not water else end
    if "안 받으셔서" in end:
        return end if not cup else "성공: 물컵은 드렸고, 약통은 안 받으셔서 작업대에 도로 갖다 놓았어요." if not water else "성공: 안 받으셔서 약통과 물컵을 작업대에 도로 갖다 놓았어요."
    if not cup:
        no = "컵은 가져오지 못했어요. 작업대에 컵이 있는지 봐 주세요."
        if asked:
            return f"실패(NO_ITEM): 약통은 전해 드렸는데 {no}"
        r.tell("물컵도 가져오려고 했는데, " + no)
        return f"성공: 약통을 전해 드렸어요. {no}"
    if water:
        fail = put_back()
        return fail or "성공: 약통을 전해 드리고, 물컵은 안 받으셔서 작업대에 도로 갖다 놓았어요."
    return "성공: 약통과 물컵을 함께 전해 드렸어요(손이 빈 것을 확인했어요)."


@skills.listening
def hand_over(item: str, line: str = "", last: bool = True) -> str:
    """가져온 물건을 사람이 가져갈 때까지 기다린다. 손이 있으면 사람 쪽으로 돌아 내민다. line: 가져왔다는 말 대신 할 말, last: 이것으로 끝인가"""
    r, name = skills.robot, KO[item]
    below = bool((st := r.arm_state()) and item == st.get("deck"))      # 손에 들지 못해 받침에 있다: 꺼내 가시게 한다
    if st is None or st["tray"] != item and not below:
        return f"실패(DROPPED): 도착했지만 {'손' if st and st.get('hand') else '쟁반'}에 {name}이 없어요."
    hand = st.get("hand")
    if hand:
        who = [p for p in r.people() if p[2] and math.dist(p[:2], r.pose()[:2]) < 2.5]
        if who:
            near = min(who, key=lambda p: math.dist(p[:2], r.pose()[:2]))[:2]
            r.face(*near)
            seen = r.person_at()                 # 떠날 때 못 본 사람이 부른 자리 옆에 있다: 손이 닿게 한 걸음 다가간다
            if seen and math.dist(seen, near) < 0.5 and math.dist(seen, r.pose()[:2]) > 1.1:
                step_up(seen)
                if blocked := skills.stopped():
                    return blocked
        if not below:
            r.arm("offer", item, 15.0)
    where = "제 팔 옆 받침에서" if below else "제 손에서" if hand else "쟁반에서"
    dry = " 컵에 물은 없어요." if item == "cup" and not care.conf()["water"]["cup"] else ""
    r.tell(f"{line or name + '을 가져왔어요.'}{dry} {where} 가져가시고, 받았어라고 말해 주세요.", ask=True, wait=True)
    end, again, moved = r.now() + WAIT, r.now() + WAIT / 2, False
    while r.now() < end and r.wait_scan():
        if blocked := skills.stopped():
            return blocked
        heard = r.hear() or ""
        if re.search(r"받았|가져갔|고마|감사|^(응|네|어)\b", heard):
            r.arm("take", item, 15.0 if hand else 5.0)           # 시뮬레이션에는 물건을 집을 손이 없어서, 이 말이 가져가는 동작을 대신한다
            if not last and re.search("둘 ?다|약통?도|모두", heard):      # 물컵을 드리는데 받침의 약통까지 꺼내 가셨다
                r.arm("take", "medicine", 15.0)
                care.write("given", "medicine")
        elif re.search(r"필요 ?없|됐어|괜찮|안 ?(먹|마|받|쓸)|이따|나중|도로|다시 ?갖다 ?놔", heard):
            r.tell("네, 도로 갖다 놓을게요." if hand else "네, 쟁반에 둘게요.")
            if hand and last and (fail := put_back()):
                return fail
            return f"성공: 안 받으셔서 {name}을 {'작업대에 도로 갖다 놓았어요' if hand else '쟁반에 두었어요'}."
        elif hand and not moved and (place := care.place_in(heard)):      # "나 침실에 있어"
            moved = True
            r.arm("stow", item, 15.0)
            r.tell(f"네, {skills.ko(place)}{ro(skills.ko(place))} 갈게요.")
            if (got := skills.go_to(place)).startswith("실패"):
                return got
            return hand_over(item, line, last)
        elif heard:
            r.later(heard)                       # 다른 부탁이다: 이것을 전해 준 뒤에 한다
        if item not in ((now := r.arm_state())["tray"], now.get("deck")):
            care.write("given", item)
            if last:
                r.tell("네, 필요하면 또 불러 주세요.")
            return f"성공: {name}을 전해 주었어요({'손' if hand else '쟁반'}이 빈 것을 확인했어요)."
        if r.now() > again:                      # 못 들었거나 자리를 비웠을 수 있다
            again = math.inf
            r.tell(f"{name} 여기 있어요. {where} 가져가세요.{' 다른 방에 계시면 방 이름을 말해 주세요.' if hand else ''}", volume=90, ask=True, wait=True)
    if hand:
        r.arm("stow", item, 15.0)
        if not put_back():
            what = name if last else "약통과 물컵"
            return f"실패(NOT_TAKEN): {what}을 가져왔지만 {WAIT:.0f}초 동안 아무도 가져가지 않아 작업대에 도로 갖다 놓았어요."
    return f"실패(NOT_TAKEN): {name}을 가져왔지만 {WAIT:.0f}초 동안 아무도 가져가지 않았어요. {name}은 {'제가 들고' if hand else '쟁반에 그대로'} 있어요."


def received() -> str:
    """로봇이 들고 있던 물건을 나중에 가져갔다는 말을 들었을 때. 들고 있는 것이 없으면 대답만 한다."""
    r = skills.robot
    st = r.arm_state() or {}
    for item in filter(None, (st.get("tray"), st.get("deck"))):
        r.arm("take", item, 15.0)
        if item in KO:
            care.write("given", item)
    r.tell("네, 필요하면 또 불러 주세요.")
    return "성공: 네, 필요하면 또 불러 주세요."
