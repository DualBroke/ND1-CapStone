"""물건 배달 스킬: 주방 작업대로 가서 팔이 물건을 쟁반에 싣고, 부른 사람에게 가져간다.
사람형 로봇은 몸에 팔이 있다(arm_state()의 hand가 True). 직접 집어 손에 들고 가서 사람 앞에 내민다.

skills.py와 같은 약속: 결과는 "성공: ..." 또는 "실패(코드): ...". 실었는지, 받아 갔는지는 쟁반의 실제 상태로 판정한다.
robot에 더 필요한 것 (agent_node.RosRobot, fake_robot.FakeRobot)
  arm_state() -> {"tray": 쟁반의 물건 이름 또는 ""} 또는 None(팔이 없음)
  arm(cmd, item, timeout) -> (code, detail)   cmd: load 싣기, take 사람이 가져감 (손이 있으면 offer 내밀기, stow 접기, place 제자리에 놓기도). code: OK 또는 오류 코드
"""
import math
import re

from . import skills
from .arm_items import KO

WAIT = 60.0           # 물건을 가져가기를 기다리는 시간 [초]
WORDS = [("cup", r"컵|머그|물잔"), ("medicine", r"약통|약병|약"), ("remote", r"리모[컨콘]")]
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
    """손에 남아 있는 물건을 작업대 제자리에 돌려놓는다. 손이 비면 ''"""
    r = skills.robot
    st = r.arm_state()
    if not st or not st.get("hand") or not st["tray"]:
        return ""
    if (got := skills.go_to("extinguisher" if st["tray"] == "extinguisher" else "counter")).startswith("실패"):
        return got
    code, detail = r.arm("place", st["tray"], 60.0)
    return "" if code == "OK" else f"실패({code}): 들고 있던 {KO[st['tray']]}을 내려놓지 못했어요({detail})."


def load_item(item: str) -> str:
    """주방 작업대에서 물건을 집는다(사람형) 또는 작업대의 로봇 팔이 쟁반에 싣는다. 로봇이 작업대 앞(counter)에 있어야 한다."""
    if blocked := skills.stopped():
        return blocked
    r, name, detail = skills.robot, KO[item], ""
    st = r.arm_state()
    if st is None:
        return "실패(NO_ARM): 로봇 팔이 켜져 있지 않다."
    hand = st.get("hand")
    if st["tray"] == item:
        return f"성공: {name}이 이미 {'손' if hand else '쟁반'}에 있어요."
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
    why = {"NO_ITEM": f"작업대에 {name}이 없어요", "GRASP_FAILED": f"{name}을 집지 못했어요", "PLACE_FAILED": f"{name}을 옮기다가 떨어뜨렸어요" if hand else f"{name}을 쟁반에 제대로 놓지 못했어요",
           "OUT_OF_REACH": f"팔이 {name}에 닿지 않아요" if hand else "팔이 쟁반에 닿지 않아요", "COLLISION": f"팔이 다른 것({str(detail).split(',')[0]})에 닿아 멈췄어요", "NO_ARM": "로봇 팔이 답하지 않아요",
           "TRAY_MOVED": "싣는 동안 로봇이 움직여 팔을 멈췄어요"}.get(code, detail)
    return f"실패({code}): {why}."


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
    if p is None or who is None or math.dist(who, (p["x"], p["y"])) > 2.0:
        got = skills.go_to(place)
    else:
        there, code, detail, limit = step_up(who)
        if there:
            return "성공: 부르신 분 앞에 도착했어요."
        got = skills.nav_failure(code, detail, place, limit)
    if any(c in got for c in ("(OBSTACLE_STOP)", "(PERSON_BLOCKS)")) and any(q[2] and math.dist(q[:2], r.pose()[:2]) < 1.3 for q in r.people()):
        return "성공: 길 앞에서 사람을 만났어요."        # 마중 나온 사람 앞에서 멈춘 것이다
    return got


def hand_over(item: str) -> str:
    """가져온 물건을 사람이 가져갈 때까지 기다린다. 손이 있으면 사람 쪽으로 돌아 내민다."""
    r, name = skills.robot, KO[item]
    if (st := r.arm_state()) is None or st["tray"] != item:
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
        r.arm("offer", item, 15.0)
    r.tell(f"{name}을 가져왔어요. {'제 손에서' if hand else '쟁반에서'} 가져가시고, 받았어라고 말해 주세요.", ask=True, wait=True)
    end = r.now() + WAIT
    while r.now() < end and r.wait_scan():
        if blocked := skills.stopped():
            return blocked
        if (heard := r.hear()) and re.search(r"받았|가져갔|고마|감사|^(응|네|어)\b", heard):
            r.arm("take", item, 15.0 if hand else 5.0)           # 시뮬레이션에는 물건을 집을 손이 없어서, 이 말이 가져가는 동작을 대신한다
        if not r.arm_state()["tray"]:
            r.tell("네, 필요하면 또 불러 주세요.")
            return f"성공: {name}을 전해 주었어요({'손' if hand else '쟁반'}이 빈 것을 확인했다)."
    if hand:
        r.arm("stow", item, 15.0)
    return f"실패(NOT_TAKEN): {name}을 가져왔지만 {WAIT:.0f}초 동안 아무도 가져가지 않았어요. {name}은 {'제가 들고' if hand else '쟁반에 그대로'} 있어요."
