"""물건 배달 스킬: 주방 작업대로 가서 팔이 물건을 쟁반에 싣고, 부른 사람에게 가져간다.

skills.py와 같은 약속: 결과는 "성공: ..." 또는 "실패(코드): ...". 실었는지, 받아 갔는지는 쟁반의 실제 상태로 판정한다.
robot에 더 필요한 것 (agent_node.RosRobot, fake_robot.FakeRobot)
  arm_state() -> {"tray": 쟁반의 물건 이름 또는 ""} 또는 None(팔이 없음)
  arm(cmd, item, timeout) -> (code, detail)   cmd: load 싣기, take 사람이 가져감. code: OK 또는 오류 코드
"""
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


def load_item(item: str) -> str:
    """주방 작업대의 로봇 팔이 물건을 로봇의 쟁반에 싣는다. 로봇이 작업대 앞(counter)에 있어야 한다."""
    if blocked := skills.stopped():
        return blocked
    r, name, detail = skills.robot, KO[item], ""
    st = r.arm_state()
    if st is None:
        return "실패(NO_ARM): 주방 작업대의 로봇 팔이 켜져 있지 않다."
    if st["tray"] == item:
        return f"성공: {name}이 이미 쟁반에 있다."
    if st["tray"]:
        return f"실패(TRAY_FULL): 쟁반에 {KO[st['tray']]}이 있어 더 실을 수 없다. 먼저 가져가야 한다."
    for k in range(2):
        code, detail = r.arm("load", item, 90.0)
        if code == "OK":
            return f"성공: {name}을 쟁반에 실었다."
        if blocked := skills.stopped():
            return blocked
        if code in ("OUT_OF_REACH", "TRAY_MOVED") and k == 0:      # 로봇이 팔에서 멀게 섰다: 다시 맞춰 선다
            if (back := skills.go_to("counter")).startswith("실패"):
                return back
            continue
        break
    why = {"NO_ITEM": f"작업대에 {name}이 없다", "GRASP_FAILED": f"{name}을 집지 못했다", "PLACE_FAILED": f"{name}을 쟁반에 제대로 놓지 못했다",
           "OUT_OF_REACH": "팔이 쟁반에 닿지 않는다", "COLLISION": f"팔이 다른 것({detail})에 닿아 멈췄다", "NO_ARM": "로봇 팔이 답하지 않는다",
           "TRAY_MOVED": "싣는 동안 로봇이 움직여 팔을 멈췄다"}.get(code, detail)
    return f"실패({code}): {why}. 사용자에게 알린다."


def hand_over(item: str) -> str:
    """가져온 물건을 사람이 쟁반에서 가져갈 때까지 기다린다."""
    r, name = skills.robot, KO[item]
    if (st := r.arm_state()) is None or st["tray"] != item:
        return f"실패(DROPPED): 도착했지만 쟁반에 {name}이 없다."
    r.tell(f"{name}을 가져왔어요. 쟁반에서 가져가시고, 받았어라고 말해 주세요.", ask=True, wait=True)
    end = r.now() + WAIT
    while r.now() < end and r.wait_scan():
        if blocked := skills.stopped():
            return blocked
        if (heard := r.hear()) and re.search(r"받았|가져갔|고마|감사|^(응|네|어)\b", heard):
            r.arm("take", item, 5.0)           # 시뮬레이션에는 물건을 집을 손이 없어서, 이 말이 가져가는 동작을 대신한다
        if not r.arm_state()["tray"]:
            r.tell("네, 필요하면 또 불러 주세요.")
            return f"성공: {name}을 전해 주었다(쟁반이 빈 것을 확인했다)."
    return f"실패(NOT_TAKEN): {name}을 가져왔지만 {WAIT:.0f}초 동안 아무도 가져가지 않았다. {name}은 쟁반에 그대로 있다."
