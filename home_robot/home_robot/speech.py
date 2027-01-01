"""소리로 무엇을 말할지 정한다. 화면과 기록에는 자세히 남기고, 소리는 짧게 한 번만 말한다. ROS 없이 시험할 수 있다.

  safety({"type": "STOP", "reason": "USER_STOP", ...}) -> "멈췄어요."
  report("로봇> 완료: 주방 도착을 확인했어요.", said=[])  -> "완료: 주방 도착을 확인했어요."
"""
import re

AGAIN = " 다시 움직이려면 재개라고 말해 주세요."
STOPS = {"USER_STOP": "멈췄어요.", "E_STOP": "비상정지했어요.",          # 사람이 세운 것이니 까닭을 늘어놓지 않는다
         "OBSTACLE": "앞에 무언가 있어서 멈췄어요.", "IMPACT": "부딪힌 것 같아서 멈췄어요." + AGAIN,
         "SLIP": "바퀴가 미끄러져서 멈췄어요." + AGAIN, "STUCK": "무언가에 걸려서 멈췄어요." + AGAIN}


def sound(text):
    """소리로 읽을 글. 음성 합성기는 119를 '백십구'로 읽는다. 화면에는 119로 적는다"""
    return re.sub(r"(?<![\d.,])119(?!\d|[.,]\d)", "일일구", text)


def safety(e):
    """안전 사건에서 소리로 할 말. 없으면 ''"""
    kind, reason = e.get("type"), e.get("reason", "")
    if reason == "SLIPPERY":                    # 안내 중에는 사람에게 따로 알린다 (assist.Escort)
        return ""
    if kind == "STOP" and e.get("what"):        # 기억해 둔 가구(침대 등)
        return f"{e['what']} 앞이라 멈췄어요."
    if kind == "STOP":
        return STOPS.get(reason, "위험해서 멈췄어요." + (AGAIN if e.get("latched") else ""))
    if kind == "FAULT":
        return "센서에 문제가 생겨서 멈췄어요. 센서를 확인한 뒤 재개라고 말해 주세요."
    if kind == "RESUME":
        if e.get("resumed") == "timeout":
            return "다른 길을 찾아볼게요."
        if e.get("resumed") == "user":
            return "정지를 풀었어요."
    return ""                                   # 속도를 줄인 것, 장애물이 비켜 다시 가는 것은 말하지 않는다


def report(line, said=()):
    """보고 한 줄에서 소리로 할 말. said는 이번 명령에서 이미 소리로 한 말들이다. 없으면 ''"""
    m = re.match(r"(로봇> |질문: )(.*)", line, re.S)
    if not m:
        return ""
    text = m[2]
    if text.startswith("멈춤: "):
        if re.search(r"실패\((E_STOP|SAFETY_STOP)\)", text):
            return ""                           # 멈췄다는 말은 안전 사건에서 이미 했다
        return "아직 멈춘 상태예요." + AGAIN
    if "주무시는 동안" in text:
        return ""                               # 자는 사람을 깨우지 않는다. 할 말은 떠나기 전에 했다
    if "119 신고 내용을 화면에" in text or "상황을 설명했어요" in text:
        return ""                               # 신고할 때, 그리고 곁에 있는 동안 이미 말로 했다
    left = re.sub(r"^(완료|미완료|보고): (못 한 일: 도와드리기\. )?", "", text)
    for s in said:
        left = left.replace(s.strip().rstrip("."), "")
    if not re.search(r"[0-9A-Za-z가-힣]{2}", left):
        return ""                               # 온도나 일정처럼 이미 말로 대답한 것
    return re.sub(r"\([^)]*\)", "", text).strip()
