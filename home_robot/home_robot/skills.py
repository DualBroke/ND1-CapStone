"""②④⑤ 장면 인식 · 스킬 실행 · 결과 확인 (설계안 4.2, 로보틱스 실습 skills.py 기반)

LLM에게 주는 도구는 아래 함수들이다. 함수 이름, 인자, 설명 문자열을 LLM이 읽는다.
LLM은 장소 이름만 고르고, 좌표는 코드가 places.yaml에서 넣는다.
결과는 "성공: ..." 또는 "실패(오류코드): 이유. 다음에 할 일" 형식이다.

로봇과 연결하는 부분은 bind(robot)으로 넣는다. robot에 필요한 것:
  pose() -> (x, y, yaw) 또는 None        AMCL 위치
  safety() -> {"level": ..., "reason": ..., "latched": ...}
  navigate(x, y, yaw, timeout) -> (code, detail)
      code: SUCCEEDED / NAV_FAILED / GOAL_REJECTED / TIMEOUT / E_STOP / SAFETY_STOP
  ask(question, timeout) -> 답 문자열 또는 None
실제 로봇(ROS)은 agent_node.RosRobot, 시험용은 fake_robot.FakeRobot.
"""
import math

import yaml

from .paths import config_dir

ARRIVE = 0.3          # 도착 판정 거리 [m]
SPEED = 0.1           # 제한 시간 계산용 평균 속도 [m/s] (설계안: 직선거리 / 0.1 + 20초)

robot = None
PLACES, VIA, FORBIDDEN, ROUTES = {}, {}, [], {}
visited = []          # 도착을 확인한 장소 (방문 기록)


def load_places(path=None):
    global PLACES, VIA, FORBIDDEN, ROUTES
    d = yaml.safe_load(open(path or config_dir() / "places.yaml", encoding="utf-8"))
    PLACES = d.get("places", {}) or {}
    VIA = d.get("via", {}) or {}
    FORBIDDEN = d.get("forbidden", []) or []
    ROUTES = d.get("routes", {}) or {}


def bind(r):
    global robot
    robot = r
    if not PLACES:
        load_places()


def ko(place):
    p = PLACES.get(place) or VIA.get(place) or {}
    names = p.get("ko") or [place]
    return names[0]


def target(place):
    return PLACES.get(place) or VIA.get(place)


def forbidden_at(x, y):
    for z in FORBIDDEN:
        if z["xmin"] <= x <= z["xmax"] and z["ymin"] <= y <= z["ymax"]:
            return z["name"]
    return None


def nearest(x, y):
    name = min(PLACES, key=lambda k: math.hypot(PLACES[k]["x"] - x, PLACES[k]["y"] - y))
    return name, math.hypot(PLACES[name]["x"] - x, PLACES[name]["y"] - y)


def stopped():
    """안전 정지 상태이면 실패 문자열, 아니면 빈 문자열 (실습의 arm.check()에 해당)."""
    s = robot.safety()
    if s.get("level") in ("STOP", "FAULT") and s.get("latched"):
        code = "E_STOP" if s.get("reason") in ("USER_STOP", "E_STOP") else "SAFETY_STOP"
        return (f"실패({code}): 안전 정지 상태다({s.get('reason')}). "
                "사람이 '재개'라고 말할 때까지 움직이지 않는다.")
    return ""


def where_am_i() -> str:
    """지금 로봇이 집 안 어디에 있는지와 안전 상태를 알려 준다."""
    pose = robot.pose()
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 모른다. 위치 추정(AMCL)이 준비되지 않았다."
    x, y, _ = pose
    name, d = nearest(x, y)
    s = robot.safety()
    return (f"현재 위치: {name}({ko(name)}) 부근, {d:.1f} m 떨어짐 (x={x:.2f}, y={y:.2f}). "
            f"안전 상태: {s.get('level', 'NORMAL')}")


def go_to(place: str) -> str:
    """집 안의 장소로 이동한다.
    place는 living_room, kitchen, bedroom, entrance, dock 또는 경유점 hallway 중 하나이다."""
    if blocked := stopped():
        return blocked
    p = target(place)
    if p is None:
        return f"실패(UNKNOWN_PLACE): {place}는 장소 목록에 없다. 목록에 있는 장소를 고른다."
    if zone := forbidden_at(p["x"], p["y"]):
        return f"실패(FORBIDDEN_ZONE): {place}는 금지 구역({zone}) 안이라 가지 않는다."
    pose = robot.pose()
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 몰라 출발하지 않았다."
    limit = math.hypot(p["x"] - pose[0], p["y"] - pose[1]) / SPEED + 20
    code, detail = robot.navigate(p["x"], p["y"], p.get("yaw", 0.0), limit)
    pose = robot.pose()
    d = math.hypot(p["x"] - pose[0], p["y"] - pose[1]) if pose else float("inf")
    if code == "SUCCEEDED" and d <= ARRIVE:
        visited.append(place)
        return f"성공: {place}에 도착했다."
    if code == "SUCCEEDED":
        return (f"실패(NAV_FAILED): Nav2는 도착했다고 했지만 실제로는 {place}에서 {d:.2f} m "
                "떨어져 있다. 다시 go_to 한다.")
    if code in ("E_STOP", "SAFETY_STOP"):
        return (f"실패({code}): 이동 중 안전 정지가 걸려 멈췄다({detail}). "
                "사람이 '재개'라고 말할 때까지 움직이지 않는다.")
    if code == "TIMEOUT":
        return (f"실패(TIMEOUT): {limit:.0f}초 안에 {place}에 도착하지 못해 멈췄다. "
                "경유점 hallway를 거쳐 가거나 사용자에게 알린다.")
    if code == "GOAL_REJECTED":
        return f"실패(GOAL_REJECTED): Nav2가 목표를 받지 않았다({detail}). 사용자에게 알린다."
    return (f"실패(NAV_FAILED): {place}로 가는 길을 찾지 못했거나 도중에 막혔다({detail}). "
            "경유점 hallway를 거쳐 가거나 사용자에게 알린다.")


def check_at(place: str) -> str:
    """로봇이 지금 place에 있는지 실제 위치로 확인한다."""
    p, pose = target(place), robot.pose()
    if p is None:
        return f"실패(UNKNOWN_PLACE): {place}는 장소 목록에 없다."
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 모른다."
    d = math.hypot(p["x"] - pose[0], p["y"] - pose[1])
    if d <= ARRIVE:
        return f"성공: 지금 {place}에 있다({d:.2f} m)."
    name, _ = nearest(pose[0], pose[1])
    return f"실패(MISPLACED): {place}에서 {d:.2f} m 떨어진 {name} 부근에 있다."


def dock() -> str:
    """충전 위치(dock)로 가서 충전을 시작한다."""
    r = go_to("dock")
    return "성공: 충전 위치에 도착해 충전 중이다." if r.startswith("성공") else r


def ask(question: str) -> str:
    """사용자에게 되묻고 답을 받는다."""
    answer = robot.ask(question, 30.0)
    return answer if answer else "실패(NO_ANSWER): 30초 안에 답이 없었다."


def ground():
    """Grounding JSON: 장소, 로봇 위치, 안전 상태 (설계안 4.2)."""
    pose = robot.pose()
    near = nearest(pose[0], pose[1])[0] if pose else None
    return {"schema_version": "1.0",
            "places": [{"id": k, "pos": [v["x"], v["y"]],
                        "forbidden": forbidden_at(v["x"], v["y"]) is not None}
                       for k, v in PLACES.items()],
            "robot": {"pos": list(pose) if pose else None, "near": near},
            "safety": robot.safety()}
