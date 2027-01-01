"""②④⑤ 장면 인식 · 스킬 실행 · 결과 확인 (설계안 4.2, 로보틱스 실습 skills.py 기반)

LLM에게 주는 도구는 아래 함수들이다. 함수 이름, 인자, 설명 문자열을 LLM이 읽는다.
LLM은 장소 이름만 고르고, 좌표는 코드가 places.yaml에서 넣는다.
결과는 "성공: ..." 또는 "실패(오류코드): 이유. 다음에 할 일" 형식이다.

로봇과 연결하는 부분은 bind(robot)으로 넣는다. robot에 필요한 것:
  pose() -> (x, y, yaw) 또는 None        AMCL 위치
  safety() -> {"level": ..., "reason": ..., "latched": ...}
  navigate(x, y, yaw, timeout) -> (code, detail)
      code: SUCCEEDED / NAV_FAILED / GOAL_REJECTED / TIMEOUT / E_STOP / SAFETY_STOP / OBSTACLE_STOP
  navigate_through(points, timeout) -> (code, detail, trace)   경유점 [(x, y), ...]를 차례로 지난다
      trace: 이동하는 동안 지난 위치 [(x, y), ...] (patrol이 경유점을 지났는지 확인한다)
  path_length((x, y), (x, y)) -> 두 점 사이 길의 거리 [m] 또는 None (없어도 된다)
  sure() -> 추정 위치가 LiDAR와 맞으면 True (없어도 된다)
  ask(question, timeout) -> 답 문자열 또는 None
  last_event() -> 마지막 안전 사건 문장 (없으면 "")
실제 로봇(ROS)은 agent_node.RosRobot, 시험용은 fake_robot.FakeRobot.
"""
import functools
import math

from .paths import load_places as read_places
from .paths import robot_name

ARRIVE = 0.3          # 도착 판정 거리 [m]
SPEED = 0.1           # 제한 시간 계산용 평균 속도 [m/s] (제한 시간 = 길 거리 / 0.1 + 20초)
DETOUR = 3.0          # 길 거리를 모를 때 직선거리에 곱하는 값

robot = None
PLACES, VIA, FORBIDDEN, ROUTES = {}, {}, [], {}
SLIPPERY = {}         # 바닥이 미끄러운 곳 {장소: [x 최소, x 최대, y 최소, y 최대]}
visited = []          # 도착을 확인한 장소 (방문 기록)
passed = {}           # 경로별로 지난 경유점 번호 {route: set()} (작업 하나 동안 유지)


def reset_task():
    """작업(work) 하나를 시작할 때 방문 기록을 비운다."""
    visited.clear()
    passed.clear()


def load_places(path=None):
    global PLACES, VIA, FORBIDDEN, ROUTES, SLIPPERY
    d = read_places(path)
    PLACES = d.get("places", {}) or {}
    VIA = d.get("via", {}) or {}
    for k, v in ((d.get("robots") or {}).get(robot_name()) or {}).items():      # 로봇마다 서는 자리가 다른 곳
        (PLACES if k in PLACES else VIA)[k] = {**(PLACES.get(k) or VIA.get(k) or {}), **v}
    FORBIDDEN = d.get("forbidden", []) or []
    ROUTES = d.get("routes", {}) or {}
    SLIPPERY = d.get("slippery", {}) or {}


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


def travel(a, b):
    """a에서 b까지 가는 길의 거리 [m]. 제한 시간 계산에 쓴다.
    설계안은 직선거리였지만, 벽을 돌아가면 길이 훨씬 길다. 복도 -> 침실은 직선 3.3 m라 53초로 제한했는데
    침실 0.8 m 앞까지 잘 가고도 시간 초과로 끊겼다(2026-12-30 시험). 그래서 Nav2가 계획한 길의 길이를 쓴다."""
    straight = math.hypot(b[0] - a[0], b[1] - a[1])
    length = robot.path_length(a, b) if hasattr(robot, "path_length") else None
    return max(length, straight) if length is not None else DETOUR * straight


def slippery_at(x, y, margin=0.0):
    """(x, y)가 바닥이 미끄러운 곳이거나 margin 안이면 그 장소 이름"""
    return next((k for k, (x0, x1, y0, y1) in SLIPPERY.items() if x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin), None)


def rooms(more=()):
    """되물을 때 늘어놓을 장소: '거실, 주방, 침실, 화장실'"""
    return ", ".join([ko(k) for k in ("living_room", "kitchen", "bedroom")] + ([ko("bathroom")] if "bathroom" in PLACES else []) + list(more))


def forbidden_at(x, y):
    for z in FORBIDDEN:
        if z["xmin"] <= x <= z["xmax"] and z["ymin"] <= y <= z["ymax"]:
            return z["name"]
    return None


def nearest(x, y):
    name = min(PLACES, key=lambda k: math.hypot(PLACES[k]["x"] - x, PLACES[k]["y"] - y))
    return name, math.hypot(PLACES[name]["x"] - x, PLACES[name]["y"] - y)


def route_points(route):
    """경로 이름 -> [(이름, x, y), ...]. all은 장소 이름 목록, 방 이름은 그 방 안 경유점."""
    r = ROUTES.get(route)
    if not r:
        return None
    out = []
    for i, item in enumerate(r):
        if isinstance(item, str):
            p = PLACES[item]
            out.append((item, p["x"], p["y"]))
        else:
            out.append((f"{route}[{i}]", float(item[0]), float(item[1])))
    return out


def listening(f):
    """소리로 묻고 대답을 기다리는 함수에 붙인다. 끝나면 그만 듣는다: 계속 들으면 다음에 시키는 말이 대답으로 들어가 사라진다"""
    @functools.wraps(f)
    def run(*a, **k):
        try:
            return f(*a, **k)
        finally:
            if hasattr(robot, "enough"):
                robot.enough()
    return run


def stopped():
    """안전 정지 상태이면 실패 문자열, 아니면 빈 문자열 (실습의 arm.check()에 해당)."""
    if hasattr(robot, "urgent") and robot.urgent():
        return "실패(FIRE): 급한 일이 생겨서 하던 일을 멈췄어요."
    s = robot.safety()
    if s.get("level") in ("STOP", "FAULT") and s.get("latched"):
        code = "E_STOP" if s.get("reason") in ("USER_STOP", "E_STOP") else "SAFETY_STOP"
        return (f"실패({code}): 안전 정지 상태예요({s.get('reason')}). "
                "사람이 '재개'라고 말할 때까지 움직이지 않아요.")
    return ""


def unsure():
    """추정 위치를 믿을 수 없으면 실패 문자열, 아니면 빈 문자열. 틀린 위치로 '도착했다'고 하지 않기 위한 것이다."""
    if not hasattr(robot, "sure") or robot.sure():
        return ""
    return ("실패(POSE_UNSURE): LiDAR로 본 벽이 지도와 달라 지금 위치를 믿을 수 없어요. "
            "도착했다고 하지 않아요. 사용자에게 알려요.")


def where_am_i() -> str:
    """지금 로봇이 집 안 어디에 있는지와 안전 상태를 알려 준다."""
    pose = robot.pose()
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 몰라요. 위치 추정(AMCL)이 준비되지 않았어요."
    x, y, _ = pose
    name, d = nearest(x, y)
    s = robot.safety()
    last = robot.last_event() if hasattr(robot, "last_event") else ""
    return (f"현재 위치: {name}({ko(name)}) 부근, {d:.1f} m 떨어짐 (x={x:.2f}, y={y:.2f}). "
            f"안전 상태: {s.get('level', 'NORMAL')}" + (f". 최근 안전 사건: {last}" if last else ""))


def someone_at(place):
    """가려는 자리에 사람이 서 있으면 그 사람의 자리, 아니면 None. 작업대나 충전소처럼 꼭 그 자리여야 하는 곳은 보지 않는다"""
    p, who = PLACES.get(place), robot.person_at(sure=True) if hasattr(robot, "person_at") else None
    return who if p and who and place != "dock" and math.dist(who, (p["x"], p["y"])) < 0.8 else None


def in_front(place, pose):
    """place에 서 있는 사람 바로 앞까지 왔는가. 그 사람더러 비키라고 할 일이 아니다"""
    who = someone_at(place) if pose else None
    return bool(who) and math.dist(who, pose[:2]) < 1.5


def go_to(place: str) -> str:
    """집 안의 장소로 이동한다.
    place는 living_room, kitchen, bedroom, entrance, dock 또는 경유점 hallway 중 하나이다."""
    if blocked := stopped():
        return blocked
    p = target(place)
    if p is None:
        return f"실패(UNKNOWN_PLACE): {place}는 장소 목록에 없어요. 목록에 있는 장소를 골라 주세요."
    if zone := forbidden_at(p["x"], p["y"]):
        return f"실패(FORBIDDEN_ZONE): {place}는 금지 구역({zone}) 안이라 가지 않아요."
    pose = robot.pose()
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 몰라 출발하지 않았어요."
    limit = travel(pose[:2], (p["x"], p["y"])) / SPEED + 20
    if who := someone_at(place):                     # "거실로 와 줘"라고 한 사람이 그 자리에 서 있다
        from .fetch import step_up
        _, code, detail, limit = step_up(who)
    else:
        code, detail = robot.navigate(p["x"], p["y"], p.get("yaw", 0.0), limit)
    pose = robot.pose()
    if code in ("SUCCEEDED", "TIMEOUT", "OBSTACLE_STOP", "PERSON_BLOCKS") and in_front(place, pose):
        if lost := unsure():
            return lost
        visited.append(place)
        return f"성공: {place}에 계신 분 앞에 도착했어요."
    d = math.hypot(p["x"] - pose[0], p["y"] - pose[1]) if pose else float("inf")
    # 시간 초과여도 실제 위치가 목표 안이면 도착이다(마지막 방향 맞추기 중에 끊긴 경우). 완료는 상태로만 판정한다.
    if code in ("SUCCEEDED", "TIMEOUT") and d <= ARRIVE:
        if lost := unsure():
            return lost
        visited.append(place)
        return f"성공: {place}에 도착했어요."
    if code == "SUCCEEDED":
        return (f"실패(NAV_FAILED): Nav2는 도착했다고 했지만 실제로는 {place}에서 {d:.2f} m "
                "떨어져 있어요. 다시 go_to 해요.")
    return nav_failure(code, detail, place, limit)


def nav_failure(code, detail, place, limit):
    # 경유점으로 가다 실패했는데 또 경유점을 권하면 LLM이 같은 일을 되풀이한다
    way = "사용자에게 알려요." if place == "hallway" else "경유점 hallway를 거쳐 가거나 사용자에게 알려요."
    if code in ("E_STOP", "SAFETY_STOP"):
        return (f"실패({code}): 이동 중 안전 정지가 걸려 멈췄어요({detail}). "
                "사람이 '재개'라고 말할 때까지 움직이지 않아요.")
    if code == "FIRE":
        return "실패(FIRE): 급한 일이 생겨서 하던 일을 멈췄어요."
    if code == "OBSTACLE_STOP":
        return (f"실패(OBSTACLE_STOP): {place}로 가는 길 앞에 장애물이 있어 멈췄고 비키지 않았어요({detail}). "
                "경유점 hallway를 거쳐 다른 길로 가 보거나 사용자에게 알려요.")
    if code == "PERSON_BLOCKS":
        return f"실패(PERSON_BLOCKS): 다섯 번 부탁했지만 길에 계신 분이 비키지 않아 {ko(place)}에 가지 못했어요. 길이 나면 다시 말씀해 주세요."
    if code == "TIMEOUT":
        return (f"실패(TIMEOUT): {limit:.0f}초 안에 {place}에 도착하지 못해 멈췄어요. {way}")
    if code == "GOAL_REJECTED":
        return f"실패(GOAL_REJECTED): Nav2가 목표를 받지 않았어요({detail}). 사용자에게 알려요."
    return (f"실패(NAV_FAILED): {place}로 가는 길을 찾지 못했거나 도중에 막혔어요({detail}). {way}")


def patrol(route: str) -> str:
    """여러 곳을 차례로 지나간다. route는 all(집 한 바퀴: 거실, 주방, 침실) 또는
    방 이름 living_room, kitchen, bedroom(그 방 안을 구석구석 돈다. 청소도 이것으로 한다).
    전에 지나지 못한 곳이 있으면 남은 곳부터 이어서 돈다."""
    if blocked := stopped():
        return blocked
    pts = route_points(route)
    if pts is None:
        return f"실패(UNKNOWN_PLACE): {route}는 순찰 경로 목록에 없어요. all 또는 방 이름을 골라 주세요."
    for name, x, y in pts:
        if zone := forbidden_at(x, y):
            return f"실패(FORBIDDEN_ZONE): {route} 경로의 {name}가 금지 구역({zone}) 안이에요."
    done = passed.setdefault(route, set())
    todo = [i for i in range(len(pts)) if i not in done]
    if not todo:
        return f"성공: {route} 경로의 {len(pts)}곳을 이미 모두 지났어요."
    pose = robot.pose()
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 몰라 출발하지 않았어요."
    limit, (px, py) = 0.0, pose[:2]                 # 제한 시간 = 경유점별 (거리 / 0.1 + 20초)의 합
    for i in todo:
        limit += travel((px, py), pts[i][1:3]) / SPEED + 20
        px, py = pts[i][1], pts[i][2]
    code, detail, trace = robot.navigate_through([(pts[i][1], pts[i][2]) for i in todo], limit)
    if robot.pose():
        trace = list(trace) + [robot.pose()[:2]]
    for i in todo:                                  # 완료 확인: 실제로 0.3 m 안으로 지났는가
        if trace and min(math.hypot(pts[i][1] - x, pts[i][2] - y) for x, y in trace) <= ARRIVE:
            done.add(i)
            if pts[i][0] in PLACES:
                visited.append(pts[i][0])
    missing = [pts[i][0] for i in range(len(pts)) if i not in done]
    if not missing:
        if lost := unsure():
            done.clear()
            return lost
        return f"성공: {route} 경로 {len(pts)}곳을 모두 0.3 m 안으로 지났어요."
    if code in ("E_STOP", "SAFETY_STOP"):
        return nav_failure(code, detail, route, limit)
    why = nav_failure(code, detail, route, limit) if code != "SUCCEEDED" else "Nav2는 끝났다고 했어요."
    return (f"실패(PARTIAL): {route} 경로 {len(pts)}곳 중 {len(pts) - len(missing)}곳만 지났어요. "
            f"남은 곳: {', '.join(missing)}. 원인: {why} patrol을 다시 부르면 남은 곳부터 돌아요.")


def check_at(place: str) -> str:
    """로봇이 지금 place에 있는지 실제 위치로 확인한다."""
    p, pose = target(place), robot.pose()
    if p is None:
        return f"실패(UNKNOWN_PLACE): {place}는 장소 목록에 없어요."
    if pose is None:
        return "실패(SENSOR_FAULT): 현재 위치를 몰라요."
    d = math.hypot(p["x"] - pose[0], p["y"] - pose[1])
    if d <= ARRIVE:
        if lost := unsure():
            return lost
        return f"성공: 지금 {place}에 있어요({d:.2f} m)."
    if in_front(place, pose):
        return f"성공: 지금 {place}에 계신 분 앞에 있어요({d:.2f} m)."
    name, _ = nearest(pose[0], pose[1])
    return f"실패(MISPLACED): {place}에서 {d:.2f} m 떨어진 {name} 부근에 있어요."


def dock() -> str:
    """충전 위치(dock)로 가서 충전을 시작한다."""
    r = go_to("dock")
    return "성공: 충전 위치에 도착해 충전 중이에요." if r.startswith("성공") else r


def ask(question: str) -> str:
    """사용자에게 되묻고 답을 받는다."""
    if blocked := stopped():
        return blocked
    answer = robot.ask(question, 30.0)
    if not answer and (blocked := stopped()):      # 기다리는 동안 안전 정지
        return blocked
    return answer if answer else "실패(NO_ANSWER): 30초 안에 답이 없었어요."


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
