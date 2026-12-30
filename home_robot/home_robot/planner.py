"""③⑥ 계획 생성 · 실패 복구, 그리고 전체 흐름 work() (설계안 4.3, 로보틱스 실습 main.py 기반)

잘되는 동안은 코드가 계획대로 실행하고, 실패하면 LLM 에이전트가 원인을 보고 다른 방법을 찾는다.
완료 판정은 LLM의 말이 아니라 실제 위치(상태)와 방문 기록으로 한다.
"""
from . import agent, skills
from .agent import call, latched, log, run_agent
from .order import KO, understand

TOOLS = [skills.where_am_i, skills.go_to, skills.patrol, skills.check_at]   # 복구 에이전트 도구
ALL = TOOLS + [skills.dock, skills.ask]                                       # 프로그램이 쓰는 스킬
ROOMS = ["living_room", "kitchen", "bedroom"]

RULES = """너는 집 안을 이동하는 로봇의 에이전트다.
- 먼저 where_am_i로 상태를 확인한다.
- 한 번에 하나의 장소로만 go_to 한다.
- 결과가 실패이면 이유를 읽고 다른 방법을 찾는다. 길이 막히면 경유점 hallway를 거쳐 본다.
- patrol이 PARTIAL이면 남은 곳이 있다는 뜻이다. 같은 route로 patrol을 다시 부르면 남은 곳부터 돈다.
- 안전 정지(E_STOP, SAFETY_STOP)면 아무것도 하지 말고 멈춘 이유를 말한다.
- 할 수 없는 일은 하지 말고 이유를 말한다.
- 마지막에 check_at으로 확인한다. 확인한 뒤에만 한 문장으로 보고한다."""


def units(order):
    """지시의 단계마다 [(단위 키, [(스킬, 인자), ...]), ...]. 단위의 마지막 스킬이 성공하면 끝난 것이다."""
    out = []
    for i, (action, place) in enumerate(order["steps"]):
        if action == "go_to":
            out.append(((i, 0), [("go_to", {"place": place}), ("check_at", {"place": place})]))
        elif action == "dock":
            out.append(((i, 0), [("dock", {}), ("check_at", {"place": "dock"})]))
        elif action == "patrol":
            out.append(((i, 0), [("patrol", {"route": place})]))
        elif action == "clean":
            for j, room in enumerate(ROOMS if place == "all" else [place]):
                out.append(((i, j), [("patrol", {"route": room})]))
    return out


def make_plan(order, done):
    """아직 끝나지 않은 단위만 펼친다."""
    return [(key, name, args) for key, steps in units(order) if key not in done
            for name, args in steps]


def follow(plan, done):
    """계획대로 실행하고 첫 실패를 돌려준다. 단위의 마지막 스킬(확인)이 성공해야 끝난 것으로 친다."""
    agent.say("계획: " + " -> ".join(f"{n}({', '.join(a.values())})" for _, n, a in plan))
    for k, (key, name, args) in enumerate(plan):
        result = call(ALL, name, args)
        if result.startswith("실패"):
            return f"{name} {args}에서 {result}"
        if k + 1 == len(plan) or plan[k + 1][0] != key:
            done.add(key)
    return ""


def points_of(action, place):
    """단계가 지나갈 점 [(이름, x, y), ...]."""
    if action in ("go_to", "dock"):
        p = skills.target(place)
        return [(place, p["x"], p["y"])] if p else []
    if action in ("patrol", "clean"):
        rooms = ROOMS if place == "all" and action == "clean" else [place]
        return [pt for r in rooms for pt in (skills.route_points(r) or [])]
    return []


def check_order(order):
    """실행 전에 코드가 거절할 것을 찾는다: 경로가 없는 순찰·청소, 금지 구역."""
    for action, place in order["steps"]:
        if action in ("patrol", "clean") and place != "all" and place not in skills.ROUTES:
            what = "청소" if action == "clean" else "순찰"
            return f"{KO.get(place, place)}에는 {what} 경로가 없다(가능: 거실, 주방, 침실, 집 전체)."
        for name, x, y in points_of(action, place):
            if zone := skills.forbidden_at(x, y):
                return f"{KO.get(place, place)}은 금지 구역({zone})에 걸린다({name})."
    return ""


def summary(order):
    parts = []
    for action, place in order["steps"]:
        name = KO.get(place, place)
        if action in ("go_to", "dock"):
            parts.append(f"{name} 도착을 확인했다")
        elif action == "patrol":
            what = "집 한 바퀴(거실, 주방, 침실)" if place == "all" else name
            parts.append(f"{what} 순찰 경로를 모두 지난 것을 확인했다")
        elif action == "clean":
            what = "거실, 주방, 침실" if place == "all" else name
            parts.append(f"{what} 청소 경로를 모두 지난 것을 확인했다")
    return ", ".join(parts) + "." if parts else ""


def unfinished(order, done):
    """코드가 확인한 한 일과 못 한 일. 모델은 못 간 곳을 "도착했습니다"라고 말하기도 해서 사실을 앞에 붙인다."""
    ok, no = [], []
    for key, steps in units(order):
        name, args = steps[0]
        place = args.get("place") or args.get("route") or "dock"
        what = KO.get(place, "집 한 바퀴" if place == "all" else place) + (" 돌기" if name == "patrol" else " 도착")
        (ok if key in done else no).append(what)
    return f"못 한 일: {', '.join(no)}." + (f" 확인한 일: {', '.join(ok)}." if ok else "")


def work(text, ask=True):
    if ask:
        skills.reset_task()
    order = understand(text)
    agent.say(f"지시: {order['steps']}  missing={order['missing']}  feasible={order['feasible']}")
    if order["missing"]:
        if not ask:
            return finish(text, "되묻기: " + order["question"])
        more = call(ALL, "ask", {"question": order["question"]})
        if more.startswith("실패"):
            return finish(text, "하지 않음: 답을 받지 못했다.")
        return work(f"{text} {more}", ask=False)

    if order["feasible"] and (why := check_order(order)):
        order.update(feasible=False, reason=why)
    if not order["feasible"]:
        return finish(text, "거부: " + order["reason"])
    if skills.stopped():
        return finish(text, "멈춤: 안전 정지 상태라 하지 않았다. 확인한 뒤 '재개'라고 말해 주세요.")

    done = set()
    answer = "계획은 끝났지만 지시한 상태가 아니다."
    for _ in range(3):                         # 실행 -> 실패하면 복구 -> 다시 계획
        fail = follow(make_plan(order, done), done)
        if latched(fail):
            return finish(text, "멈춤: " + fail)
        if not fail:
            break
        answer = run_agent([{"role": "system", "content": RULES},
                            {"role": "user", "content": f"{text}\n{fail} 이어서 끝낸다."}], TOOLS)
        if answer.startswith("멈춤") and latched(answer):
            return finish(text, answer)

    if make_plan(order, done):                 # 판정은 모델의 말이 아니라 상태로
        wrong = any(w in answer for w in ("도착했", "완료했", "성공"))      # 사실과 어긋난 설명은 전하지 않는다
        return finish(text, "미완료: " + unfinished(order, done) + ("" if wrong else " 로봇의 설명: " + answer))
    parts = [summary(order)] if summary(order) else []
    if any(a == "status" for a, _ in order["steps"]):
        parts.append(call(ALL, "where_am_i", {}))
    moved = any(a != "status" for a, _ in order["steps"])
    return finish(text, ("완료: " if moved else "보고: ") + " ".join(parts))


def finish(text, report):
    log("report", text=text, result=report, visited=list(skills.visited))
    return report
