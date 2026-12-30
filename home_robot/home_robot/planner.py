"""③⑥ 계획 생성 · 실패 복구, 그리고 전체 흐름 work() (설계안 4.3, 로보틱스 실습 main.py 기반)

잘되는 동안은 코드가 계획대로 실행하고, 실패하면 LLM 에이전트가 원인을 보고 다른 방법을 찾는다.
완료 판정은 LLM의 말이 아니라 실제 위치(상태)로 한다.
"""
from . import skills
from . import agent
from .agent import LATCH, call, log, run_agent
from .order import KO, understand

TOOLS = [skills.where_am_i, skills.go_to, skills.check_at]     # 복구 에이전트에게 주는 도구
ALL = TOOLS + [skills.dock, skills.ask]                          # 프로그램이 쓰는 스킬

RULES = """너는 집 안을 이동하는 로봇의 에이전트다.
- 먼저 where_am_i로 상태를 확인한다.
- 한 번에 하나의 장소로만 go_to 한다.
- 결과가 실패이면 이유를 읽고 다른 방법을 찾는다. 길이 막히면 경유점 hallway를 거쳐 본다.
- 안전 정지(E_STOP, SAFETY_STOP)면 아무것도 하지 말고 멈춘 이유를 말한다.
- 할 수 없는 일은 하지 말고 이유를 말한다.
- 마지막에 check_at으로 확인한다. 확인한 뒤에만 한 문장으로 보고한다."""


def make_plan(order, done):
    """아직 끝나지 않은 단계만 [이동, 확인]으로 펼친다."""
    plan = []
    for i, (action, place) in enumerate(order["steps"]):
        if done[i]:
            continue
        if action == "go_to":
            plan += [(i, "go_to", {"place": place}), (i, "check_at", {"place": place})]
        elif action == "dock":
            plan += [(i, "dock", {}), (i, "check_at", {"place": "dock"})]
    return plan


def follow(plan, done):
    """계획대로 실행하고 첫 실패를 돌려준다. 확인(check_at)이 성공한 단계만 끝난 것으로 친다."""
    agent.say("계획: " + " -> ".join(f"{n}({', '.join(a.values())})" for _, n, a in plan))
    for i, name, args in plan:
        result = call(ALL, name, args)
        if result.startswith("실패"):
            return f"{name} {args}에서 {result}"
        if name == "check_at":
            done[i] = True
    return ""


def work(text, ask=True):
    order = understand(text)
    agent.say(f"지시: {order['steps']}  missing={order['missing']}  feasible={order['feasible']}")
    if order["missing"]:
        if not ask:
            return "되묻기: " + order["question"]
        more = call(ALL, "ask", {"question": order["question"]})
        if more.startswith("실패"):
            return "하지 않음: 답을 받지 못했다."
        return work(f"{text} {more}", ask=False)

    for action, place in order["steps"]:
        p = skills.target(place)
        if p and (zone := skills.forbidden_at(p["x"], p["y"])):
            order.update(feasible=False, reason=f"{KO.get(place, place)}은 금지 구역({zone})이다.")
    if not order["feasible"]:
        log("report", text=text, result="거부: " + order["reason"])
        return "거부: " + order["reason"]
    if blocked := skills.stopped():
        return "멈춤: 안전 정지 상태라 하지 않았다. 확인한 뒤 '재개'라고 말해 주세요."

    done = [action == "status" for action, _ in order["steps"]]
    answer = "계획은 끝났지만 지시한 상태가 아니다."
    for _ in range(3):                         # 실행 -> 실패하면 복구 -> 다시 계획
        fail = follow(make_plan(order, done), done)
        if any(code in fail for code in LATCH):
            return finish(text, "멈춤: " + fail)
        if not fail:
            break
        answer = run_agent([{"role": "system", "content": RULES},
                            {"role": "user", "content": f"{text}\n{fail} 이어서 끝낸다."}], TOOLS)
        if answer.startswith("멈춤") and any(code in answer for code in LATCH):
            return finish(text, answer)

    if make_plan(order, done):                 # 판정은 모델의 말이 아니라 상태로
        return finish(text, "미완료: " + answer)
    places = [KO.get(p, p) for a, p in order["steps"] if a in ("go_to", "dock")]
    parts = [", ".join(places) + " 도착을 확인했다."] if places else []
    if any(a == "status" for a, _ in order["steps"]):
        parts.append(call(ALL, "where_am_i", {}))
    return finish(text, ("완료: " if places else "보고: ") + " ".join(parts))


def finish(text, report):
    log("report", text=text, result=report)
    return report
