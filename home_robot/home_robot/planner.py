"""③⑥ 계획 생성 · 실패 복구, 그리고 전체 흐름 work() (설계안 4.3, 로보틱스 실습 main.py 기반)

잘되는 동안은 코드가 계획대로 실행하고, 실패하면 LLM 에이전트가 원인을 보고 다른 방법을 찾는다.
완료 판정은 LLM의 말이 아니라 실제 위치(상태)와 방문 기록으로 한다.
"""
import re

from . import agent, assist, fetch, fire, skills
from .agent import call, latched, log, run_agent
from .order import KO, understand

TOOLS = [skills.where_am_i, skills.go_to, skills.patrol, skills.check_at]   # 복구 에이전트 도구
ALL = TOOLS + [skills.dock, skills.ask, assist.set_alarm, assist.cancel_alarm, assist.tell_schedule, assist.wake_person,
               assist.stay_up, assist.guide_to, assist.follow_me, assist.look_around, fetch.load_item, fetch.bring, fetch.hand_over,
               assist.offer_medicine, fire.respond, fire.house_temperature, fire.explain]     # 프로그램이 쓰는 스킬
FINAL = ("NOT_AWAKE", "NO_PERSON", "PERSON_LOST", "NO_ARM", "NO_ITEM", "TRAY_FULL", "GRASP_FAILED", "PLACE_FAILED", "OUT_OF_REACH",
         "COLLISION", "TRAY_MOVED", "DROPPED", "NOT_TAKEN", "PERSON_BLOCKS", "ERROR", "FIRE", "FIRE_LEFT", "TOO_BIG", "RISKY", "NO_SENSOR")     # 다른 길로 가 봐도 소용없는 실패: LLM 복구를 하지 않고 알린다
TELL = {"wake", "cancel_wake", "wake_now", "brief", "guide", "follow", "look", "fetch", "fire", "temp", "why"}     # 스킬의 결과 문장으로 보고한다
ROOMS = ["living_room", "kitchen", "bedroom"]

RULES = """너는 집 안을 이동하는 로봇의 에이전트다.
- 먼저 where_am_i로 상태를 확인한다.
- 한 번에 하나의 장소로만 go_to 한다.
- 결과가 실패이면 이유를 읽고 다른 방법을 찾는다. 길이 막히면 경유점 hallway를 거쳐 본다.
- patrol이 PARTIAL이면 남은 곳이 있다는 뜻이다. 같은 route로 patrol을 다시 부르면 남은 곳부터 돈다.
- 안전 정지(E_STOP, SAFETY_STOP)면 아무것도 하지 말고 멈춘 이유를 말한다.
- 할 수 없는 일은 하지 말고 이유를 말한다.
- 마지막에 check_at으로 확인한다. 확인한 뒤에만 한 문장으로 보고한다. 말끝은 "~했어요"처럼 쓴다."""


SIMPLE = {"cancel_wake": "cancel_alarm", "brief": "tell_schedule", "follow": "follow_me", "look": "look_around", "temp": "house_temperature", "why": "explain"}
said = {}             # 이번 작업에서 스킬이 성공하며 돌려준 말 {단위 키: 문장}


def wake_order(t):
    return {"steps": [("wake_now", "bedroom")], "when": t.isoformat(), "missing": [], "feasible": True, "reason": ""}


def fire_order(room):
    return {"steps": [("fire", room)], "missing": [], "feasible": True, "reason": ""}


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
        elif action == "wake":
            out.append(((i, 0), [("set_alarm", {"at": order["when"]})]))
        elif action == "wake_now":                     # 알람 시각이 다가왔다
            out += [((i, 0), [("go_to", {"place": place})]), ((i, 1), [("wake_person", {"at": order["when"]})]),
                    ((i, 2), [("tell_schedule", {})]), ((i, 3), [("stay_up", {})])]
            if (skills.robot.arm_state() or {}).get("hand"):       # 직접 집을 수 있는 로봇이면 아침 약도 챙긴다
                out.append(((i, 4), [("offer_medicine", {})]))
        elif action == "fire":
            out.append(((i, 0), [("respond", {"room": place})]))
        elif action == "guide":
            out.append(((i, 0), [("guide_to", {"place": place})]))
        elif action == "fetch":
            item = order["items"][sum(a == "fetch" for a, _ in order["steps"][:i])]
            to = "start" if place == "none" else place
            out += [((i, 0), [("go_to", {"place": "counter"}), ("load_item", {"item": item})]),
                    ((i, 1), [("bring" if (skills.robot.arm_state() or {}).get("hand") else "go_to", {"place": to}), ("hand_over", {"item": item})])]
        elif action in SIMPLE:
            out.append(((i, 0), [(SIMPLE[action], {"day": order.get("day", "")} if action == "brief" else {})]))
    return out


def make_plan(order, done):
    """아직 끝나지 않은 단위만 펼친다."""
    return [(key, name, args) for key, steps in units(order) if key not in done
            for name, args in steps]


def follow(plan, done):
    """계획대로 실행하고 첫 실패를 돌려준다. 단위의 마지막 스킬(확인)이 성공해야 끝난 것으로 친다."""
    agent.say("계획: " + " -> ".join(f"{n}({', '.join(a.values())})" for _, n, a in plan))
    show = getattr(skills.robot, "brain", lambda **_: None)
    steps = [{"text": label(n, a), "state": "todo"} for _, n, a in plan if n != "check_at"]
    spot = [sum(n != "check_at" for _, n, _ in plan[:k]) for k in range(len(plan))]       # 확인은 앞 단계와 한 줄로 보인다
    for k, (key, name, args) in enumerate(plan):
        j = min(spot[k], len(steps) - 1) if name != "check_at" else spot[k] - 1
        if steps:
            for i, s in enumerate(steps):
                s["state"] = "done" if i < j else "now" if i == j else "todo"
            show(steps=steps)
        result = call(ALL, name, args)
        if steps and (result.startswith("실패") or k + 1 == len(plan)):
            steps[j]["state"] = "fail" if result.startswith("실패") else "done"
            show(steps=getattr(skills.robot, "own_steps", None) or steps)
        if result.startswith("실패"):
            return f"{name} {args}에서 {result}"
        said[key] = result.replace("성공: ", "", 1)
        if k + 1 == len(plan) or plan[k + 1][0] != key:
            done.add(key)
    return ""


def points_of(action, place):
    """단계가 지나갈 점 [(이름, x, y), ...]."""
    if action in ("go_to", "dock", "guide", "wake_now"):
        p = skills.target(place)
        return [(place, p["x"], p["y"])] if p else []
    if action == "fetch":
        return points_of("go_to", "counter") + points_of("go_to", "start" if place == "none" else place)
    if action in ("patrol", "clean"):
        rooms = ROOMS if place == "all" and action == "clean" else [place]
        return [pt for r in rooms for pt in (skills.route_points(r) or [])]
    return []


def check_order(order):
    """실행 전에 코드가 거절할 것을 찾는다: 경로가 없는 순찰·청소, 금지 구역."""
    for action, place in order["steps"]:
        if action == "fetch" and skills.robot.arm_state() is None:
            return "로봇 팔이 켜져 있지 않아 물건을 가져올 수 없어요."
        if action in ("patrol", "clean") and place != "all" and place not in skills.ROUTES:
            what = "청소" if action == "clean" else "순찰"
            return f"{KO.get(place, place)}에는 {what} 경로가 없어요(가능: 거실, 주방, 침실, 집 전체)."
        for name, x, y in points_of(action, place):
            if zone := skills.forbidden_at(x, y):
                return f"{KO.get(place, place)}은 금지 구역({zone})에 걸려요({name})."
    return ""


def summary(order):
    parts = []
    for i, (action, place) in enumerate(order["steps"]):
        name = KO.get(place, place)
        if action in TELL:
            parts.append(" ".join(said[k] for k, _ in units(order) if k[0] == i and k in said
                                  and (action not in ("wake_now", "fetch") or k[1] in (1, 3, 4))).rstrip("."))
        elif action in ("go_to", "dock"):
            parts.append(f"{name} 도착을 확인했어요")
        elif action == "patrol":
            what = "집 한 바퀴(거실, 주방, 침실)" if place == "all" else name
            parts.append(f"{what} 순찰 경로를 모두 지난 것을 확인했어요")
        elif action == "clean":
            what = "거실, 주방, 침실" if place == "all" else name
            parts.append(f"{what} 청소 경로를 모두 지난 것을 확인했어요")
    parts = [p for p in parts if p]
    return ", ".join([also(p) for p in parts[:-1]] + parts[-1:]) + "." if parts else ""


def also(text):
    """뒤에 말이 더 이어질 때의 말끝: '거실 도착을 확인했어요' -> '거실 도착을 확인했고'"""
    m = re.search(r"([가-힣])어요(\([^)]*\))?$", text)
    return text[:m.end(1)] + "고" + (m[2] or "") if m and (ord(m[1]) - 0xAC00) % 28 == 20 else text


NAMES = {"set_alarm": "알람 맞추기", "cancel_alarm": "알람 지우기", "wake_person": "깨우기", "tell_schedule": "일정 말하기",
         "stay_up": "다시 눕지 않았는지 확인", "follow_me": "따라다니기", "look_around": "주변 설명", "load_item": "물건 싣기",
         "hand_over": "물건 전해 주기", "offer_medicine": "약 챙기기", "respond": "화재 대응", "house_temperature": "집 온도 말하기", "explain": "이유 설명"}


def label(name, args):
    """상황판에 보일 단계 이름"""
    place = KO.get(args.get("place") or args.get("route") or "dock", args.get("place") or args.get("route"))
    if name in NAMES:
        hand = name == "load_item" and (skills.robot.arm_state() or {}).get("hand")
        return ("물건 집기" if hand else NAMES[name]) + (f" ({fetch.KO[args['item']]})" if args.get("item") in fetch.KO else "")
    return f"{place}{'로 가져가기' if name == 'bring' else '로 이동' if name in ('go_to', 'dock') else '까지 안내' if name == 'guide_to' else ' 돌기'}"


def unfinished(order, done):
    """코드가 확인한 한 일과 못 한 일. 모델은 못 간 곳을 "도착했습니다"라고 말하기도 해서 사실을 앞에 붙인다."""
    ok, no = [], []
    for key, steps in units(order):
        name, args = steps[-1] if steps[-1][0] in NAMES else steps[0]
        place = args.get("place") or args.get("route") or "dock"
        what = NAMES.get(name) or KO.get(place, "집 한 바퀴" if place == "all" else place) + (
            " 돌기" if name == "patrol" else "까지 안내" if name == "guide_to" else " 도착")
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
            return finish(text, "하지 않음: 답을 받지 못했어요.")
        return work(f"{text} {more}", ask=False)

    return execute(text, order, reset=False)


def execute(text, order, reset=True):
    """이해한 지시를 실행한다. 알람처럼 말이 아닌 것으로 시작한 일도 여기로 들어온다."""
    if reset:
        skills.reset_task()
    said.clear()
    if pose := skills.robot.pose():                      # 물건을 "여기로" 가져올 때 돌아올 자리
        skills.VIA["start"] = {"ko": [KO["start"]], "x": pose[0], "y": pose[1], "yaw": pose[2]}
    if order["feasible"] and (why := check_order(order)):
        order.update(feasible=False, reason=why)
    if not order["feasible"]:
        return finish(text, "거부: " + order["reason"])
    if skills.stopped():
        return finish(text, "멈춤: 안전 정지 상태라 하지 않았어요. 확인한 뒤 '재개'라고 말해 주세요.")

    done = set()
    answer = "계획은 끝났지만 지시한 상태가 아니에요."
    for _ in range(3):                         # 실행 -> 실패하면 복구 -> 다시 계획
        fail = follow(make_plan(order, done), done)
        if latched(fail):
            return finish(text, "멈춤: " + fail)
        if not fail:
            break
        if any(f"({c})" in fail for c in FINAL) or order["steps"][0][0] == "fire":      # 불 앞에서 LLM에게 묻지 않는다
            return finish(text, "미완료: " + unfinished(order, done) + " " + fail.split("): ", 1)[-1])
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
    moved = any(a not in ("status", "brief", "look", "temp", "why") for a, _ in order["steps"])
    return finish(text, ("완료: " if moved else "보고: ") + " ".join(parts))


def finish(text, report):
    log("report", text=text, result=report, visited=list(skills.visited))
    return report
