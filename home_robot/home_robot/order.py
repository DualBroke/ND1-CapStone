"""① 지시 이해: 말을 JSON(steps)으로 바꾸고, 실행 / 되묻기 / 거절은 코드가 정한다.
(설계안 4.1, 로보틱스 실습 order.py 기반)

unknown = 목록에 없는 것, none = 말하지 않은 것. 이 두 칸이 없으면 LLM은 비슷한 것으로 바꿔 버린다.
"""
import re
import time
from datetime import datetime, timedelta
from typing import Literal

import ollama
from pydantic import BaseModel

from . import fetch, when
from .agent import INFO, MODEL, OPT, log

PROMPT_VERSION = "p2.0"     # PROMPT를 고치면 올린다 (p1.1: 순찰·청소·찾기 예시, p2.0: 깨우기·일정·안내·따라가기·가져오기)

Action = Literal["go_to", "patrol", "clean", "dock", "status", "wake", "cancel_wake", "brief", "guide", "follow",
                 "look", "fetch", "manipulate", "unknown"]
Place = Literal["living_room", "kitchen", "bedroom", "entrance", "dock",
                "all", "unknown", "none"]

# 실행할 수 있는 동작 (manipulate는 로봇 몸에 팔이 없어 거절. 가져오기 fetch는 주방 작업대의 팔이 실어 준다)
SUPPORTED = {"go_to", "patrol", "clean", "dock", "status", "wake", "cancel_wake", "brief", "guide", "follow", "look", "fetch"}
NO_PLACE = {"status", "wake", "cancel_wake", "brief", "follow", "look"}      # 장소가 필요 없는 동작


class Step(BaseModel):
    action: Action
    place: Place


class Order(BaseModel):
    steps: list[Step]


PROMPT = """집 안을 이동하는 로봇에게 한 말을 steps로 바꾼다. 할 순서대로 {action, place}를 적는다.
동작: go_to 장소로 이동, patrol 순찰·여러 곳 순회·무엇을 찾아보기, clean 청소, dock 충전하러 가기,
      status 로봇의 지금 위치나 상태 알려 주기, manipulate 물건을 집거나 놓거나 치우기,
      fetch 물건을 가져다주기(place는 가져다줄 곳),
      wake 정한 시각에 사람을 깨우기, cancel_wake 알람 취소, brief 일정이나 할 일 알려 주기,
      guide 사람을 데리고 장소까지 안내, follow 사람을 따라다니기, look 주변에 무엇이 있는지 설명.
장소: 거실 living_room, 주방·부엌 kitchen, 침실·안방 bedroom, 현관·입구 entrance,
      충전소·충전기 dock, 집 전체 all.
이 목록에 없는 동작이나 장소는 unknown, 말하지 않은 장소는 none으로 적는다.
예) 주방으로 가 줘 -> go_to kitchen
예) 거실 들렀다가 침실로 가 -> go_to living_room, go_to bedroom
예) 충전하러 가 -> dock dock
예) 집 한 바퀴 돌아 줘 -> patrol all
예) 주방 좀 둘러봐 -> patrol kitchen
예) 지갑 좀 찾아 줘 -> patrol all
예) 거실 청소해 줘 -> clean living_room
예) 집 전체 청소해 -> clean all
예) 청소 좀 해 -> clean none
예) 지금 어디야? -> status none
예) 컵 집어 줘 -> manipulate none
예) 컵 가져다줘 -> fetch none
예) 침실로 약 갖다줘 -> fetch bedroom
예) 주방에서 리모컨 가져와 -> fetch none
예) 옥상으로 가 줘 -> go_to unknown
예) 저기로 가 -> go_to none
예) 내일 7시에 깨워 줘 -> wake none
예) 알람 꺼 줘 -> cancel_wake none
예) 오늘 할 일이 뭐야? -> brief none
예) 주방까지 안내해 줘 -> guide kitchen
예) 나 좀 침실로 데려다줘 -> guide bedroom
예) 베란다로 안내해 줘 -> guide unknown
예) 따라와 -> follow none
예) 내 주변에 뭐가 있어? -> look none
예) 노래 불러 줘 -> unknown none"""

KO = {"living_room": "거실", "kitchen": "주방", "bedroom": "침실", "entrance": "현관",
      "dock": "충전소", "all": "집 전체", "counter": "주방 작업대", "start": "부르신 곳"}
FROM = {"living_room": "거실에서", "kitchen": "(주방|부엌)에서", "bedroom": "(침실|방)에서", "entrance": "(현관|입구)에서"}


def understand(text):
    INFO["prompt_version"] = PROMPT_VERSION
    t0 = time.time()
    r = ollama.chat(MODEL, [{"role": "system", "content": PROMPT},
                            {"role": "user", "content": text}],
                    think=False, options=OPT, format=Order.model_json_schema())
    steps = Order.model_validate_json(r.message.content).steps
    order = {"schema_version": "1.0", "intent": "home",
             "steps": [], "missing": [], "question": "",
             "feasible": True, "reason": ""}
    for s in steps:
        a, p = s.action, s.place
        if a == "dock":
            p = "dock"
        elif a in NO_PLACE:
            p = "none"
        elif a == "patrol" and p == "none":
            p = "all"
        elif a == "fetch" and (p in ("all", "dock") or re.search(FROM.get(p, "$^"), text)):
            p = "none"                                  # "주방에서 가져와"의 주방은 가져다줄 곳이 아니다
        order["steps"].append((a, p))
    if len(re.findall("가져|갖다|갖고", text)) == 1:      # "컵이랑 리모컨 거실로 가져다줘": 모두 같은 곳으로
        to = {p for a, p in order["steps"] if a == "fetch" and p != "none"}
        if len(to) == 1:
            order["steps"] = [(a, *to) if a == "fetch" else (a, p) for a, p in order["steps"]]
    m = re.search(r"(\S+?)(으로|로|까지) *(나를|저를|나|좀)? *(안내|데려)", text)
    if m and ("guide", "none") in order["steps"] and m[1] not in ("저기", "거기", "여기", "어디", "저쪽", "그쪽"):
        order["steps"] = [("guide", "unknown") if s == ("guide", "none") else s for s in order["steps"]]
    things = fetch.items_in(text)
    if sum(a == "fetch" for a, _ in order["steps"]) == 1 and len(things) > 1:      # 쟁반에는 하나씩 싣는다: 두 번 다녀온다
        k = next(i for i, (a, _) in enumerate(order["steps"]) if a == "fetch")
        order["steps"][k:k + 1] = [order["steps"][k]] * len(things)

    actions = [a for a, _ in order["steps"]]
    places = [p for _, p in order["steps"]]
    if not order["steps"]:
        order["missing"] = ["할 일"]
        order["question"] = "무엇을 할까요? 예: 주방으로 가 줘"
    elif "unknown" in actions:
        order.update(feasible=False, reason="할 수 없는 동작이다.")
    elif "manipulate" in actions:
        order.update(feasible=False, reason="이 로봇에는 팔이 없어 물건을 집거나 옮길 수 없다. "
                                            "주방 작업대의 컵, 약통, 리모컨은 '컵 가져다줘'처럼 말하면 가져온다.")
    elif "fetch" in actions and not things and fetch.other_thing(text):
        order.update(feasible=False, reason="가져올 수 있는 것은 주방 작업대의 컵, 약통, 리모컨뿐이다.")
    elif "unknown" in places:
        order.update(feasible=False, reason="장소 목록에 없는 곳이다.")
    elif any(a == "go_to" and p in ("none", "all") for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = "어디로 갈까요? (거실, 주방, 침실, 현관, 충전소)"
    elif any(a == "guide" and p in ("none", "all") for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = "어디로 안내할까요? (거실, 주방, 침실, 현관, 충전소)"
    elif "fetch" in actions and len(things) < actions.count("fetch"):
        order["missing"] = ["물건"]
        order["question"] = "무엇을 가져올까요? (컵, 약통, 리모컨)"
    elif "wake" in actions and not (t := when.parse(text)):
        order["missing"] = ["시각"]
        order["question"] = "몇 시에 깨워 드릴까요?"
    elif any(a == "clean" and p == "none" for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = "어디를 청소할까요? (거실, 주방, 침실, 집 전체)"
    elif any(a not in SUPPORTED for a in actions):
        name = next(a for a in actions if a not in SUPPORTED)
        order.update(feasible=False, reason=f"{name}은 이 로봇이 할 수 없는 동작이다.")

    if "wake" in actions and order["feasible"] and not order["missing"]:
        order["when"] = t.isoformat()
    if "fetch" in actions:
        order["items"] = things
    if "brief" in actions:
        order["day"] = (datetime.now().date() + timedelta(days=2 if "모레" in text else 1 if "내일" in text else 0)).isoformat()

    log("understand", text=text, order=order,
        latency_ms=int((time.time() - t0) * 1000),
        tokens=(r.prompt_eval_count or 0) + (r.eval_count or 0))
    order["tokens"] = (r.prompt_eval_count or 0) + (r.eval_count or 0)     # 실험용 (기록에는 위에서 남겼다)
    return order
