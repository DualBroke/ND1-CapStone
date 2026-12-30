"""① 지시 이해: 말을 JSON(steps)으로 바꾸고, 실행 / 되묻기 / 거절은 코드가 정한다.
(설계안 4.1, 로보틱스 실습 order.py 기반)

unknown = 목록에 없는 것, none = 말하지 않은 것. 이 두 칸이 없으면 LLM은 비슷한 것으로 바꿔 버린다.
"""
import time
from typing import Literal

import ollama
from pydantic import BaseModel

from .agent import INFO, MODEL, OPT, log

PROMPT_VERSION = "p1.1"     # PROMPT를 고치면 올린다 (p1.1: 순찰·청소·찾기 예시 추가)

Action = Literal["go_to", "patrol", "clean", "dock", "status", "manipulate", "unknown"]
Place = Literal["living_room", "kitchen", "bedroom", "entrance", "dock",
                "all", "unknown", "none"]

# 실행할 수 있는 동작 (manipulate는 팔이 없어 거절)
SUPPORTED = {"go_to", "patrol", "clean", "dock", "status"}


class Step(BaseModel):
    action: Action
    place: Place


class Order(BaseModel):
    steps: list[Step]


PROMPT = """집 안을 이동하는 로봇에게 한 말을 steps로 바꾼다. 할 순서대로 {action, place}를 적는다.
동작: go_to 장소로 이동, patrol 순찰·여러 곳 순회·무엇을 찾아보기, clean 청소, dock 충전하러 가기,
      status 지금 위치나 상태 알려 주기, manipulate 물건을 집거나 놓거나 옮기기.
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
예) 옥상으로 가 줘 -> go_to unknown
예) 저기로 가 -> go_to none
예) 노래 불러 줘 -> unknown none"""

KO = {"living_room": "거실", "kitchen": "주방", "bedroom": "침실", "entrance": "현관",
      "dock": "충전소", "all": "집 전체"}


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
        elif a == "status":
            p = "none"
        elif a == "patrol" and p == "none":
            p = "all"
        order["steps"].append((a, p))

    actions = [a for a, _ in order["steps"]]
    places = [p for _, p in order["steps"]]
    if not order["steps"]:
        order["missing"] = ["할 일"]
        order["question"] = "무엇을 할까요? 예: 주방으로 가 줘"
    elif "unknown" in actions:
        order.update(feasible=False, reason="할 수 없는 동작이다.")
    elif "manipulate" in actions:
        order.update(feasible=False, reason="이 로봇에는 팔이 없어 물건을 집거나 옮길 수 없다.")
    elif "unknown" in places:
        order.update(feasible=False, reason="장소 목록에 없는 곳이다.")
    elif any(a == "go_to" and p in ("none", "all") for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = "어디로 갈까요? (거실, 주방, 침실, 현관, 충전소)"
    elif any(a == "clean" and p == "none" for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = "어디를 청소할까요? (거실, 주방, 침실, 집 전체)"
    elif any(a not in SUPPORTED for a in actions):
        name = next(a for a in actions if a not in SUPPORTED)
        order.update(feasible=False, reason=f"{name}은 이 로봇이 할 수 없는 동작이다.")

    log("understand", text=text, order=order,
        latency_ms=int((time.time() - t0) * 1000),
        tokens=(r.prompt_eval_count or 0) + (r.eval_count or 0))
    order["tokens"] = (r.prompt_eval_count or 0) + (r.eval_count or 0)     # 실험용 (기록에는 위에서 남겼다)
    return order
