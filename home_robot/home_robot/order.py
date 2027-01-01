"""① 지시 이해: 말을 JSON(steps)으로 바꾸고, 실행 / 되묻기 / 거절은 코드가 정한다.
(설계안 4.1, 로보틱스 실습 order.py 기반)

unknown = 목록에 없는 것, none = 말하지 않은 것. 이 두 칸이 없으면 LLM은 비슷한 것으로 바꿔 버린다.
"""
import re
import time
from datetime import timedelta
from typing import Literal

from pydantic import BaseModel, ValidationError

from . import agent, care, fetch, skills, when
from .agent import INFO, MODEL, OPT, log
from .demo_time import datetime

PROMPT_VERSION = "p2.0"     # PROMPT를 고치면 올린다 (p1.1: 순찰·청소·찾기 예시, p2.0: 깨우기·일정·안내·따라가기·가져오기)

Action = Literal["go_to", "patrol", "clean", "dock", "status", "wake", "cancel_wake", "brief", "guide", "follow",
                 "look", "fetch", "manipulate", "unknown"]
Place = Literal["living_room", "kitchen", "bedroom", "entrance", "dock",
                "all", "unknown", "none"]

# 실행할 수 있는 동작 (manipulate는 로봇 몸에 팔이 없어 거절. 가져오기 fetch는 주방 작업대의 팔이 실어 준다)
SUPPORTED = {"go_to", "patrol", "clean", "dock", "status", "wake", "cancel_wake", "brief", "guide", "follow", "look", "fetch", "sleep"}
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
      "dock": "충전소", "all": "집 전체", "counter": "주방 작업대", "start": "부르신 곳",
      "bathroom": "화장실", "extinguisher": "소화기", "outside": "집 밖"}
FROM = {"living_room": "거실에서", "kitchen": "(주방|부엌)에서", "bedroom": "(침실|방)에서", "entrance": "(현관|입구)에서", "bathroom": "(화장실|욕실)에서"}


QUICK = [("checkin", r"안부.{0,6}(확인|살|봐|보)|(잘|무사히|별일 ?없이) ?(있|계시|계신|지내)\S* ?(좀 |한번 )?(가서 )?(보|봐|확인|살)|쓰러졌는지|쓰러진 ?(사람|분)"),
         ("why", r"길(을|로)? ?왜|왜 ?.{0,8}(길|그쪽|이쪽|그리|그렇게|돌아|골랐)|왜 .{0,14}(갔|왔)|이유(가|를|는|도)? ?(좀 ?)?(뭐|무|말|알려|설명|궁금)"),
         ("temp", r"온도|몇 ?도(?! ?와)|덥|더운|더워|춥|추운|추워")]


PLACE_WORDS = {"living_room": "거실|리빙룸", "kitchen": "주방|부엌|키친", "bedroom": "침실|안방|방", "entrance": "현관|입구"}
BATH = "화장실|욕실|세면실"


def quick_room(text):
    """불이 났다는 말에 나온 방 (없으면 none)"""
    return next((k for k, w in {"kitchen": "주방|부엌|가스", "living_room": "거실|텔레비전|티비", "bedroom": "침실|안방"}.items() if re.search(w, text)), "none")


def quick(text):
    """LLM에 묻지 않고 바로 아는 말. 불이 났거나 도와 달라는 말은 LLM을 기다릴 수 없고, 나머지는 새로 생긴 기능이라 시험을 마친 프롬프트를 건드리지 않으려고 여기 둔다"""
    a, place, items = care.shout(text), "none", fetch.items_in(text)
    if not a and when.off_to_bed(text):
        return bedtime(text)
    if not a and "bathroom" in skills.PLACES and re.search(care.BATH_NOW, text) and not re.search(ROUND + "|가져|갖다", text):
        a, place = "guide", "bathroom"                   # "화장실 급해"
    elif not a and (items == ["cup"] and re.search(r"물 ?(좀|한|을|도|가|갖|주|줘)", text) or not items and re.search(care.THIRSTY, text)) and not care.place_in(text) and not re.search("기 ?전|나면|면 ", text):
        a, items = "fetch", ["cup"]                      # "목말라", "물 좀 줘"
    elif not a and re.search(r"^(응 |네 |어 )?(잘 |방금 |내가 )?(받았|가져갔|꺼냈)(어|어요|다|습니다)[.! ]*$", text):
        a = "received"
    a = a or next((a for a, w in QUICK if re.search(w, text)), None)
    if a is None:
        return None
    order = {"schema_version": "1.0", "intent": "home", "steps": [(a, place)], "missing": [], "question": "", "feasible": True, "reason": "", "tokens": 0}
    if a == "fetch":
        order["items"] = items
    log("understand", text=text, order=order, latency_ms=0, tokens=0)
    return order


WAKE = r"((에|쯤|때|뒤|후)\S* ?)?(꼭 |좀 )?\S*깨(워|우)\S*( ?(줘|주세요|줄래|줄 수 있\S*|주라|줘야 \S+))?|알람\S* ?(좀 )?(맞춰|맞추|설정)\S*( ?(줘|주세요|해 ?줘))?"
HUSH = r"조용히 ?(좀 )?(해|있어|하고 있어)?( ?(줘|주세요|줄래))?"


def bedtime(text):
    """자겠다는 말: 깨울 시각이 들어 있으면 알람을 맞추고, 충전소에서 기다린다. 다른 부탁이 섞여 있으면 None(LLM이 읽고, 자는 것은 understand가 붙인다)"""
    if re.search(r"깨우지|안 ?깨|취소", text):
        return None
    rest = re.sub(HUSH, "", re.sub(WAKE, "", text))
    if re.search(r"(줘|주세요|줄래|주라|줄 수|꺼|켜|따라|안내|데려|가져|갖다|청소|순찰|찾아|닫아|잠가|알려)", rest):
        return None
    t, wake = when.parse(text), bool(re.search("깨워|깨우|알람", text))
    order = {"schema_version": "1.0", "intent": "home", "steps": [("wake", "none")] * (wake or t is not None) + [("sleep", "none")],
             "missing": [], "question": "", "feasible": True, "reason": "", "tokens": 0}
    if t:
        order.update(when=t.isoformat(), every=when.every(text))
    elif wake:
        order.update(missing=["시각"], question="몇 시에 깨워 드릴까요?")
    log("understand", text=text, order=order, latency_ms=0, tokens=0)
    return order


ROUND = r"청소|닦|쓸|치워|치우|먼지|순찰|둘러|돌아|돌고|돌자|바퀴|찾|탐색|수색|확인|점검|살펴|훑|들러|들렀|다녀|구경|지켜|봐"      # 순찰이나 청소로 볼 수 있는 말

ELSEWHERE = r"화장실|욕실|세탁실|다용도실|베란다|발코니|옥상|지붕|다락|지하|차고|주차장|서재|옷방|아기방|이층|2층|옆집|병원|마트|가게|학교|회사"      # 집 지도에 없는 곳


def elsewhere(text):
    """집 지도에 없는 곳을 말했는가. 화장실은 마당이 있는 집(home)에만 있다"""
    return re.search(ELSEWHERE, re.sub(BATH, "", text) if "bathroom" in skills.PLACES else text)


def bathroom(steps, text):
    """LLM에게 준 장소 목록에는 화장실이 없어 unknown이나 none으로 적는다. 목록에 넣으면 시험을 마친 프롬프트가 바뀌므로 여기서 채운다"""
    if "bathroom" not in skills.PLACES or not re.search(BATH, text) or elsewhere(text):
        return steps
    if not re.search("청소|닦|순찰|둘러|돌아|돌고|찾|점검|확인|살펴|구경|봐", text):
        steps = [("go_to" if a == "patrol" else a, p) for a, p in steps]         # "화장실 들렀다가 거실로 가"
    far = [(a, "bathroom" if p in ("unknown", "none", "all") and a in ("go_to", "guide", "clean", "patrol") else p) for a, p in steps]
    if re.search(rf"({BATH})(으로|로|에)(?!서)", text):
        far = [(a, "bathroom" if a == "fetch" and p in ("unknown", "none") else p) for a, p in far]
    return far


def tidy(steps, text):
    """LLM이 덤으로 붙인 것을 말과 맞춰 걸러 낸다"""
    if not re.search(ROUND, text):                    # "장난감 정리해 줘", "불고기 만들어 줘": 돌아다니라는 말이 아니다
        steps = [("unknown", "none") if s in ("patrol", "clean") else (s, p) for s, p in steps]
    if elsewhere(text):                               # "화장실 청소해 줘": 어디냐고 되묻지 않고 없는 곳이라고 한다
        steps = [(s, "unknown") if s in ("go_to", "guide", "clean", "patrol") and p in ("none", "all") else (s, p) for s, p in steps]
    does = [a for a, _ in steps]
    if fetch.items_in(text) and re.search(r"(컵|머그|물잔|약통|약병|약|리모[컨콘])\S* ?(좀|하나|하나만)? ?(이리 ?)?(줘|주세요|줄래|줄 수|주라)", text):
        steps = [("fetch", "none") if a == "manipulate" else (a, p) for a, p in steps]        # "컵 좀 줘"는 집기가 아니라 가져다주기다
    if "fetch" in does and re.search("가져|갖다|갖고", text):
        steps = [s for s in steps if s[0] != "manipulate"]
    steps = [(a, "none") if a == "fetch" and p in PLACE_WORDS and not re.search(PLACE_WORDS[p], text) else (a, p) for a, p in steps]      # 말하지 않은 곳
    to = [p for p, w in PLACE_WORDS.items() if re.search(rf"({w})(으로|로|에)(?!서)", text)]
    if len(to) == 1:                                                                         # "컵이랑 리모컨 거실로 가져다줘"
        steps = [(a, to[0]) if a == "fetch" and p == "none" else (a, p) for a, p in steps]
    if "fetch" in does and re.search("가져|갖다|갖고", text) and len(steps) > 1:
        steps = [s for s in steps if s[0] != "unknown"]                                      # "리모컨 어디 뒀지? 가져다줘"의 앞부분
    steps = [s for k, s in enumerate(steps) if not (s[0] == "go_to" and ("fetch", s[1]) in steps[:k] and s[1] in PLACE_WORDS)]      # "약통 거실로 부탁해": 가져가면 이미 거실이다
    if re.search("충전하(고|러|면|자|게|는)|충전해", text) and {a for a, _ in steps} <= {"status", "unknown"}:
        steps = [("dock", "dock")]                                                          # "배터리 없으면 충전하고 있어"
    if "go_to" in does and re.search("기다|대기|있어", text):
        steps = [s for s in steps if s[0] not in ("unknown", "status")]                      # "현관에 가서 기다려": 가면 그 자리에 서 있다
    steps = [s for k, s in enumerate(steps) if not (s[0] == "go_to" and ("patrol", s[1]) in steps[:k] and s[1] not in ("none", "all"))]      # "돌아보고 와": 이미 간 곳
    if re.search("찾|탐색", text) and not elsewhere(text):
        steps = [(a, "all") if a == "patrol" and p == "unknown" else (a, p) for a, p in steps]        # "어디 있는지 찾아봐"
    if "wake" in does and "깨워" in text:
        steps = [s for s in steps if s[0] != "unknown"]                                      # "30분만 잘게, 그때 깨워 줘"의 앞부분
    return steps


SIMPLE = [("cancel_wake", r"알람.*(취소|꺼|지워|없애)|안 ?깨워|깨우지 ?마"), ("wake", r"깨워|깨우|알람"), ("guide", r"안내|데려|데리고"), ("follow", r"따라(와|다녀|오)"),
          ("fetch", r"가져|갖다|갖고|줘|주세요"), ("brief", r"일정|할 ?일|약속|스케줄"), ("look", r"주변|뭐가? ?있|앞에"), ("status", r"어디(야|예요|에요|있| 있)|상태"),
          ("dock", r"충전"), ("clean", r"청소|닦아|쓸어"), ("patrol", r"순찰|둘러|바퀴"), ("go_to", r"가|와|오")]


def simple(text):
    """Ollama가 꺼져 있을 때: 쉬운 말 한 가지만 낱말로 알아듣는다"""
    for a, w in SIMPLE:
        if not re.search(w, text) or a == "fetch" and not fetch.items_in(text):
            continue
        place = "none" if a in NO_PLACE else "dock" if a == "dock" else care.place_in(text) or ("all" if a == "patrol" else "none")
        if a != "go_to" or place != "none":
            return [Step.model_construct(action=a, place=place)]
    return [Step.model_construct(action="unknown", place="none")]


def understand(text):
    if order := quick(text):
        return order
    INFO["prompt_version"] = PROMPT_VERSION
    t0 = time.time()
    down = ""
    try:
        r = agent.chat(MODEL, [{"role": "system", "content": PROMPT},
                               {"role": "user", "content": text}],
                       think=False, options={**OPT, "num_predict": 400}, format=Order.model_json_schema())
        read, wrote = r.prompt_eval_count or 0, r.eval_count or 0
        agent.timed("명령 이해", text, time.time() - t0, r)
        steps = Order.model_validate_json(r.message.content).steps
    except ValidationError:                             # 같은 동작을 끝없이 되풀이하다 400토큰에서 잘렸다(보통 60토큰 안팎). 아래에서 되묻는다
        steps = []
    except Exception as e:                              # Ollama가 꺼졌거나 모델이 없다: 쉬운 말은 낱말로 알아듣는다
        down, read, wrote, steps = f"{type(e).__name__}: {e}", 0, 0, simple(text)
        agent.say(f"  Ollama가 답하지 않아 낱말로만 알아들어요 ({down}). 켜는 법: bash tools/ollama_start.sh")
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
    order["steps"] = tidy(bathroom(order["steps"], text), text)
    if when.off_to_bed(text):                            # "침실로 안내해 줘, 이제 잘 거야": 부탁을 마친 뒤 충전소에서 기다린다
        todo = [s for s in order["steps"] if s[0] not in ("dock", "status")]
        known = [s for s in todo if s[0] != "unknown"]   # LLM이 "잘 거야"까지 unknown으로 적는다. 부탁한 것보다 적게 알아들었을 때만 못 하는 일로 본다
        asked = len(re.findall("줘|주세요|줄래|주라", re.sub(HUSH, "", text)))
        order["steps"] = (known if len(known) >= asked else todo) + [("sleep", "none")]
    m = re.search(r"(\S+?)(으로|로|까지) *(나를|저를|나|좀)? *(안내|데려)", text)
    if m and ("guide", "none") in order["steps"] and m[1] not in ("저기", "거기", "여기", "어디", "저쪽", "그쪽"):
        order["steps"] = [("guide", "unknown") if s == ("guide", "none") else s for s in order["steps"]]
    things = fetch.items_in(text)
    if things and re.search("(가져|갖고|갖다) *(와|오|다|줘)", text) and not re.search("치우|치워|옮|놓|버리|버려|정리|넣", text):
        order["steps"] = [("fetch", "none") if a == "manipulate" else (a, p) for a, p in order["steps"]]      # "리모컨 가져와"를 물건 옮기기로 볼 때가 있다
    if sum(a == "fetch" for a, _ in order["steps"]) == 1 and len(things) > 1:      # 하나씩 가져온다: 두 번 다녀온다 (약과 컵은 planner.pair가 한 번으로 묶는다)
        k = next(i for i, (a, _) in enumerate(order["steps"]) if a == "fetch")
        order["steps"][k:k + 1] = [order["steps"][k]] * len(things)

    actions = [a for a, _ in order["steps"]]
    places = [p for _, p in order["steps"]]
    if not order["steps"]:
        order["missing"] = ["할 일"]
        order["question"] = "무엇을 할까요? 예: 주방으로 가 줘"
    elif "unknown" in actions:
        order.update(feasible=False, reason="지금은 말을 이해하는 프로그램(Ollama)이 꺼져 있어서 쉬운 말만 알아들어요. 주방으로 가 줘처럼 짧게 말해 주세요." if down else "할 수 없는 동작이에요.")
    elif "manipulate" in actions:
        hand = (skills.robot.arm_state() or {}).get("hand") if skills.robot and hasattr(skills.robot, "arm_state") else False
        order.update(feasible=False, reason=("물건을 다른 곳으로 옮기거나 치우는 일은 아직 할 수 없어요. " if hand else "이 로봇에는 팔이 없어 물건을 집거나 옮길 수 없어요. ") +
                                            "주방 작업대의 컵, 약통, 리모컨은 '컵 가져다줘'처럼 말하면 가져와요.")
    elif "fetch" in actions and not things and fetch.other_thing(text):
        order.update(feasible=False, reason="가져올 수 있는 것은 주방 작업대의 컵, 약통, 리모컨뿐이에요.")
    elif "unknown" in places:
        order.update(feasible=False, reason="장소 목록에 없는 곳이에요.")
    elif any(a == "go_to" and p in ("none", "all") for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = f"어디로 갈까요? ({skills.rooms(('현관', '충전소'))})"
    elif any(a == "guide" and p in ("none", "all") for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = f"어디로 안내할까요? ({skills.rooms(('현관', '충전소'))})"
    elif "fetch" in actions and len(things) < actions.count("fetch"):
        order["missing"] = ["물건"]
        order["question"] = "무엇을 가져올까요? (컵, 약통, 리모컨)"
    elif "wake" in actions and not (t := when.parse(text)):
        order["missing"] = ["시각"]
        order["question"] = "몇 시에 깨워 드릴까요?"
    elif any(a == "clean" and p == "none" for a, p in order["steps"]):
        order["missing"] = ["장소"]
        order["question"] = f"어디를 청소할까요? ({skills.rooms(('집 전체',))})"
    elif any(a not in SUPPORTED for a in actions):
        name = next(a for a in actions if a not in SUPPORTED)
        order.update(feasible=False, reason=f"{name}은 이 로봇이 할 수 없는 동작이에요.")

    if "wake" in actions and order["feasible"] and not order["missing"]:
        order.update(when=t.isoformat(), every=when.every(text))
    if "fetch" in actions:
        order["items"] = things
    if "brief" in actions:
        order["day"] = (datetime.now().date() + timedelta(days=2 if "모레" in text else 1 if "내일" in text else 0)).isoformat()

    log("understand", text=text, order=order,
        latency_ms=int((time.time() - t0) * 1000),
        tokens=read + wrote)
    order["tokens"] = read + wrote     # 실험용 (기록에는 위에서 남겼다)
    return order
