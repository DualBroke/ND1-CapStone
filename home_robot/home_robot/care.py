"""함께 사는 사람을 위한 일: 약과 물, 급할 때 돕기, 전해 드린 것 기억하기.

약은 두 번 드시면 안 되고 급한 말은 기다리게 할 수 없으므로, 여기서는 LLM을 쓰지 않는다.
  shout("살려 줘")        -> "help"     하던 일을 멈추고 바로 도우러 간다
  reply("나 약 먹었나?")  -> 대답       움직이지 않고 바로 답할 수 있는 말 (다른 일을 하는 중에도)
기록은 logs/care.json에 이 PC에만 남는다(무엇을 언제 전해 드렸는지, 약을 드셨다고 한 때).
"""
import json
import math
import re
from datetime import timedelta

import yaml

from . import skills
from .arm_items import KO
from .demo_time import datetime
from .paths import config_dir, log_dir
from .things import ga
from .when import spoken

# ---------- 말 알아듣기 ----------
FIRE = (r"불(이|은|도)? ?(났|난 ?(것|거|듯|데|모양)|나고|나는|나요|나네|붙었|붙은|붙어|번지|번져|번졌|번진|커지|커졌|옮겨|치솟|타오|타올)|불이야|불길|불꽃(?!놀이)|불똥|스파크|활활|화재"
        r"|연기(가|도)? ?(\S+ )?(나|난|자욱|가득|찼|차|올라|보)|연기 ?냄새|타는 ?(냄새|것 ?같|거 ?같|듯)|탄 ?(내|냄새)|타고 있")
NOT_FIRE = r"나면|났을 때|난다면|훈련|안 났|꺼졌|보험|예방|연습"          # 불이 난 것이 아니라 불에 대한 말
HELP = (r"살려|사람 ?살|도와 ?(줘|주세요|달라)[요!. ]*$|넘어졌|넘어져서|쓰러졌|쓰러질 ?것|미끄러졌|못 ?일어나겠|일어날 ?수가? ?없|숨(이|을|도)? ?(안 ?쉬|못 ?쉬|막|차|가)|숨쉬기"
        r"|가슴(이|도)? ?(너무 |많이 )?(아|답답|조)|어지러|토할 ?것|피(가|도) ?(나|많|안 ?멈)|다쳤|다친 것|119|일일구|구급차|응급"
        r"|(머리|배|허리|다리|무릎|팔|손목|발목|몸|속)(이|가|도)? ?(너무 |많이 |갑자기 |계속 )?아(파|프|픈)")
NOT_HELP = r"면 |으면|프면|훈련|연습|예방|안 ?(아파|다쳤|넘어졌|어지러)|않|괜찮|[할을] ?때|몇 ?번|전에|청소|찾|옮기|치우|드는 ?거|빨래|설거지|했(어|다|는데)\?|번호"      # 급한 일이 아니다
BATH_NOW = r"(화장실|소변|대변|오줌|똥|볼일).{0,8}(가고 ?싶|급|마려|마렵|가야|갈래|갈 ?거)|^.{0,6}(쉬|오줌) ?마려|^.{0,4}볼일 ?좀"
THIRSTY = r"목(이|도)? ?(너무 |좀 |많이 )?(마르|말라|마른|타네|타요)|갈증"
_Y = r"(약|약은|약을|약도|약통|영양제|혈압약|당뇨약)"
_E = r"( ?(벌써|이미|다|방금|아까|잘|챙겨|지금|좀|오늘|아침에|점심에|저녁에|내가|나|제가))*"
ASK_TOOK = re.compile(rf"^.{{0,12}}{_Y}{_E} ?(먹었(나|던가|는지|을까|냐|니|지)|언제 ?먹|먹은 ?(거|건|게) ?(맞|아)|안 ?먹었(나|지)).*$|^.{{0,12}}{_Y}{_E} ?먹었(어|어요|습니까)\?$")
NOT_TOOK = re.compile(rf"^.{{0,12}}{_Y}{_E} ?(안|못|아직 안|아직 못|아직) ?먹었(어|어요|다|는데|습니다)[.! ]*$")
TOOK = re.compile(rf"^.{{0,12}}{_Y}{_E} ?먹었(어|어요|다|습니다|음)[.! ]*$")
ASK_ALARM = re.compile(r"^(지금 |내일 |내 |나 |혹시 )*알람(이|은|을|도)? ?(지금 |내일 |다 |잘 |제대로 )*(몇 ?시|언제|맞춰 ?(져|놨|놓았|뒀|두었|있)|있(어|나|니|지|는지)|되어 ?있|돼 ?있|뭐|확인|알려|설정(돼|되어)).*$")


def is_fire(text):
    return bool(re.search(FIRE, text)) and not re.search(NOT_FIRE, text)


def is_help(text):
    """다쳤거나 도와 달라는 말인가"""
    return bool(re.search(HELP, text)) and not re.search(NOT_HELP, text) and "아파트" not in text


def shout(text):
    """기다릴 수 없는 말: 'fire' | 'help' | ''"""
    return "fire" if is_fire(text) else "help" if is_help(text) else ""


def yes(heard):
    """가져다드릴까요? 같은 물음에 그러라고 했는가. 못 들었거나 애매하면 False"""
    return bool(heard) and not re.search("아니|괜찮|됐|나중|싫|안 |마$|말아|필요 ?없|있어|먹었", heard) and bool(re.search("응|네|예|그래|어|줘|좋|부탁|주세요|갖다|가져|없", heard))


def place_in(text):
    """말에 나온 장소 이름 하나. 없으면 None"""
    if not skills.PLACES:
        skills.load_places()
    found = [(text.index(w), k) for k, p in skills.PLACES.items() for w in p["ko"] if w in text and (len(w) > 1 or re.search(rf"(^| ){w}(이|에|으로|$)", text))]
    return min(found)[1] if found else None


# ---------- 전해 드린 것의 기록 ----------
def conf():
    return yaml.safe_load((config_dir() / "house.yaml").read_text(encoding="utf-8"))


def book():
    try:
        return json.loads((log_dir() / "care.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []


def write(kind, item):
    """kind: given 전해 드림, took 드셨다고 함"""
    rows = (book() + [{"t": datetime.now().isoformat(timespec="seconds"), "kind": kind, "item": item}])[-300:]
    (log_dir() / "care.json").write_text(json.dumps(rows, ensure_ascii=False, indent=0), encoding="utf-8")


def recent(item, hours, kinds=("given", "took")):
    """hours시간 안의 마지막 기록 (시각, kind) 또는 None"""
    now = datetime.now()
    rows = [(datetime.fromisoformat(r["t"]), r["kind"]) for r in book() if r["item"] == item and r["kind"] in kinds]
    rows = [r for r in rows if timedelta(0) <= now - r[0] < timedelta(hours=hours)]
    return max(rows) if rows else None


def dose():
    """다음 약까지 두어야 하는 시간 안에 약을 드렸거나 드셨으면 그 사실 한 문장, 아니면 ''"""
    got = recent("medicine", conf()["medicine"]["gap_hours"])
    if not got:
        return ""
    return f"약은 {spoken(got[0])}에 드셨다고 하셨어요." if got[1] == "took" else f"약통은 {spoken(got[0])}에 이미 가져다드렸어요."


def again(order):
    """약을 또 가져다 달라고 하면 먼저 확인한다. 아니라고 하면 그 일만 뺀다. 뺐으면 그 까닭, 아니면 ''"""
    if "medicine" not in order.get("items", []) or not (why := dose()):
        return ""
    heard = skills.robot.ask(f"{why} 그래도 또 가져다드릴까요?", 30.0)
    if yes(heard):
        return ""
    k = [i for i, (a, _) in enumerate(order["steps"]) if a == "fetch"][order["items"].index("medicine")]
    order["steps"] = [s for i, s in enumerate(order["steps"]) if i != k]
    order["items"] = [x for x in order["items"] if x != "medicine"]
    return why + (" 가져오지 않았어요." if heard else " 대답이 없어서 가져오지 않았어요.")


def request(text):
    """시키는 말로 들리는가. 바쁠 때 들은 혼잣말이나 맞장구("응 알았어")까지 나중에 하려고 적어 두지 않는다"""
    from .hear import VERBS
    return bool(re.search(r"줘|주세요|줄래|주라|줄 ?수|" + "|".join(VERBS[:-4]) + "|" + "|".join(KO.values()), text) or place_in(text))


def reply(text):
    """움직이지 않고 바로 답할 수 있는 말이면 대답, 아니면 None"""
    from . import assist
    text = text.strip()
    if ASK_TOOK.match(text):
        today = [r for r in book() if r["item"] == "medicine" and r["t"][:10] == datetime.now().date().isoformat()]
        took, given = ([spoken(datetime.fromisoformat(r["t"])) for r in today if r["kind"] == k] for k in ("took", "given"))
        if took:
            return f"네, {', '.join(took)}에 드셨다고 하셨어요."
        if given:
            return f"{given[-1]}에 약통을 가져다드렸는데, 드셨다는 말은 못 들었어요. 더 드시기 전에 약통을 확인해 보세요."
        return "오늘 약을 드셨다는 기록은 없어요. 제가 모르게 드셨을 수도 있으니 약통을 확인해 보세요."
    if NOT_TOOK.match(text):
        rows = book()
        if last := recent("medicine", 1, ("took",)):         # 방금 잘못 적은 것을 지운다
            rows = [r for r in rows if not (r["kind"] == "took" and r["t"] == last[0].isoformat(timespec="seconds"))]
            (log_dir() / "care.json").write_text(json.dumps(rows, ensure_ascii=False, indent=0), encoding="utf-8")
        return "네, 아직 안 드신 것으로 알고 있을게요. 약통이 필요하면 약 가져다줘라고 말해 주세요."
    if TOOK.match(text):
        write("took", "medicine")
        return f"네, {spoken(datetime.now())}에 약을 드신 것으로 적어 둘게요."
    if ASK_ALARM.match(text):
        return assist.alarm_list()
    return None


# ---------- 묻고 듣기 ----------
@skills.listening
def ask(question, sec=20, volume=70):
    """소리로 묻고 대답을 듣는다. (들은 말 또는 '', 안전 정지면 실패 문자열)"""
    r = skills.robot
    r.tell(question, volume=volume, ask=True, wait=True)
    end, heard = r.now() + sec, ""
    while r.now() < end and not heard and r.wait_scan():
        if blocked := skills.stopped():
            return "", blocked
        heard = r.hear() or ""
    return heard, ""


def go_near(question="어디 계세요? 거실, 침실처럼 계신 곳을 말씀해 주세요.", volume=85):
    """사람 앞으로 간다. 본 적이 없으면 어디 계신지 묻는다. (갔는가, 실패 문자열)"""
    from . import fetch
    r = skills.robot
    if r.person_at() is None:
        r.meet()                                 # 바로 옆이나 뒤에 계실 수 있다
    if who := r.person_at():
        if math.dist(who, r.pose()[:2]) < 1.3:
            return True, ""
        there, code, detail, limit = fetch.step_up(who)
        return there, "" if there else skills.nav_failure(code, detail, "사람", limit)
    heard, blocked = ask(question, 20, volume)
    if blocked or not (place := place_in(heard)):
        return False, blocked
    got = skills.go_to(place)
    return got.startswith("성공"), got if got.startswith("실패") else ""


# ---------- 약과 물 ----------
def offer_medicine(go: str = "") -> str:
    """오늘 먹을 약이 남아 있으면 가져다줄지 묻고 가져다준다. go가 있으면(약 시간이 됨) 먼저 사람에게 간다."""
    from . import assist, fetch
    r, now = skills.robot, datetime.now()
    st = r.arm_state()
    if st is None or not st.get("ready", True) or not (todo := assist.medicine_due(now, 4 * 60 if go else 2 * 60)) or dose():
        return "성공: 지금 챙겨 드릴 약이 없어요."
    if go:
        there, fail = go_near(assist.time_for(todo) + " 어디 계세요?")
        if fail and any(c in fail for c in ("(E_STOP)", "(SAFETY_STOP)", "(FIRE)")):
            return fail
    heard, blocked = ask((assist.time_for(todo) if go else f"{ga(todo)} 있어요.") + " 약통을 가져다드릴까요?", 20)
    if blocked:
        return blocked
    if re.search("먹었", heard) and not re.search("안|못", heard):
        write("took", "medicine")
        return "성공: 약을 이미 드셨다고 해서 적어 두었어요."
    if not yes(heard):
        return "성공: 약은 나중에 드시겠다고 했어요." if heard else "성공: 약을 가져다드릴지 여쭸지만 대답이 없었어요."
    here = r.pose()
    r.tell("네, 바로 가져올게요.")
    skills.VIA["start"] = {"ko": ["부르신 곳"], "x": here[0], "y": here[1], "yaw": here[2]}
    for step in (lambda: skills.go_to("counter"), lambda: fetch.load_item("medicine"), lambda: fetch.bring("start"), lambda: fetch.hand_over("medicine")):
        if (got := step()).startswith("실패"):
            return got
    if "안 받으셔서" in got:
        return got
    water = offer_water("start")
    return water if water.startswith("실패") else "성공: 약통을 전해 드렸어요. " + water.split(": ", 1)[1]


def offer_water(place: str = "start") -> str:
    """약을 전해 준 뒤 물컵도 필요한지 묻고 가져다준다."""
    from . import fetch
    full = conf()["water"]["cup"]
    if not recent("medicine", 0.3, ("given",)):
        return "성공: "                          # 약을 받지 않으셨다
    if got := recent("cup", 0.5, ("given",)):
        return f"성공: 물컵은 {spoken(got[0])}에 가져다드렸어요."
    heard, blocked = ask("물도 가져다드릴까요?" if full else "빈 컵이라도 가져다드릴까요? 저는 물을 따를 수 없어요.", 15)
    if blocked:
        return blocked
    if not yes(heard):
        return "성공: 물은 괜찮다고 하셨어요." if heard else "성공: 물이 필요한지 여쭸지만 대답이 없었어요."
    skills.robot.tell("네, 금방 가져올게요. " + ("약은 물이 오면 드세요." if full else ""))
    for step in (lambda: skills.go_to("counter"), lambda: fetch.load_item("cup"), lambda: fetch.bring(place), lambda: fetch.hand_over("cup")):
        if (got := step()).startswith("실패"):
            return got
    return got if "안 받으셔서" in got else f"성공: {'물컵' if full else '빈 컵'}도 전해 드렸어요."


# ---------- 급할 때 ----------
def help_me(said: str = "") -> str:
    """넘어졌거나 아프다는 말을 들었을 때: 알림을 띄우고, 사람 곁으로 가서 괜찮은지 확인한다."""
    r = skills.robot
    r.notice(f"[모의] 보호자 알림: \"{said}\"라고 말씀하셨어요 (시연이라 실제로 연락하지 않음)")
    r.tell("괜찮으세요? 억지로 움직이지 마세요. 지금 갈게요.", volume=100, wait=True)
    near, fail = go_near("어디 계세요? 거실, 침실처럼 말씀해 주세요.", 100)
    if "(FIRE)" in fail:
        return fail
    if not near and not fail:                    # 대답이 없다: 방마다 가서 불러 본다
        for place in ("living_room", "bedroom", "kitchen") + (("bathroom",) if "bathroom" in skills.PLACES else ()):
            if (got := skills.go_to(place)).startswith("실패"):
                if skills.stopped():
                    fail = got
                    break
                continue
            r.meet()
            if r.person_at(sure=True):
                near = go_near()[0]
                break
            heard, fail = ask(f"{skills.ko(place)}에 왔어요. 여기 계세요?", 6, 100)
            if fail or heard:
                near = bool(heard)
                break
    call = "많이 아프거나 숨쉬기 힘들면 119에 전화하세요. 저는 전화를 걸 수 없어요."
    if skills.stopped():                         # 멈춰 있으라고 한 상태: 말로라도 돕는다
        r.tell(f"저는 지금 멈춘 상태라 갈 수 없어요. 재개라고 말하면 갈게요. {call}", volume=100, wait=True)
        return "실패(E_STOP): 안전 정지 상태라 도우러 가지 못하고 말로만 안내했어요."
    heard, blocked = ask(("옆에 왔어요. " if near else "") + f"{call} 이제 괜찮으세요?", 20, 100)
    if blocked:
        return blocked
    if re.search("괜찮|괜찬|응|네|나아|됐", heard) and not re.search("안 ?괜찮|아니|못|아파", heard):
        r.notice("[알림] 괜찮다고 하셨어요. 그래도 한번 확인해 주세요.")
        r.tell("다행이에요. 천천히 움직이세요. 필요하면 바로 불러 주세요.", wait=True)
        return "성공: 곁에 가서 괜찮다는 대답을 들었어요."
    r.notice("[모의] 보호자 알림: " + (f"괜찮은지 묻자 \"{heard}\"라고 하셨어요." if heard else "괜찮은지 물었지만 대답이 없어요.") + " 바로 확인이 필요해요 (실제로 연락하지 않음)")
    r.tell("화면에 급한 알림을 띄웠어요. 근처에 사람이 있으면 불러 주세요. 저는 여기 있을게요.", volume=100, wait=True)
    return ("실패(NEED_HELP): " + ("아직 괜찮지 않다고 하셨어요." if heard else "대답이 없어요.") + (" 곁에서 기다리고 있어요." if near else " 계신 곳을 찾지 못했어요.") + " 다른 분이 바로 확인해 주세요.")
