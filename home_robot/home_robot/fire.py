"""화재 대응 스킬: 알리기 -> 예행연습으로 순서 정하기 -> 대피 안내 -> 소화기 -> 확인.

skills.py와 같은 약속: 결과는 "성공: ..." 또는 "실패(코드): ...". 껐는지는 머리의 열화상 센서로 판정한다.
불은 LLM이 판단하지 않는다. 온도 센서의 경보(fire_model.Watch)와 아래 코드만으로 끝까지 간다.

로봇이 끄러 가는 것은 작은 불일 때뿐이다. 소방청의 안내("불나면 대피 먼저")대로 사람을 먼저 데리고 나가고,
나가는 문을 등지고 서며, 소화기 하나로 안 꺼지면 물러난다. 119 신고는 흉내만 낸다(실제로 전화하지 않는다).
robot에 더 필요한 것: temps, growth, thermal, spray, turn, person_at, field, map, brain, arm_state, arm
"""
import math

import yaml

from . import assist, fetch, rehearse, skills
from . import fire_model as fm
from .agent import log
from .paths import config_dir

HOT, WARM = 150.0, 45.0         # 불꽃으로 보는 온도, 요리 같은 열로 보는 온도 [도]
OUT = 250.0                     # 뿌리는 동안 이 아래로 내려가면 불꽃이 사라진 것이다. 꺼진 자리도 한동안 200도쯤으로 뜨겁다 [도]
COOL = 3.5                      # 불꽃이 안 보인 뒤에도 더 뿌리는 시간 [초]
FULL = 12.0                     # 소화기 하나로 뿌릴 수 있는 시간 [초]
WATCH = 12.0                    # 다시 붙지 않는지 지켜보는 시간 [초]
STAGES = ["알림", "방법 정하기", "대피 안내", "소화기 들기", "불 앞으로", "끄기", "확인"]
last = {}                       # 마지막 화재 대응의 기록 (상황판, 점검)


def home():
    return yaml.safe_load(open(config_dir() / "house.yaml", encoding="utf-8"))


def stage(name, note=""):
    k = STAGES.index(name)
    last["stage"] = name
    last.setdefault("times", {})[name] = round(skills.robot.now() - last["t0"], 1)
    skip = last.setdefault("skip", [])
    skills.robot.brain(steps=[{"text": s, "state": "skip" if s in skip else "done" if i < k else "now" if i == k else "todo", "note": note if i == k else ""}
                              for i, s in enumerate(STAGES)], fire={k: v for k, v in last.items() if k != "skip"})


def site_in(room):
    return next((s for s, v in fm.SITES.items() if v[0] == room), None)


def far(a, b):
    """두 점 사이 길의 길이"""
    f = skills.robot.field
    p = rehearse.route(f, a, b, 0.6, 4.0) if f is not None else None
    return rehearse.length(p) if p is not None else 1.4 * math.dist(a, b)


def spot(site, q):
    """불을 끌 자리: 불이 보이고, 열이 견딜 만하고, 나가는 문에서 가까운 곳 (x, y, yaw)"""
    r = skills.robot
    room, x, y, _ = fm.SITES[site]
    near, out = max(1.9, float(fm.keep_off(q)) + 0.4), skills.target(home()["fire"]["exit"])
    if r.field is None:
        return x, y - near, math.pi / 2
    best = None
    for k in range(36):
        for d in (near, near + 0.3, near + 0.6):
            a = k * math.pi / 18
            px, py = x + d * math.cos(a), y + d * math.sin(a)
            if d > 3.2 or fm.room_of(px, py) != room or r.field.clear(px, py) < 0.45 or not r.map.open_line((px, py), (x, y), 0.8):
                continue
            c = far((out["x"], out["y"]), (px, py)) + 2.0 * (d - near)
            if best is None or c < best[0]:
                best = c, px, py
    return best and (best[1], best[2], math.atan2(y - best[2], x - best[1]))


def decide(room, person, me):
    """예행연습으로 순서를 정한다"""
    r, site, conf = skills.robot, site_in(room), home()
    q, alpha = r.growth(room, site) if site else (30.0, fm.ALPHA["medium"])
    if "born" in last:
        alpha = last["alpha"]                       # 자라는 빠르기는 경보가 울릴 때 가장 잘 보인다
    last.setdefault("born", r.now() - math.sqrt(max(q, 1.0) / alpha))
    ext, out, at = skills.target("extinguisher"), skills.target(conf["fire"]["exit"]), fm.SITES[site][1:3] if site else fm.ROOMS[room][2]
    e, o = (ext["x"], ext["y"]), (out["x"], out["y"])
    legs = {"to_ext": far(me, e), "ext_fire": max(0.0, far(e, at) - 1.9), "exit_ext": far(o, e)}
    if person:
        legs.update(to_person=max(0.0, math.dist(me, person) - 1.0) and far(me, person), person_exit=far(person, o))
    plan = rehearse.blaze(q, alpha, legs, bool(person), conf["person"]["needs_guide"], bool(person) and fm.room_of(*person) == room,
                          r.now() - last["born"])
    last.update(q=round(q, 1), alpha=round(alpha, 4), pick=plan["pick"])
    r.brain(rehearsal=plan)
    r.note("rehearsal", plan)
    return plan


def reach(place):
    """급한 이동. 막히면 비켜 달라고 하고 세 번까지 다시 간다"""
    for k in range(3):
        got = skills.go_to(place)
        if got.startswith("성공") or not any(c in got for c in ("(OBSTACLE_STOP)", "(PERSON_BLOCKS)", "(NAV_FAILED)", "(TIMEOUT)")):
            break
        skills.robot.tell("지나갈게요. 길을 비켜 주세요.", volume=100, wait=True)
    return got


def fetch_extinguisher():
    r = skills.robot
    st = r.arm_state()
    if st is None:
        return "실패(NO_ARM): 로봇 팔이 켜져 있지 않아 소화기를 들 수 없어요."
    if st["tray"] == "extinguisher":
        return ""
    if st["tray"]:
        r.arm("drop", st["tray"], 5.0)              # 급하니 들고 있던 것은 바닥에 내려놓는다
    near = False
    for _ in range(3):
        if not near and (got := reach("extinguisher")).startswith("실패"):
            return got
        code, detail = r.arm("load", "extinguisher", 60.0)
        if code == "OK":
            return ""
        near = fetch.restand(code, detail)
    return f"실패({code}): 소화기를 들지 못했어요({detail})."


def put_out(site):
    """겨누고 뿌린다. 불꽃이 사라졌으면 ''. 사라진 뒤에도 COOL초 더 뿌리고, 소화제가 먼저 떨어지면 거기서 그친다(다시 붙는지는 fight가 지켜본다)"""
    r, used, calm = skills.robot, FULL - last.get("agent", FULL), 0.0          # 다시 붙은 불에는 남은 소화제만큼만 뿌린다
    r.arm("aim", None, 10.0)
    r.turn()
    t = r.now()
    while used < FULL:
        if blocked := skills.stopped():
            r.spray(False)
            return blocked
        r.spray(True)
        r.turn(brief=True)                          # 뿌리는 동안에도 가장 뜨거운 쪽을 따라간다
        dt, t = r.now() - t, r.now()
        used += dt
        calm = calm + dt if r.thermal()[0] < OUT else 0.0
        last["agent"] = round(max(0.0, FULL - used), 1)
        if calm > COOL:
            break
    r.spray(False)
    return "" if calm > 0 else "실패(FIRE_LEFT): 소화기를 다 썼지만 불이 꺼지지 않았어요."


def fight(room, site):
    r, conf = skills.robot, home()["fire"]
    stage("소화기 들기")
    if fail := fetch_extinguisher():
        return fail
    q = r.growth(room, site)[0]
    if q > conf["give_up_kw"] or r.temps().get(room, 0) > conf["give_up_temp"]:
        return f"실패(TOO_BIG): 불이 커져서(약 {q:.0f} kW, 방 온도 {r.temps().get(room, 0):.0f}도) 들어가지 않았어요."
    stage("불 앞으로")
    to = spot(site, q)
    if to is None:
        return "실패(TOO_BIG): 안전하게 다가갈 자리가 없어요."
    limit = skills.travel(r.pose()[:2], to[:2]) / skills.SPEED + 20
    for _ in range(3):
        code, detail = r.navigate(*to, limit)
        if code not in ("OBSTACLE_STOP", "PERSON_BLOCKS", "NAV_FAILED"):
            break
    if code not in ("SUCCEEDED", "TIMEOUT") or math.dist(r.pose()[:2], to[:2]) > 0.5:
        return skills.nav_failure(code, detail, "hallway", limit)
    r.wait_heat(2.0)
    hot, _ = r.thermal()
    if hot < WARM:
        r.turn(search=True)
        hot, _ = r.thermal()
    if hot < HOT:
        last["false"] = True
        stage("확인", "불꽃이 없음")
        r.tell(f"불꽃은 보이지 않아요. {fm.SITE_KO[site]} 쪽이 {hot:.0f}도예요. 요리하는 열 같아요. 놀라셨죠, 괜찮아요.", volume=90, wait=True)
        return "성공: 가서 보니 불꽃이 없었어요. 요리하는 열로 판단했어요."
    for k in range(2):
        stage("끄기", f"불꽃 {hot:.0f}도")
        r.tell("불을 끌게요. 가까이 오지 마세요." if k == 0 else "다시 붙었어요. 한 번 더 끌게요.", volume=100)
        if fail := put_out(site):
            return fail
        stage("확인", "다시 붙는지 지켜보는 중")
        end, again = r.now() + WATCH, False
        while r.now() < end and not again:
            if blocked := skills.stopped():
                return blocked
            r.wait_heat(0.5)
            again = r.thermal()[0] > 2 * HOT
        if not again:
            return ""
        if last["agent"] <= 0:
            break
    return "실패(FIRE_LEFT): 껐지만 다시 붙었어요."


def lead_out(person, why="불이 났어요. 물건은 두고"):
    """사람을 집 밖으로 데리고 나간다"""
    r, out = skills.robot, home()["fire"]["exit"]
    if math.dist(r.pose()[:2], person) > 1.6:
        me = r.pose()[:2]
        d = math.dist(me, person)
        k = max(0.0, (d - 0.9) / d)
        p = rehearse.route(r.field, me, person, 0.6, 4.0) if r.field is not None else None
        near = next((tuple(v) for v in p[::-1] if math.dist(v, person) > 0.9), me) if p is not None else (me[0] + k * (person[0] - me[0]), me[1] + k * (person[1] - me[1]))
        r.navigate(*near, math.atan2(person[1] - near[1], person[0] - near[0]), 60.0)
    r.tell(f"{why} 저를 따라오세요. 밖으로 안내할게요.", volume=100)
    return assist.guide_to(out)


def respond(room: str) -> str:
    """불이 났을 때: 알리고, 사람을 대피시키고, 작은 불이면 끈다."""
    r = skills.robot
    if room not in fm.ROOMS or room == "none":      # "불이야"라고 말로 들었다: 가장 더운 방으로 본다
        t = r.temps()
        room = max(t, key=t.get) if t else "kitchen"
    ko, site, conf = skills.ko(room), site_in(room), home()
    last.clear()
    last.update(t0=r.now(), room=room, site=site, temp=r.temps().get(room), on=True)
    stage("알림")
    r.tell(f"불이 난 것 같아요. {ko} 온도가 {r.temps().get(room, 0):.0f}도예요. 밖으로 나가세요.", volume=100, wait=True)
    r.notice(f"[모의] 119 신고: {ko}에서 불이 난 것으로 보임 (시연이라 실제로 전화하지 않음)")
    stage("방법 정하기")
    r.meet()                                        # 바로 뒤에 서 있을 수도 있다: 곁부터 돌아본다
    person = r.person_at(sure=True)                 # 의자 다리를 사람으로 알고 데리러 가면 1분을 잃는다
    plan = decide(room, person, r.pose()[:2])
    pick = plan["pick"]
    w = plan["ways"][pick]
    log("fire_plan", person=person, pick=pick, ways=plan["ways"])
    r.tell(f"머릿속으로 {w['n']}번씩 해 봤어요. {w['name']}가 가장 안전해요.", volume=90)
    led = ""
    if pick in ("evacuate", "leave"):
        stage("대피 안내")
        led = lead_out(person)
        if any(c in led for c in ("(NO_PERSON)", "(PERSON_LOST)", "(NAV_FAILED)", "(TIMEOUT)", "(OBSTACLE_STOP)", "(PERSON_BLOCKS)")):      # 부르는 소리를 듣고 가까이 왔을 수 있다: 둘러보고 한 번 더
            r.meet()
            led = lead_out(r.person_at(sure=True) or person)
        if "(E_STOP)" in led or "(SAFETY_STOP)" in led:
            return led
        last["led"] = led.startswith("성공")
        log("fire_lead", result=led, person=r.person_at())
        r.tell("여기 계세요. 집 안으로 들어가지 마세요." if last["led"] else "밖으로 나가 주세요.", volume=100, wait=True)
        plan = decide(room, None, r.pose()[:2])       # 그동안 불이 커졌을 수 있다: 다시 해 본다
    else:
        last["skip"] = ["대피 안내"]
    if site is None or plan["pick"] == "alert":
        last.update(on=False, skip=last.get("skip", []) + ["소화기 들기", "불 앞으로", "끄기"])
        stage("확인", "끄지 않고 물러남")
        if not led:
            reach(conf["fire"]["exit"])
        r.tell("불이 커서 제가 끌 수 없어요. 밖에서 소방관을 기다리세요.", volume=100)
        return f"실패(TOO_BIG): 불이 커서 끄지 않았어요. 대피: {'사람과 함께 나왔어요' if last.get('led') else '알리기만 했어요'}."
    fail = fight(room, site)
    last["on"] = bool(fail) and not fail.startswith("성공")
    if fail.startswith("실패"):
        r.spray(False)
        if "(E_STOP)" in fail or "(SAFETY_STOP)" in fail:
            return fail
        r.tell("제가 끄지 못했어요. 집에서 떨어져 계세요.", volume=100)
        r.arm("stow", None, 10.0)
        reach(conf["fire"]["exit"])
        return fail
    took = r.now() - last["t0"]
    r.arm("stow", None, 10.0)
    r.brain(fire={k: v for k, v in last.items() if k != "skip"})
    after = ""
    if not fail:
        r.tell(f"불을 껐어요. {ko} 창문을 열어 환기해 주세요. 쓴 소화기는 새것으로 바꿔 주세요.", volume=100, wait=True)
        if (person := r.person_at(sure=True)) and not last.get("led") and not last.get("false"):      # 불부터 껐다: 연기가 남아 있으니 이제 사람을 데리고 나간다
            led = lead_out(person, "연기가 남아 있어요.")
            log("fire_lead", result=led, person=r.person_at())
            if "(E_STOP)" in led or "(SAFETY_STOP)" in led:
                return led
            if led.startswith("성공"):
                r.tell("여기 계세요. 연기가 빠질 때까지 집 안으로 들어가지 마세요.", volume=100, wait=True)
            after = " 연기가 남아 사람을 밖으로 데리고 나갔어요." if led.startswith("성공") else " 사람을 밖으로 데리고 나가지는 못했어요."
    if reach("extinguisher").startswith("성공"):
        r.arm("place", "extinguisher", 60.0)
    said = "사람을 밖으로 데리고 나간 뒤 " if last.get("led") else ""
    return fail or f"성공: {said}{ko} {fm.SITE_KO[site]}의 불을 껐어요(경보부터 {took:.0f}초, 남은 소화제 {last.get('agent', 0):.0f}초분). 다시 붙지 않는 것을 확인했어요.{after}"


def house_temperature() -> str:
    """방마다 지금 온도를 말해 준다."""
    t = skills.robot.temps()
    if not t:
        return "실패(NO_SENSOR): 집에 온도 센서가 연결되어 있지 않아요."
    text = ", ".join(f"{skills.ko(k)} {v:.0f}도" for k, v in t.items()) + "예요."
    hot = max(t, key=t.get)
    text += f" {skills.ko(hot)}이 유난히 더워요." if t[hot] - min(t.values()) > 5 else " 이상 없어요."
    skills.robot.tell(text, wait=True)
    return "성공: " + text


def explain() -> str:
    """방금 고른 길이나 방법을 왜 골랐는지 말한다."""
    plan = skills.robot.thought()
    text = plan["why"] if plan else "아직 머릿속으로 미리 해 본 일이 없어요."
    skills.robot.tell(text, wait=True)
    return "성공: " + text
