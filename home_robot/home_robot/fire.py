"""화재 대응 스킬: 알리기 -> 예행연습으로 순서 정하기 -> 대피 안내 -> 소화기 -> 확인.

skills.py와 같은 약속: 결과는 "성공: ..." 또는 "실패(코드): ...". 껐는지는 머리의 열화상 센서로 판정한다.
불은 LLM이 판단하지 않는다. 온도 센서의 경보(fire_model.Watch)와 아래 코드만으로 끝까지 간다.

로봇이 끄러 가는 것은 작은 불일 때뿐이다. 소방청의 안내("불나면 대피 먼저")대로 사람을 먼저 데리고 나가고,
나가는 문을 등지고 서며, 소화기 하나로 안 꺼지면 물러난다. 119 신고는 흉내만 낸다(실제로 전화하지 않는다).

소화기는 로봇용으로 고친 것을 쓴다고 정했다. 손가락 두 개로 집기만 하는 손으로는 안전핀을 뽑고 레버를 누르며 호스까지 잡을 수 없기 때문이다.
  - 레버 대신 전자 밸브: 로봇이 무선으로 열고 닫는다(/robot/spray). 안전핀 대신 받침에서 들려야 잠금이 풀린다
  - 호스 대신 손잡이에 고정한 노즐: 팔은 집어 들고 몸으로 겨누기만 한다
  - 밸브가 상태와 남은 양을 알려 준다(/extinguisher/state). 답이 없거나 비었으면 가지러 가지 않고 물러난다
robot에 더 필요한 것: temps, growth, thermal, spray, valve, turn, person_at, field, map, brain, arm_state, arm
"""
import math

import yaml

from . import assist, fall, fetch, rehearse, skills
from . import fire_model as fm
from .agent import log
from .demo_time import datetime
from .paths import config_dir
from .when import spoken

HOT, WARM = 150.0, 45.0         # 불꽃으로 보는 온도, 요리 같은 열로 보는 온도 [도]
OUT = 250.0                     # 뿌리는 동안 이 아래로 내려가면 불꽃이 사라진 것이다. 꺼진 자리도 한동안 200도쯤으로 뜨겁다 [도]
COOL = 3.5                      # 불꽃이 안 보인 뒤에도 더 뿌리는 시간 [초]
FULL = 12.0                     # 소화기 하나로 뿌릴 수 있는 시간 [초]
WATCH = 12.0                    # 다시 붙지 않는지 지켜보는 시간 [초]
STAGES = ["알리고 119 신고 (모의)", "방법 정하기", "대피 안내", "소화기 들기", "불 앞으로", "끄기", "다시 붙는지 확인", "소화기 갖다 놓기", "상황 설명"]
CHECK = STAGES[6]
EMPTY = 3.0                     # 소화제가 이보다 적게 남았으면 들고 가지 않는다 [초]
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


def call(text):
    """119 신고(모의): 내용을 화면에 띄우고 적어 둔다. 전화는 걸지 않는다. 상황이 바뀔 때마다 이어서 알린다"""
    calls = last.setdefault("calls", [])
    skills.robot.notice(f"[모의] 119 {'추가 신고' if calls else '신고'}: {text} (시연이라 실제로 전화하지 않음)")
    calls.append([round(skills.robot.now() - last["t0"], 1), text])
    log("emergency", text=text)


def minutes(sec):
    return f"{int(sec // 60)}분 {int(sec % 60)}초" if sec >= 60 else f"{sec:.0f}초"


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


def unusable():
    """소화기의 밸브에게 물어본다. 쓸 수 있으면 ''"""
    v = skills.robot.valve()
    if v is None:
        return "실패(NO_AGENT): 소화기의 밸브가 답하지 않아요. 고장 난 것 같아요."
    last.setdefault("agent", round(v["left"], 1))
    return f"실패(NO_AGENT): 소화기에 소화제가 {v['left']:.0f}초분밖에 없어요." if v["left"] < EMPTY else ""


def put_out(site):
    """겨누고 뿌린다. 불꽃이 사라졌으면 ''. 사라진 뒤에도 COOL초 더 뿌리고, 소화제가 먼저 떨어지면 거기서 그친다(다시 붙는지는 fight가 지켜본다)"""
    r, used, calm = skills.robot, FULL - last.get("agent", FULL), 0.0          # 다시 붙은 불에는 남은 소화제만큼만 뿌린다
    r.arm("aim", None, 10.0)
    r.turn()
    t = t0 = r.now()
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
        if r.now() - t0 > 1.5 and not (r.valve() or {}).get("open") and used < FULL:
            r.spray(False)
            return "실패(NO_AGENT): 소화기의 밸브가 열리지 않아요."
        if calm > COOL:
            break
    r.spray(False)
    return "" if calm > 0 else "실패(FIRE_LEFT): 소화기를 다 썼지만 불이 꺼지지 않았어요."


def fight(room, site):
    r, conf = skills.robot, home()["fire"]
    stage("소화기 들기")
    if fail := unusable() or fetch_extinguisher():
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
        stage(CHECK, "불꽃이 없음")
        r.tell(f"불꽃은 보이지 않아요. {fm.SITE_KO[site]} 쪽이 {hot:.0f}도예요. 요리하는 열 같아요.", volume=90)
        return "성공: 가서 보니 불꽃이 없었어요. 요리하는 열로 판단했어요."
    for k in range(2):
        stage("끄기", f"불꽃 {hot:.0f}도")
        r.tell("불을 끌게요. 가까이 오지 마세요." if k == 0 else "다시 붙었어요. 한 번 더 끌게요.", volume=100)
        if fail := put_out(site):
            return fail
        last["out"] = round(r.now() - last["t0"], 1)
        stage(CHECK, f"{WATCH:.0f}초 동안 지켜보는 중")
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


def lead_out(person, why="불이 났어요. 물건은 두고", rush="yes"):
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
    got = assist.guide_to(out, rush)
    if got.startswith("성공"):
        last["left"] = r.person_at()                # 집 안을 오가는 동안 가구를 사람으로 잘못 보아도, 설명하러 이 자리로 돌아온다
    return got


def go_beside():
    """대피한 사람 곁으로 간다. 데리고 나간 자리로 먼저 가고, 자리를 모르면 대피할 곳으로 간다. 사람이 곁에 있으면 True"""
    r, out, left = skills.robot, home()["fire"]["exit"], last.get("left")

    def seen():                                     # 데리고 나간 자리에서 3 m 넘게 떨어져 보인 것은 사람이 아니라 집 안의 가구로 본다
        p = r.person_at()
        return p if p and (not left or math.dist(p, left) < 3.0) else left
    who = left or r.person_at(sure=True)
    if not (who and fetch.step_up(who)[0]):
        reach(out)
    if not skills.stopped():
        r.meet()                                    # 그 자리에서 조금 움직였을 수 있다
        if (who := seen()) and math.dist(who, r.pose()[:2]) > 1.3:
            fetch.step_up(who)
    if (who := seen()) and not skills.stopped():
        r.face(*who)
    return bool(who) and math.dist(who, r.pose()[:2]) < 1.6


@skills.listening
def brief(lines):
    """대피한 사람 곁으로 가서 무슨 일이 있었는지 설명하고, 다친 데가 없는지 묻는다"""
    r = skills.robot
    stage("상황 설명")
    near = go_beside()
    for text in lines:
        if skills.stopped():
            return
        r.tell(text, volume=90 if near else 100, wait=True)
    heard, _ = fall.listen("다치거나 숨쉬기 불편한 데는 없으세요?", 15.0, 90)
    last["hurt"] = fall.state(heard) == "hurt"
    if last["hurt"]:
        call(f"대피한 사람이 \"{heard}\"라고 함. 구급차도 필요함.")
        r.tell("119에 다친 분이 있다고 알리는 화면을 띄웠어요. 그 자리에 앉아 계세요. 제가 옆에 있을게요.", volume=90, wait=True)
    elif heard:
        r.tell("다행이에요. 저도 여기 같이 있을게요.", volume=80, wait=True)
    else:
        r.tell("불편한 데가 생기면 도와줘라고 말해 주세요.", volume=90, wait=True)


def put_away():
    """다 쓴 소화기를 받침에 돌려놓는다"""
    r = skills.robot
    stage("소화기 갖다 놓기")
    if (r.arm_state() or {}).get("tray") != "extinguisher" or not reach("extinguisher").startswith("성공"):
        return False
    return r.arm("place", "extinguisher", 60.0)[0] == "OK"


def respond(room: str) -> str:
    """불이 났을 때: 알리고, 사람을 대피시키고, 작은 불이면 끈다."""
    r = skills.robot
    if room not in fm.ROOMS or room == "none":      # "불이야"라고 말로 들었다: 가장 더운 방으로 본다
        t = r.temps()
        room = max(t, key=t.get) if t else "kitchen"
    ko, site, conf = skills.ko(room), site_in(room), home()
    last.clear()
    last.update(t0=r.now(), room=room, site=site, temp=r.temps().get(room), on=True)
    stage(STAGES[0])
    r.tell(f"{ko}에 불이 난 것 같아요. 밖으로 나가세요.", volume=100)      # 말하는 동안에도 움직인다
    who = fall.conf()["emergency"]
    call(f"{spoken(datetime.now())}, {who['address']}. {ko}에서 불이 난 것으로 보임(방 온도 {r.temps().get(room, 0):.0f}도). {who['person']}. 집 안에 사람이 있을 수 있음.")
    stage("방법 정하기")
    r.meet()                                        # 바로 뒤에 서 있을 수도 있다: 곁부터 돌아본다
    person = r.person_at(sure=True)                 # 의자 다리를 사람으로 알고 데리러 가면 1분을 잃는다
    plan = decide(room, person, r.pose()[:2])
    pick = plan["pick"]
    w = plan["ways"][pick]
    log("fire_plan", person=person, pick=pick, ways=plan["ways"])
    if pick == "fight":                             # 까닭은 화면에 있고, 물어보면 말한다(explain). 급할 때 길게 말하지 않는다
        r.tell("제가 불부터 끌게요.", volume=100)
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
        call("사람 1명이 로봇과 함께 집 밖으로 대피함." if last["led"] else "안내하던 사람이 집 밖으로 나온 것을 확인하지 못함.")
        r.tell(("여기 계세요. 집 안으로 들어가지 마세요." if last["led"] else "밖으로 나가 주세요.") + " 119 신고 화면을 띄웠어요. 시연용이라 실제로 전화가 걸리지는 않아요.", volume=100)
        plan = decide(room, None, r.pose()[:2])       # 그동안 불이 커졌을 수 있다: 다시 해 본다
    else:
        last["skip"] = ["대피 안내"]
    if site is None or plan["pick"] == "alert":
        last.update(on=False, skip=last.get("skip", []) + STAGES[3:8])
        call(f"불이 커서 로봇이 끄지 않음(약 {last.get('q', 0):.0f} kW, {ko} {r.temps().get(room, 0):.0f}도). 소방차가 필요함.")
        r.tell("불이 커서 제가 끌 수 없어요. 모두 밖으로 나가세요.", volume=100)
        brief([f"{ko}의 불이 커서 제가 끄지 않고 나왔어요. 집에서 떨어져 소방관을 기다리세요. 119에 불이 크다고 알리는 화면도 띄웠어요."])
        return skills.stopped() or f"실패(TOO_BIG): 불이 커서 끄지 않았어요. 대피: {'사람과 함께 나왔어요' if last.get('led') else '알리기만 했어요'}. 상황을 설명했어요."
    fail = fight(room, site)
    last["on"] = bool(fail) and not fail.startswith("성공")
    if fail.startswith("실패"):
        r.spray(False)
        if "(E_STOP)" in fail or "(SAFETY_STOP)" in fail:
            return fail
        r.tell("제가 끄지 못했어요. 모두 밖으로 나가세요.", volume=100)
        why = fail.split("): ", 1)[-1]
        call(f"로봇이 불을 끄지 못함. {why} {ko} {r.temps().get(room, 0):.0f}도.")
        r.arm("stow", None, 10.0)
        last["skip"] = last.get("skip", []) + ["소화기 갖다 놓기"]
        brief([f"{ko}의 불을 끄지 못했어요. {why}", "집에서 떨어져 소방관을 기다리세요. 119에도 다시 알리는 화면을 띄웠어요."])
        return skills.stopped() or f"{fail} 상황을 설명했어요."
    took = last.get("out", r.now() - last["t0"])
    r.arm("stow", None, 10.0)
    r.brain(fire={k: v for k, v in last.items() if k != "skip"})
    after = ""
    if not fail:
        call(f"{ko} {fm.SITE_KO[site]}의 불을 로봇이 끔. {WATCH:.0f}초 동안 다시 붙지 않음. 남은 불씨와 연기를 확인하러 와 주기 바람.")
        r.tell("불을 껐어요. 소화기를 갖다 놓고 갈게요.", volume=100)
        if (person := r.person_at(sure=True)) and not last.get("led") and not last.get("false"):      # 불부터 껐다: 연기가 남아 있으니 이제 사람을 데리고 나간다
            led = lead_out(person, "연기가 남아 있어요.")
            last["led"] = led.startswith("성공")
            log("fire_lead", result=led, person=r.person_at())
            if "(E_STOP)" in led or "(SAFETY_STOP)" in led:
                return led
            if led.startswith("성공"):
                r.tell("여기 계세요. 연기가 빠질 때까지 집 안으로 들어가지 마세요.", volume=100)
            after = " 연기가 남아 사람을 밖으로 데리고 나갔어요." if led.startswith("성공") else " 사람을 밖으로 데리고 나가지는 못했어요."
    said = "사람을 밖으로 데리고 나간 뒤 " if last.get("led") and not after else ""
    back = put_away()
    if stop := skills.stopped():
        return stop
    used = "쓴 소화기는 받침에 돌려놨으니 새로 채워 주세요." if back else "쓴 소화기는 제가 들고 있어요."
    if fail:                                        # 가서 보니 불이 아니었다
        call("잘못 알린 신고임. 불이 아니라 요리하는 열이었음.")
        brief([f"확인해 보니 불이 아니었어요. {ko} {fm.SITE_KO[site]}에 요리하는 열이 있었어요. 놀라게 해서 죄송해요.", "들어가셔도 돼요. 가스레인지를 한번 봐 주세요. 119에는 잘못 알렸다고 전하는 화면을 띄웠어요."])
    else:
        brief([f"불은 다 꺼졌어요. {ko} {fm.SITE_KO[site]}에서 난 불이었고, 경보가 울리고 {minutes(took)} 만에 껐어요.",
               f"{WATCH:.0f}초 동안 지켜봤는데 다시 붙지 않았어요. 지금 {ko} 온도는 {r.temps().get(room, 0):.0f}도예요.",
               f"소방관이 확인할 때까지 들어가지 마세요. 그다음에 창문을 열어 환기해 주세요. {used}"])
    if stop := skills.stopped():
        return stop
    return fail and fail + " 상황을 설명했어요." or f"성공: {said}{ko} {fm.SITE_KO[site]}의 불을 껐어요(경보부터 {took:.0f}초, 남은 소화제 {last.get('agent', 0):.0f}초분). 다시 붙지 않는 것을 확인하고 상황을 설명했어요.{after}"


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
