"""생활 도움 기능 점검 (sim.launch.py assist:=true). 판정은 로봇의 말이 아니라 정답 위치로 한다.

  bash tools/run_assist.sh                 # 전부 (4벌 동시)
  python3 tools/assist_check.py w1 g1      # 켜 둔 시뮬레이션에서 고른 것만
"""
import json
import math
import sys
import threading
import time

import scenario_lib as lib
from gazebo_msgs.srv import GetEntityState

LIVING, BEHIND = (-3.5, 1.2, 0.0), (-4.3, 1.2)
lib.init()
n = lib.Harness("assist_check")
P = {}
n.create_subscription(lib.String, "/sim/person_state", lambda m: P.update(json.loads(m.data)), 10)
pub = n.create_publisher(lib.String, "/sim/person", 10)


def person(cmd):
    print(f"  사람> {cmd}")
    pub.publish(lib.String(data=cmd))
    time.sleep(0.5)


def gap():
    return math.dist(n.truth()[:2], (P["x"], P["y"]))


def words():
    return [r[3:] for r in n.all_reports() if r.startswith("말> ")]


def wait_word(part, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if any(part in w for w in words()):
            return True
        time.sleep(0.05)
    return False


def show(rep):
    for r in n.all_reports():
        if r.startswith(("말> ", "앞에", "장애물")):
            print("   ", r)
    print("   ", rep)


def wake(stand_after=None, back=False):
    """10초 뒤 알람. stand_after번째 말을 들은 2초 뒤에 일어난다. back이면 일정을 듣고 다시 누웠다가 또 일어난다."""
    person("lie")
    n.reset(-1.0, 0.45, 0.0)
    n.say("10초 뒤에 깨워 줘")
    first = n.wait_report(prefix=("로봇>",), timeout=60)

    def sleeper():
        end = time.time() + 240
        while stand_after and sum("지금은" in w for w in words()) < stand_after and time.time() < end:
            time.sleep(0.05)
        if stand_after:
            time.sleep(2)
            person("stand")
        if back and wait_word("일정이", 60):
            time.sleep(3)
            person("lie")
            wait_word("다시 누우신", 60)
            time.sleep(2)
            person("stand")
    threading.Thread(target=sleeper, daemon=True).start()
    rep = n.wait_report(prefix=("로봇>",), timeout=300)
    show(rep)
    return bool(first) and first.startswith("로봇> 완료"), rep or "", P["mode"]


def w1():
    a, rep, mode = wake(2)
    return {"W1 깨우기: 두 번째에 일어남": a and rep.startswith("로봇> 완료") and mode == "stand" and any("일정이" in w for w in words())}


def w2():
    a, rep, mode = wake(1, back=True)
    return {"W2 다시 누우면 다시 깨움": a and rep.startswith("로봇> 완료") and "다시 누워" in rep and mode == "stand"}


def w3():
    a, rep, mode = wake()
    return {"W3 안 일어나면 사실대로 보고": a and rep.startswith("로봇> 미완료") and "일어나지 않" in rep}


def guide(place, text, pause=None, box=None):
    n.reset(*LIVING)
    person("at %.2f %.2f" % BEHIND)
    if box:
        n.tools.spawn("thing", lib.sim_models.box_sdf("thing", 0.25, 0.25, 0.4), *box)
    log = []
    n.say(text)

    def human():
        wait_word("안내할게요", 60)
        person("follow")
        while pause and n.truth()[0] < pause[0]:
            time.sleep(0.05)
        if pause:
            person("wait")
            time.sleep(pause[1])
            log.append(("멈춘 동안 최대 거리", max(g for _, g in track[-20:])))
            log.append(("기다리는 속도", n.speed()))
            if pause[2]:
                person("follow")
    track = []
    threading.Thread(target=human, daemon=True).start()
    done = []
    threading.Thread(target=lambda: done.append(n.wait_report(prefix=("로봇>",), timeout=280)), daemon=True).start()
    while not done:
        track.append((time.time(), gap()))
        time.sleep(0.1)
    if box:
        n.tools.delete("thing")
    show(done[0])
    d = n.dist_to(lib.place_xy(place))
    print(f"    정답: 로봇-목표 {d:.2f} m, 로봇-사람 끝 {gap():.2f} m, 최대 {max(g for _, g in track):.2f} m", log)
    return done[0] or "", d, dict(log)


def g1():
    rep, d, log = guide("kitchen", "주방까지 안내해 줘", pause=(-1.5, 12, True))
    return {"G1 안내: 뒤처지면 기다렸다가 함께 도착": rep.startswith("로봇> 완료") and d < 0.3 and gap() < 1.6
            and log["멈춘 동안 최대 거리"] < 2.3 and log["기다리는 속도"] < 0.02}


def g2():
    rep, d, log = guide("kitchen", "주방까지 안내해 줘", pause=(-1.5, 5, False))
    return {"G2 안내: 사람을 놓치면 사실대로 보고": rep.startswith("로봇> 미완료") and d > 1.0}


def g3():
    rep, d, _ = guide("bedroom", "나를 침실로 데려다줘", box=(3.0, 2.6))
    told = [w for w in words() if "물건이 있어요" in w]
    print("    물건 알림:", told)
    return {"G3 안내: 침실까지, 놓인 물건을 알림": rep.startswith("로봇> 완료") and d < 0.3 and len(told) in (1, 2)}


def f1():
    n.reset(*LIVING)
    person("at -2.6 1.2")
    person("speed 0.18")           # 로봇의 최고 속도(0.22)보다 느리게 걷는 사람
    n.say("나 따라와")
    ok = wait_word("따라갈게요", 60)
    person("walk -1.0,0.8;-0.6,0.45;1.2,0.4;2.8,0.5;3.6,1.0")
    far, end = [], time.time() + 90
    while (P["left"] or time.time() < end - 85) and time.time() < end:
        far.append(gap())
        time.sleep(0.1)
    time.sleep(8)
    last = gap()
    person("speed 0.3")
    n.say("됐어")
    rep = n.wait_report(prefix=("로봇>",), timeout=20)
    show(rep)
    print(f"    정답: 걷는 동안 최대 {max(far):.2f} m, 멈춘 뒤 {last:.2f} m, 최소 {min(far):.2f} m")
    return {"F1 따라다니기: 방을 옮겨도 놓치지 않음": ok and last < 1.4 and min(far) > 0.35 and bool(rep) and rep.startswith("로봇> 완료")}


def l1():
    n.reset(3.2, 1.0, 0.0)
    person("at 4.2 0.45")
    n.say("주변에 뭐가 있는지 알려 줘")
    rep = n.wait_report(prefix=("로봇>",), timeout=60)
    show(rep)
    return {"L1 주변 설명: 한 시 방향 사람": bool(rep) and " 한 시 방향 1.1미터에 사람" in rep}


ARM = {}
n.create_subscription(lib.String, "/arm/state", lambda m: ARM.update(json.loads(m.data)),
                      lib.QoSProfile(depth=1, durability=lib.DurabilityPolicy.TRANSIENT_LOCAL))
getter = n.create_client(GetEntityState, "/gazebo/get_entity_state")


def item_xyz(name):
    """Gazebo에서 물건이 실제로 있는 자리"""
    f = getter.call_async(GetEntityState.Request(name="arm_" + name, reference_frame="world"))
    end = time.time() + 5
    while not f.done() and time.time() < end:
        time.sleep(0.01)
    p = f.result().state.pose.position
    return p.x, p.y, p.z


def on_robot(name):
    p = item_xyz(name)
    return math.dist(p[:2], n.truth()[:2]) < 0.09 and 0.23 < p[2] < 0.32


def arm_ready():
    end = time.time() + 30
    while not ARM.get("ready") and time.time() < end:
        time.sleep(0.2)


def deliver(text, item, start, goal, answer="받았어"):
    arm_ready()
    n.reset(*start)
    n.say(text)
    end, came = time.time() + 240, False
    while not came and time.time() < end and not any(r.startswith("로봇>") for r in n.all_reports()):
        came = wait_word("가져왔어요", 0.5)
    carried, far = came and on_robot(item), n.dist_to(goal)
    if answer:
        n.say(answer)
    rep = n.wait_report(prefix=("로봇>",), timeout=90) or ""
    show(rep)
    print(f"    정답: 도착 때 물건이 로봇 위에 {carried}, 로봇-목표 {far:.2f} m, 끝난 뒤 쟁반 {ARM.get('tray')!r}")
    return rep, carried and far < 0.3


def d1():
    rep, ok = deliver("컵 가져다줘", "cup", LIVING, LIVING[:2])
    return {"D1 배달: 부른 곳으로 컵": rep.startswith("로봇> 완료") and ok and ARM["tray"] == ""}


def d2():
    rep, ok = deliver("침실로 약통 갖다줘", "medicine", (3.2, 1.0, 0.0), lib.place_xy("bedroom"), None)
    return {"D2 배달: 아무도 안 가져가면 사실대로 보고": rep.startswith("로봇> 미완료") and "그대로" in rep and ok and ARM["tray"] == "medicine"}


def d3():
    """싣는 도중 "멈춰" -> 팔도 멈춘다 -> "재개" 뒤 다시 시키면 끝까지 한다."""
    arm_ready()
    n.reset(3.2, 1.0, 0.0)
    n.say("리모컨 가져다줘")
    end = time.time() + 90
    while not ARM.get("busy") and time.time() < end:
        time.sleep(0.02)
    time.sleep(4.5)                    # 물건을 들고 옮기는 중
    a = item_xyz("remote")
    n.say("멈춰")
    time.sleep(0.5)
    b = item_xyz("remote")
    time.sleep(2.0)
    c = item_xyz("remote")
    rep = n.wait_report(prefix=("로봇>",), timeout=30) or ""
    show(rep)
    print(f"    정답: 멈추라고 할 때 높이 {a[2]:.2f} m, 0.5초 뒤부터 2초 동안 움직인 거리 {math.dist(b, c) * 1000:.0f} mm")
    held = a[2] > 0.33 and math.dist(b, c) < 0.005 and rep.startswith("로봇> 멈춤")
    n.resume()
    rep, ok = deliver("리모컨 가져다줘", "remote", (3.2, 1.0, 0.0), (3.2, 1.0))
    return {"D3 배달: 싣다가 멈춰, 재개 뒤 다시": held and ok and rep.startswith("로봇> 완료")}


end = time.time() + 30
while not P.get("ready") and time.time() < end:
    time.sleep(0.2)
R = {}
for name in sys.argv[1:] or ["w1", "w2", "w3", "g1", "g2", "g3", "f1", "l1", "d1", "d2", "d3"]:
    print(f"\n== {name}", flush=True)
    R.update(globals()[name]())
    sys.stdout.flush()
lib.finish(R, "assist")
