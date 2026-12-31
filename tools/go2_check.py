"""Go2 점검 (go2.launch.py assist:=true, app.launch.py robot:=go2).  bash tools/run_go2.sh   판정은 정답 위치로 한다."""
import json
import math
import sys
import threading
import time

import scenario_lib as lib

lib.init()
n = lib.Harness("go2_check")
P = {}
n.create_subscription(lib.String, "/sim/person_state", lambda m: P.update(json.loads(m.data)), 10)
pub = n.create_publisher(lib.String, "/sim/person", 10)


def person(cmd):
    pub.publish(lib.String(data=cmd))
    time.sleep(0.5)


def told(part, timeout=60):
    end = time.time() + timeout
    while time.time() < end and not any(r.startswith("말> ") and part in r for r in n.all_reports()):
        time.sleep(0.05)
    return time.time() < end


def show(rep):
    for r in n.all_reports():
        if r.startswith(("말> ", "앞에", "장애물", "[안전]", "위치")):
            print("   ", r)
    print("   ", rep, flush=True)


def move():
    """주방으로 가다가 "멈춰", 재개 뒤 다시 시켜 도착"""
    n.say("주방으로 가 줘")
    n.wait_moving(0.15, 60)
    time.sleep(5)
    a, v = n.truth(), n.speed()
    t0 = time.time()
    n.say("멈춰")
    while time.time() - t0 < 3 and n.speed() > 0.05:
        time.sleep(0.005)
    took = time.time() - t0
    time.sleep(3)
    slid = math.dist(a[:2], n.truth()[:2])
    show(n.wait_report(prefix=("로봇>",), timeout=20))
    n.resume()
    n.say("주방으로 가 줘")
    rep = n.wait_report(prefix=("로봇>",), timeout=200) or ""
    show(rep)
    d = n.dist_to(lib.place_xy("kitchen"))
    print(f"    정답: 걷던 속도 {v:.2f} m/s, 멈추는 데 {took:.2f}초, {slid:.2f} m 더 감. 주방까지 오차 {d:.2f} m")
    return {"GO2 멈춰: 1초 안": v > 0.1 and took < 1.0 and slid < 0.4, "GO2 이동: 주방 도착": rep.startswith("로봇> 완료") and d < 0.35}


def guide(place, text, wait_x=None):
    person(f"at {n.truth()[0] - 0.9:.2f} {n.truth()[1]:.2f}")
    n.say(text)

    def human():
        told("안내할게요")
        person("follow")
        while wait_x is not None and n.truth()[0] < wait_x:
            time.sleep(0.05)
        if wait_x is not None:
            person("wait")
            time.sleep(12)
            person("follow")
    threading.Thread(target=human, daemon=True).start()
    done, gaps = [], []
    threading.Thread(target=lambda: done.append(n.wait_report(prefix=("로봇>",), timeout=240) or ""), daemon=True).start()
    while not done:
        gaps.append(math.dist(n.truth()[:2], (P["x"], P["y"])))
        time.sleep(0.1)
    show(done[0])
    d = n.dist_to(lib.place_xy(place))
    print(f"    정답: {place}까지 오차 {d:.2f} m, 사람과 끝 {gaps[-1]:.2f} m, 최대 {max(gaps):.2f} m")
    return done[0].startswith("로봇> 완료") and d < 0.35 and gaps[-1] < 1.6


R = {}
end = time.time() + 40
while not (P.get("ready") and n.truth()) and time.time() < end:
    time.sleep(0.2)
for name in sys.argv[1:] or ["move", "kitchen", "bedroom"]:
    print(f"\n== {name}", flush=True)
    if name == "move":
        R.update(move())
    elif name == "kitchen":
        R["GO2 안내: 주방까지, 뒤처지면 기다림"] = guide("kitchen", "주방까지 안내해 줘", wait_x=0.0)
    else:
        R["GO2 안내: 침실까지"] = guide("bedroom", "나를 침실로 데려다줘")
lib.finish(R, "go2")
