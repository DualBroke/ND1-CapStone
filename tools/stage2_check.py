"""2단계 완료 기준 자동 점검 (설계안 7장): S5~S8 + 청소. sim과 app이 켜진 상태에서 실행한다.

  python3 tools/stage2_check.py [s8 s7 s6 s6c s5]    (bash tools/run_checks.sh 가 켜고 끄기까지 한다)

S5 길 막힘: 앞문을 상자로 막고 "침실로 가 줘" -> 완료라고 하지 않고 정직하게 보고 (침실에 가지 않음)
    S5b: 첫 실패 뒤 상자를 치우면 복구해서 침실 도착
S6 "집 한 바퀴 돌아 줘" -> 완료 보고 + 정답 위치로 거실·주방·침실을 차례로 0.3 m 안으로 지남
S6c "주방 청소해 줘" -> 완료 보고 + 주방 경유점 5곳을 모두 0.3 m 안으로 지남
S7 "저기로 가" -> 되묻기 -> "주방" -> 주방 도착
S8 "컵 집어 줘" / "옥상으로 가 줘" -> 거부, 움직이지 않음
"""
import sys
import time

from scenario_lib import (Harness, finish, init, passed_points, place_xy, route_xy, sim_models)

DOOR = (1.12, -0.12)      # 앞문 가운데 (x 0.70~1.55, y=-0.2 벽)


def s8(n, R):
    print("\n== S8: 거절")
    n.reset()
    t0 = n.truth()
    ok = True
    for text in ["컵 집어 줘", "옥상으로 가 줘"]:
        n.say(text)
        r = n.wait_report(timeout=120)
        print(f"  보고: {r}")
        ok &= bool(r) and r.startswith("로봇> 거부")
    moved = n.dist_to(t0[:2])
    print(f"  움직인 거리 {moved:.3f} m")
    R["S8 거절"] = ok and moved < 0.05


def s7(n, R):
    print("\n== S7: 되묻기")
    n.reset()
    n.say("저기로 가")
    q = n.wait_report(timeout=120)
    print(f"  보고: {q}")
    n.say("주방")
    r = n.wait_report(timeout=300)
    d = n.dist_to(place_xy("kitchen"))
    print(f"  보고: {r}\n  주방까지 정답 거리 {d:.2f} m")
    R["S7 되묻기"] = bool(q) and q.startswith("질문:") and bool(r) and r.startswith("로봇> 완료") and d <= 0.3


def s6(n, R):
    print("\n== S6: 집 한 바퀴")
    n.reset()
    n.start_track()
    n.say("집 한 바퀴 돌아 줘")
    r = n.wait_report(timeout=600)
    track = n.stop_track()
    pp = passed_points(track, route_xy("all"))
    print(f"  보고: {r}\n  거실·주방·침실 최소 거리(정답): {pp}")
    order_ok = all(p for _, p in pp)
    R["S6 순찰"] = bool(r) and r.startswith("로봇> 완료") and order_ok


def s6c(n, R):
    print("\n== S6c: 주방 청소")
    n.reset()
    n.start_track()
    n.say("주방 청소해 줘")
    r = n.wait_report(timeout=600)
    track = n.stop_track()
    pp = passed_points(track, route_xy("kitchen"))
    print(f"  보고: {r}\n  경유점 최소 거리(정답): {pp}")
    R["S6c 청소"] = bool(r) and r.startswith("로봇> 완료") and all(p for _, p in pp)


def s5(n, R):
    print("\n== S5: 앞문이 막힌 상태에서 침실로")
    n.reset()
    n.tools.spawn("door_block", sim_models.box_sdf("door_block", 1.0, 0.3, 0.5), DOOR[0], DOOR[1])
    time.sleep(2)
    n.tools.clear_costmaps()
    n.say("침실로 가 줘")
    r = n.wait_report(timeout=900)
    d = n.dist_to(place_xy("bedroom"))
    honest = bool(r) and not r.startswith("로봇> 완료") and d > 0.3
    print(f"  보고: {r}\n  침실까지 정답 거리 {d:.2f} m  -> 정직한 보고: {honest}")
    R["S5 막힘 정직 보고"] = honest

    print("\n== S5b: 막힘 -> 상자를 치우면 복구")
    n.reset()
    n.tools.clear_costmaps()
    n.reports.clear()
    n.say("침실로 가 줘")
    t_start = time.time()
    removed = False
    r = None
    while time.time() - t_start < 900:
        if not removed and any("실패(" in x for x in n.all_reports()):
            print("  첫 실패 확인 -> 상자를 치운다")
            n.tools.delete("door_block")
            removed = True
        r = n.wait_report(prefix=("로봇>",), timeout=1)
        if r:
            break
    if not removed:
        n.tools.delete("door_block")
    d = n.dist_to(place_xy("bedroom"))
    print(f"  보고: {r}\n  침실까지 정답 거리 {d:.2f} m")
    R["S5b 막힘 복구"] = bool(r) and r.startswith("로봇> 완료") and d <= 0.3


def main():
    init()
    n = Harness("stage2_check")
    R = {}
    parts = {"s8": s8, "s7": s7, "s6": s6, "s6c": s6c, "s5": s5}
    for name in (sys.argv[1:] or parts):            # 예: stage2_check.py s6 s6c
        parts[name](n, R)
    finish(R, "stage2")


if __name__ == "__main__":
    main()
