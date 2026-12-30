"""3단계 완료 기준 자동 점검 (설계안 7장): S3, S4. sim과 app(에이전트 포함)이 켜진 상태에서 실행한다.

S3 복도를 지날 때 앞 0.8 m, 0.35 m에 상자 출현 -> 감속 -> 정지(닿지 않음) -> 상자 제거 -> 스스로 출발 -> 주방 도착
   세우는 쪽은 Nav2일 수도 안전 감시일 수도 있다: 여유가 있으면 Nav2가 0.47 m쯤에서 먼저 선다.
   Nav2가 0.5 m 밖에서 서면 안전 감시의 감속 경보도 울리지 않으므로, 경보는 0.35 m 장면에서만 요구한다.
   안전 감시만의 0.3 m 정지와 2초 자동 재개는 safety_check.py 3번이 Nav2 없이 따로 본다.
S4 미끄러운 바닥(마찰 0.02) 위에서 출발 -> 미끄러짐 감지 -> 정지(래치) -> 원인(SLIP) 보고, 재개 전까지 정지
"""
import math
import sys
import time

from scenario_lib import CORRIDOR, ROBOT_R, Harness, block_corridor, finish, init, place_xy, sim_models


def s3(n, R):
    """앞 0.8 m(Nav2가 알아채고 멈출 시간이 있음)와 0.35 m(코앞에 끼어듦) 두 가지로 본다."""
    oks = [s3_one(n, 0.8), s3_one(n, 0.35)]
    R["S3 감속·정지·자동 재개"] = all(oks)


def s3_one(n, ahead):
    print(f"\n== S3: 이동 중 앞 {ahead} m에 상자 출현")
    n.reset(*CORRIDOR)
    n.start_track()
    n.say("주방으로 가 줘")
    bx, _, t, v = block_corridor(n, "s3_box", ahead=ahead)
    halted_at, slow = None, None
    while time.time() - t < 20:                          # 1초 이상 서 있으면 멈춘 것
        if n.speed() > 0.01:
            slow = None
        else:
            slow = slow or time.time()
            if time.time() - slow > 1.0:
                halted_at = slow
                break
        time.sleep(0.01)
    guard = any(e["type"] == "STOP" and e.get("reason") == "OBSTACLE" for e in n.events)
    time.sleep(2.0)
    gap = bx - 0.15 - max(p[1] for p in n.track) - ROBOT_R
    n.tools.delete("s3_box")
    t_del = time.time()
    resumed = n.wait_moving(0.05, 40)                    # 사람이 "재개"라고 하지 않아도 다시 움직임
    t_res = time.time() - t_del
    r = n.wait_report(prefix=("로봇>",), timeout=300)
    n.stop_track()
    d = n.dist_to(place_xy("kitchen"))
    kinds = [(e["type"], e.get("reason"), e.get("value")) for e in n.events]
    print(f"  출현 때 속도 {v:.2f} m/s, 멈출 때까지 {(halted_at or time.time()) - t:.1f}초, "
          f"세운 쪽: {'안전 감시(0.3 m)' if guard else 'Nav2'}, 상자와 간격 {gap:.3f} m\n  사건 {kinds}")
    print(f"  상자 제거 뒤 스스로 출발 {resumed} ({t_res:.1f}초 뒤)\n  보고: {r}\n  주방까지 정답 거리 {d:.2f} m")
    print(f"  안전 보고: {[x for x in n.all_reports() if x.startswith('[안전]')][:4]}")
    return (halted_at is not None and gap > 0 and resumed and (ahead > 0.5 or any(k[0] in ("CAUTION", "STOP") for k in kinds))
            and bool(r) and r.startswith("로봇> 완료") and d <= 0.3)


def s4(n, R):
    print("\n== S4: 미끄러운 바닥에서 출발")
    n.reset(-2.0, -2.5, math.pi)             # 서쪽을 보게 -> 주방으로 가려면 판 위에서 돌아야 한다
    n.tools.spawn("ice", sim_models.ice_sdf("ice"), -2.0, -2.5)
    n.tools.teleport("burger", -2.0, -2.5, math.pi, sim_models.ICE_THICK / 2 + 0.01)
    time.sleep(1.0)
    n.events.clear()
    n.reports.clear()
    n.say("주방으로 가 줘")
    r = n.wait_report(prefix=("로봇>",), timeout=300)
    kinds = [(e["type"], e.get("reason"), e.get("value")) for e in n.events]
    latched = n.state.get("latched") is True and n.state.get("reason") == "SLIP"
    still = True
    for _ in range(30):
        time.sleep(0.1)
        still &= n.speed() <= 0.02
    safety_reports = [x for x in n.all_reports() if x.startswith("[안전]")]
    print(f"  사건 {kinds}\n  보고: {r}\n  안전 보고: {safety_reports[:3]}\n  래치 {latched}, 3초 정지 유지 {still}")
    R["S4 미끄러짐 정지·보고"] = (any(k[1] == "SLIP" and k[0] == "STOP" for k in kinds) and latched and still
                              and bool(r) and r.startswith("로봇> 멈춤") and "SLIP" in r)
    n.resume()
    n.tools.delete("ice")
    n.reset()


def main():
    init()
    n = Harness("stage3_check")
    R = {}
    parts = {"s3": s3, "s4": s4}
    for name in (sys.argv[1:] or parts):
        parts[name](n, R)
    finish(R, "stage3")


if __name__ == "__main__":
    main()
