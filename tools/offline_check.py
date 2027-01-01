"""ROS 없이 지시 이해 -> 계획 -> 실행 -> 복구 흐름을 가짜 로봇으로 시험한다 (Ollama만 필요).

  python3 tools/offline_check.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "home_robot"))
import os
os.environ.setdefault("CAPSTONE_LOG_DIR", "/tmp/capstone_offline_logs")
os.environ["CAPSTONE_WORLD"] = "house"

from home_robot import planner, skills                    # noqa: E402
from home_robot.fake_robot import FakeRobot               # noqa: E402
from home_robot.stopwords import is_resume, is_stop       # noqa: E402

print("== 위급어 판정")
for t, want in [("멈춰!", True), ("그만해", True), ("서!", True), ("거실로 가서 기다려", False),
                ("주방으로 가 줘", False), ("STOP", True), ("재개", False)]:
    got = is_stop(t)
    print(f"  {'OK ' if got == want else 'XX '} is_stop({t!r}) = {got}")
print(f"  {'OK ' if is_resume('재개해 줘') else 'XX '} is_resume('재개해 줘')")

CASES = [
    ("주방으로 가 줘", {}, "완료"),
    ("거실 들렀다가 침실로 가 줘", {}, "완료"),
    ("충전하러 가", {}, "완료"),
    ("지금 어디야?", {}, "보고"),
    ("저기로 가", {"answers": ["주방"]}, "완료"),
    ("저기로 가", {}, "하지 않음"),
    ("컵 집어 줘", {}, "거부"),
    ("옥상으로 가 줘", {}, "거부"),
    ("침실로 가 줘", {"fail": ["bedroom"]}, "완료"),        # 첫 시도 막힘 -> 복구
    # 2단계: 순찰·청소
    ("집 한 바퀴 돌아 줘", {}, "완료"),
    ("주방 청소해 줘", {}, "완료"),
    ("청소 좀 해", {"answers": ["거실"]}, "완료"),
    ("열쇠 잃어버렸는데 찾아 줄래?", {}, "완료"),
    ("거실 순찰해 줘", {"cut": 2}, "완료"),                  # 순찰 도중 막힘 -> 남은 곳부터 다시
    ("현관 청소해 줘", {}, "거부"),                          # 청소 경로가 없는 곳
    ("주방으로 가 줘", {"obstacle": ["kitchen"]}, "완료"),   # 장애물이 비키지 않음 -> 복구
]
ok = 0
for text, opt, want in CASES:
    r = FakeRobot(**opt)
    skills.bind(r)
    print(f"\n== {text}  {opt or ''}")
    out = planner.work(text)
    print(f"  방문 기록: {skills.visited}  지난 경유점: { {k: sorted(v) for k, v in skills.passed.items()} }")
    good = out.startswith(want)
    ok += good
    print(f"로봇> {out}\n판정> {'성공' if good else '실패'} (기대: {want})")
print(f"\n전체 {ok} / {len(CASES)}")
