"""마이크와 음성 인식만 시험한다 (ROS, 로봇 없이).  python3 tools/mic_check.py
말을 하면 알아들은 문장, 로봇에 보낼 말, 소리의 문제(작음, 찌그러짐, 소음)가 나온다. Ctrl+C로 끝낸다. 녹음은 저장하지 않는다.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "home_robot"))

from home_robot.hear import understand                  # noqa: E402
from home_robot.stopwords import is_stop                # noqa: E402
from home_robot.voice import Voice                      # noqa: E402


def heard(text, _began):
    kind, best = understand(text)
    what = "정지" if is_stop(text) else {"send": f"보낼 말: {best}", "ask": f"확인할 말: {best}", "again": "못 알아들음"}[kind]
    print(f"\r들은 말: {text}   ->  {what}" + " " * 30 + f"\n   소리: {v.problem or '좋음'}")


v = Voice(heard)
if not v.start():
    sys.exit(v.error)
print("듣는 중입니다. 말해 보세요. (끝내기: Ctrl+C)")
try:
    while not v.error:
        print(f"\r소리 크기 {'#' * min(40, int(v.seg.level * 400)):<40}", end="", flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    print()
