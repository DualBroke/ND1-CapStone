"""Runbook 4장의 명령 표를 home_robot/config/commands.yaml로 만든다.

  python3 tools/command_table.py            표를 다시 쓴다
  python3 tools/command_table.py --check    파일과 표가 다르면 알리고 1로 끝난다 (고치지 않는다)
표는 <!-- 명령 표: 이름 --> 과 <!-- 명령 표 끝 --> 사이에 있다. 그 사이는 손으로 고치지 않는다.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot.phrases import COMMANDS      # noqa: E402

RUNBOOK = ROOT / "docs" / "Runbook.md"
PLACE = re.compile(r"(<!-- 명령 표: (.+?) -->\n).*?(<!-- 명령 표 끝 -->)", re.S)


def table(group):
    cell = lambda s: " ".join(s.split()).replace("|", "\\|")      # noqa: E731
    return "\n| 입력 | 기대 결과 | 로봇 |\n|---|---|---|\n" + "".join(f"| {cell(c['input'])} | {cell(c['does'])} | {c['robot']} |\n" for c in COMMANDS[group]) + "\n"


def made(text):
    """표를 새로 넣은 글. 파일에 있는 묶음과 표의 자리가 맞지 않으면 멈춘다"""
    found = [m[1] for m in PLACE.findall(text)]
    if found != list(COMMANDS):
        raise SystemExit(f"Runbook의 표 자리 {found}와 commands.yaml의 묶음 {list(COMMANDS)}이 다르다")
    return PLACE.sub(lambda m: m[1] + table(m[2]) + m[3], text)


def same():
    text = RUNBOOK.read_text(encoding="utf-8")
    return made(text) == text


if __name__ == "__main__":
    if "--check" in sys.argv:
        ok = same()
        print("표가 commands.yaml과 같다" if ok else "표가 commands.yaml과 다르다. python3 tools/command_table.py 로 다시 만든다")
        sys.exit(not ok)
    RUNBOOK.write_bytes(made(RUNBOOK.read_text(encoding="utf-8")).encode("utf-8"))      # 줄바꿈을 LF로 둔다
    print("Runbook 4장의 명령 표를 다시 만들었다")
