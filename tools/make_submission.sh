#!/usr/bin/env bash
# 제출용 ZIP 만들기.  bash tools/make_submission.sh "학과 학번 이름"
#   -> 상위 폴더에 "ND1 캡스톤디자인_학과 학번 이름.zip"
# 나레이션을 넣은 영상은 docs/데모영상_사람형로봇.mp4 로 바꿔 둔 뒤 실행한다. logs/와 .git, 개인 일정(schedule_my.yaml)은 넣지 않는다.
# 팀 내부용 문서(INTERNAL)도 빼고, README에서 그 문서를 가리키는 줄도 뺀다.
cd "$(dirname "$0")/.."
WHO="$1"
[ -z "$WHO" ] && { echo '쓰는 법: bash tools/make_submission.sh "학과 학번 이름"'; exit 1; }
python3 - "$WHO" <<'PY'
import sys
import zipfile
from pathlib import Path

root = Path(".").resolve()
name = f"ND1 캡스톤디자인_{sys.argv[1]}"
need = ["README.md", "docs/Runbook.md", "docs/데모영상_사람형로봇.mp4", "docs/결과보고서_사람형로봇.docx", "docs/발표자료_사람형로봇.pptx", "home_robot", "tools"]
missing = [n for n in need if not (root / n).exists()]
if missing:
    sys.exit("빠진 제출물: " + ", ".join(missing))
skip = {".git", "logs", "__pycache__", ".vscode", "build", "install", "log", "schedule_my.yaml"}
INTERNAL = ["docs/촬영_안내.md", "docs/나레이션_대본_사람형로봇.md", "역할분담.md"]
lost = [n for n in INTERNAL if not (root / n).exists()]
if lost:
    sys.exit("내부용 문서의 이름이 바뀌었다. 이 파일의 INTERNAL을 고친다: " + ", ".join(lost))


def points(text):
    """내부용 문서로 가는 링크가 있는가"""
    return any(Path(n).name in text for n in INTERNAL)


out = root.parent / (name + ".zip")
n = 0
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    for p in sorted(root.rglob("*")):
        rel = p.relative_to(root)
        if p.is_file() and not skip & set(rel.parts) and not p.name.startswith("~$") and p.suffix != ".pyc":
            if rel.as_posix() in INTERNAL:
                continue
            if rel.as_posix() == "README.md":
                lines = p.read_text(encoding="utf-8").splitlines(keepends=True)
                z.writestr(f"{name}/README.md", "".join(s for s in lines if not points(s)))
            else:
                if p.suffix == ".md" and points(p.read_text(encoding="utf-8")):
                    print(f"[주의] {rel}: ZIP에 없는 내부용 문서를 가리킨다")
                z.write(p, f"{name}/{rel.as_posix()}")
            n += 1
print(f"{out}  파일 {n}개, {out.stat().st_size / 1e6:.1f} MB")
print("뺀 내부용 문서: " + ", ".join(INTERNAL))
print("확인: 영상에 나레이션이 있는가 / 보고서에 팀원 명단을 채웠는가")
PY
