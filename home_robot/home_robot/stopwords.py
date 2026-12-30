"""위급어(정지)와 재개어 판정. LLM을 쓰지 않는다 (설계안 4.1 (4)).

- 두 글자 이상 위급어는 문장 안에 들어 있으면 정지 ("멈춰!", "그만해", "위험해").
- 띄어쓰기를 없앤 문장으로도 본다 ("멈 춰", "움직이지 마"). E5에서 "멈 춰"를 놓쳐서 넣었다.
- 한 글자 위급어("서")는 단어 하나로 말했을 때만 정지 ("가서", "서랍"은 정지 아님).
- 정지와 재개가 같이 있으면 정지를 따른다 (일부러 정지 쪽으로 치우치게).
"""
import re

from .paths import config_dir

DEFAULT_STOP = ["멈춰", "멈추", "멈쳐", "정지", "중지", "중단", "스톱", "스탑", "stop", "그만", "움직이지마", "가지마",
                "비상", "위험", "서"]
RESUME = ["재개", "resume"]


def load_stop_words():
    path = config_dir() / "stop_words.txt"
    if not path.exists():
        return DEFAULT_STOP
    words = []
    for line in path.read_text(encoding="utf-8").splitlines():
        w = line.split("#")[0].strip().lower()
        if w:
            words.append(w)
    return words or DEFAULT_STOP


STOP = load_stop_words()


def _match(text, words):
    t = text.lower()
    tokens = re.findall(r"[0-9a-z가-힣]+", t)
    joined = "".join(tokens)
    return any((w in tokens) if len(w) == 1 else (w in t or w in joined) for w in words)


def is_stop(text: str) -> bool:
    return _match(text, STOP)


def is_resume(text: str) -> bool:
    return not is_stop(text) and _match(text, RESUME)
