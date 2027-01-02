"""로봇에게 하는 말을 모은 config/commands.yaml을 읽는다. 말을 더하거나 바꾸는 법은 그 파일의 맨 위에 있다.

  words("fire")    -> "불이야|불길|..."    정규식. 하나라도 들어 있으면 그 뜻으로 본다
  listed("asking") -> ["깨워", ...]        낱말 그대로
  COMMANDS, SIMPLE                         명령 표와 마이크 문장 / 언어모델이 꺼졌을 때의 낱말
멈추는 말은 여기서 읽지 않는다 (stopwords.py). 이 파일을 잘못 고쳐 에이전트가 켜지지 않아도 안전 감시는 "멈춰"를 듣는다.
"""
import re

import yaml

from .paths import config_dir

FILE = "commands.yaml"


def _checked(group, found):
    """잘못 적은 낱말은 켤 때 바로 알린다. 빈 칸이 섞이면 모든 말이 불이 났다는 말로 들릴 수 있다"""
    if not isinstance(found, list) or not found:
        raise ValueError(f"{FILE}의 {group}에 낱말이 없다. ['낱말', '낱말']처럼 적는다")
    for w in found:
        if not isinstance(w, str):
            raise ValueError(f"{FILE}의 {group}: {w!r}를 따옴표로 감싼다")
        try:
            empty = re.search(w, "") is not None
        except re.error as e:
            raise ValueError(f"{FILE}의 {group}: '{w}'의 괄호나 기호가 맞지 않는다 ({e})") from None
        if empty:
            raise ValueError(f"{FILE}의 {group}: '{w}'는 아무 말에나 맞는다. 빈 칸이 아닌지, |로 끝나지 않는지 본다")
    return found


def load(path=None):
    d = yaml.safe_load((path or config_dir() / FILE).read_text(encoding="utf-8"))
    for part in ("words", "simple"):
        for k, found in d[part].items():
            _checked(f"{part}: {k}", found)
    return d


_all = load()
COMMANDS, WORDS, SIMPLE = _all["commands"], _all["words"], [(a, "|".join(w)) for a, w in _all["simple"].items()]


def listed(name):
    return WORDS[name]


def words(name):
    return "|".join(WORDS[name])
