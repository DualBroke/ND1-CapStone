"""한국어 문장에서 시각을 읽는다. LLM을 쓰지 않는다 (알람 시각이 틀리면 안 되므로).

  parse("내일 아침 7시 반에 깨워 줘") -> datetime    못 찾으면 None
오전·오후를 말하지 않으면 지금부터 가장 가까운 그 시각으로 본다. 그래서 로봇은 정한 시각을 늘 말로 되풀이한다.
"""
import re
from datetime import timedelta

from .demo_time import datetime

NATIVE = {"열한": 11, "열두": 12, "한": 1, "두": 2, "세": 3, "네": 4, "다섯": 5, "여섯": 6, "일곱": 7,
          "여덟": 8, "아홉": 9, "열": 10}
SINO = {"일": 1, "이": 2, "삼": 3, "사": 4, "오": 5, "육": 6, "칠": 7, "팔": 8, "구": 9}
_H = r"(\d{1,2}|" + "|".join(NATIVE) + ")"
_M = r"(\d{1,3}|[일이삼사오육칠팔구십]{1,3}|" + "|".join(NATIVE) + ")"
_AM, _PM = ("오전", "아침", "새벽"), ("오후", "저녁", "밤", "낮", "점심")


def number(s):
    if s.isdigit():
        return int(s)
    if s in NATIVE:
        return NATIVE[s]
    tens, _, ones = s.rpartition("십")
    return (SINO.get(tens, 1) * 10 if "십" in s else 0) + SINO.get(ones, 0)


def duration(text):
    """'한 시간 30분', '10분', '30초' -> 초. 없으면 0"""
    total = 0
    for pattern, sec in ((_H + r"\s*시간(\s*반)?", 3600), (_M + r"\s*분()", 60), (_M + r"\s*초()", 1)):
        if m := re.search(pattern, text):
            total += number(m[1]) * sec + (1800 if m[2] else 0)
    return total


def parse(text, now=None):
    now = now or datetime.now()
    if re.search(r"(뒤|후|이따|있다가|만 ?(더 )?(잘|자고|눈))", text) and not re.search(r"오후\s*" + _H + r"\s*시(?!간)", text):
        if sec := duration(text):
            return now + timedelta(seconds=sec)
    days = 2 if "모레" in text else 1 if "내일" in text else 0 if "오늘" in text else None
    if "정오" in text or "자정" in text:
        h, minute, pm = 12, 0, "정오" in text
    elif m := re.search(_H + r"\s*시(?!간)(?:\s*(반)|\s*" + _M + r"\s*분)?", text):
        h, minute = number(m[1]), 30 if m[2] else number(m[3]) if m[3] else 0
        if h > 24 or minute > 59:
            return None
        pm = True if any(w in text for w in _PM) else False if any(w in text for w in _AM) else None
        if h == 12 and "밤" in text:
            pm = False
    else:
        return None
    base = now.replace(hour=0, minute=0, second=0, microsecond=0)
    if h > 12:
        hours = [h % 24]
    elif pm is None:
        hours = [h % 12, h % 12 + 12]
        if days:                                    # "내일 7시"는 오전, "내일 3시"는 오후로 본다
            hours = [h if 5 <= h <= 12 else h + 12]
    else:
        hours = [h % 12 + (12 if pm else 0)]
    todo = [base + timedelta(days=d, hours=x, minutes=minute) for d in ([days] if days is not None else [0, 1]) for x in hours]
    return min((t for t in todo if t > now), default=None)


def spoken(t, now=None):
    """'내일 오전 7시 30분'처럼 읽는다."""
    now = now or datetime.now()
    d = (t.date() - now.date()).days
    day = {0: "오늘 ", 1: "내일 ", 2: "모레 "}.get(d, f"{t.month}월 {t.day}일 ")
    if 0 <= (t - now).total_seconds() < 90:
        return f"{round((t - now).total_seconds())}초 뒤"
    return f"{day}{'오전' if t.hour < 12 else '오후'} {t.hour % 12 or 12}시" + (f" {t.minute}분" if t.minute else "")
