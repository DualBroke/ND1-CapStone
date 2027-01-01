"""한국어 문장에서 시각을 읽고, 지금 시각을 말한다. LLM을 쓰지 않는다 (시각이 틀리면 안 되므로).

  parse("내일 아침 7시 반에 깨워 줘") -> datetime    못 찾으면 None
  asks_now("지금 몇 시야?") -> True                 "약속이 몇 시야?"처럼 다른 것의 시각을 물으면 False
  off_to_bed("이제 잘게") -> True                   "잘 잤어", "11시에 잘 거야"처럼 지금 자겠다는 말이 아니면 False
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


# 지금 시각이나 날짜를 묻는 말. 띄어쓰기와 문장부호를 없앤 문장 전체가 맞아야 한다: 다른 낱말이 섞이면 일정이나 알람 이야기일 수 있다
_LEAD = r"(로봇아|저기요?|있잖아|혹시|근데|그런데|지금(이|은)?|오늘(이|은)?|현재|이제|벌써|도?대체|아|어|음)*"
_BE = r"((이?(야|니|냐|지|죠|에요|예요|여|인가|인가요|인지|인데|일까|일까요|이지|이죠|입니까|니이까))|(이?나)?(됐|되었|돼|된|되)(어|어요|니|나|나요|냐|지|죠|는지|을까|을까요|거야|요)?|이?나)?"
_TELL = r"(좀|을|를)*((알려|말해|가르쳐|얘기해|이야기해|읽어|봐)(줘|줘요|주세요|줄래|줄래요|줄수있어|줄수있어요|줄수있니|주라|다오)?|알아|아니|알수있어|알수있어요|알수있을까|알수있을까요|궁금해|궁금해요|모르겠어|모르겠어요|모르겠네|헷갈려|헷갈리네)?"
_DAY = r"(오전|오후|아침|점심|저녁|낮|밤|새벽)"
_NOW = re.compile(_LEAD + "(" + "|".join([
    r"몇시(쯤|정도|몇분)?" + _BE + _TELL,                                            # 몇 시야, 몇 시쯤 됐어, 몇 시인지 알려 줘
    r"(몇월)?(며칠|몇일)" + _BE + _TELL, r"(무슨|몇)요일" + _BE + _TELL,             # 며칠이야, 무슨 요일이지
    r"(시간|시각|날짜|요일|시계)(이|가|은|는|을|를|도)?(몇시|며칠|어떻게|무슨요일)" + _BE + _TELL,
    r"(시간|시각|날짜|요일|시계)(이|가|은|는|을|를|도|좀|하고날짜|이랑날짜)*(?=.)" + _TELL,
    r"지금(시간|시각|날짜|요일)", _DAY + _BE + _DAY + _BE + _TELL]) + ")")                                         # 아침이야 저녁이야, 낮인지 밤인지 모르겠어


def asks_now(text):
    """지금 시각, 날짜, 요일을 묻는 말인가"""
    return bool(_NOW.fullmatch(re.sub(r"[^0-9a-z가-힣]", "", text.lower())))


# 지금 자겠다는 말. '잘'은 "잘 했어"처럼도 쓰므로 자겠다는 말끝까지 본다. 앞 글자는 "남자려고" 같은 낱말을 거르려고 본다
_BED = re.compile(r"(?<![가-힣])(이제|나|난|전|저|그만|먼저|낮잠|잠|한숨|푹|좀|더|만|간|분|초)?(잘(게|래|란다|려고)(?! ?(썰|잘라|다져|부숴))|잘 ?(거|꺼)(야|예요|에요|니까|니|라|라서|고|임|다|든)?(?![가-힣])|잘 ?(건데|껀데|예정|생각이|시간이|테니)"
                  r"|자러 ?(가(?!면)|갈|간|들어)|자려고|자려는데|자야(겠|지|해|돼|될|할)|잔다|자겠(어|다|습)|잠들(게|거|래|려)|잠자리에 ?들|취침)"
                  r"|눈 ?(좀 )?붙(일|여야|이려)|^[^가-힣]*잘 ?자(요|라)?[^가-힣]*$|굿 ?나잇")
_NOT_BED = re.compile(r"(안|못|아직|언제|누가|너는?|너도) ?(잘|자)|자려고 했|잘 ?거 아니|잠이 ?안|(아기|애기|애가|엄마|아빠|동생|누나|언니|형|할머니|할아버지|친구|강아지|고양이)(가|는|이|도|은|랑)? ?\S* ?(잘|자|잔)"
                      r"|(이따가?|나중에|내일(은|부터|도)?|모레|주말에) ?(일찍 |늦게 |푹 )?(잘|자|낮잠)"
                      r"|시(?!간)( ?반| ?\S+ ?분)?(쯤)?(에|엔|에는|부터|쯤)? ?(는 )?(잘|자)")      # "11시에 잘 거야"는 지금이 아니다


def off_to_bed(text):
    """지금 자겠다고 하는 말인가"""
    asked = text.strip().endswith("?") and not re.search("깨워|줘|줄래", text)          # "언제 잘 거야?"
    return bool(_BED.search(text)) and not _NOT_BED.search(text) and not asked


def now_spoken(t=None):
    """'지금은 1월 1일 금요일, 오후 3시 42분이에요.' 낮과 밤을 헷갈리지 않게 새벽, 저녁, 밤까지 나눠 말한다"""
    t = t or datetime.now()
    part = next(w for h, w in ((6, "새벽"), (12, "오전"), (13, "낮"), (18, "오후"), (21, "저녁"), (24, "밤")) if t.hour < h)
    return (f"지금은 {t.month}월 {t.day}일 {'월화수목금토일'[t.weekday()]}요일, "
            f"{part} {t.hour % 12 or 12}시{f' {t.minute}분이에요' if t.minute else '예요'}.")


def number(s):
    if s.isdigit():
        return int(s)
    if s in NATIVE:
        return NATIVE[s]
    tens, _, ones = s.rpartition("십")
    return (SINO.get(tens, 1) * 10 if "십" in s else 0) + SINO.get(ones, 0)


def every(text):
    """되풀이할 요일: '매일' -> 월화수목금토일, '평일' -> 월화수목금. 한 번이면 ''"""
    if re.search(r"매일|날마다|아침마다|저녁마다|밤마다|항상", text):
        return "월화수목금토일"
    if re.search(r"평일(마다|에는?)?", text):
        return "월화수목금"
    if re.search(r"주말(마다|에는?)", text):
        return "토일"
    named = "".join(re.findall(r"([월화수목금토일][월화수목금토일 ,·]*)요일", text)) if re.search("요일 ?마다|매주", text) else ""
    return "".join(d for d in "월화수목금토일" if d in named)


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
    if m := re.search(r"(\S+ ?시간 ?)?\S+ ?(시간|분|초)( ?반)?( ?정도| ?쯤| ?동안)?(만)? ?(낮잠 ?)?(더 |좀 )*(잘|자|눈|누)", text):      # "한 시간 반 정도 잘게"
        if (sec := duration(m[0])) and not re.search(_H + r"\s*시(?!간)", text):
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
