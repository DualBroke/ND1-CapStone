"""잘못 들은 말 바로잡기: 음성 인식 결과를 아는 명령과 소리로 비교한다. LLM을 쓰지 않는다.

  understand("주방우로 가 저") -> ("send", "주방으로 가 줘")    거의 같으면 고쳐서 보낸다
  understand("두방 거 가지고") -> ("ask", "주방으로 가 줘")     애매하면 사람에게 확인받는다
  understand("무슨 귀하고")    -> ("again", "")                 비슷한 명령이 없으면 다시 말해 달라고 한다
노트북 마이크로 멀리서 말하면 인식 결과가 엉뚱해, 그대로 보내면 로봇이 다른 일을 할 수 있다.
시각이나 순서처럼 정해 둘 수 없는 말은 아는 낱말(장소, 물건, 동작)이 들어 있으면 그대로 보내 LLM에 맡긴다.
"""

from . import care
from .arm_items import KO
from .paths import load_places
from .stopwords import is_resume, is_stop
from .when import asks_now, off_to_bed

CHO, JUNG = "ㄱㄲㄴㄷㄸㄹㅁㅂㅃㅅㅆㅇㅈㅉㅊㅋㅌㅍㅎ", "ㅏㅐㅑㅒㅓㅔㅕㅖㅗㅘㅙㅚㅛㅜㅝㅞㅟㅠㅡㅢㅣ"
JONG = "-ㄱㄱㄱㄴㄴㄴㄷㄹㄱㅁㄹㄹㄹㅂㄹㅁㅂㅂㄷㄷㅇㄷㄷㄱㄷㅂㄷ"        # 받침은 소리 나는 대로 (ㅅ, ㅈ, ㅊ -> ㄷ)
SAME = {"ㅔ": "ㅐ", "ㅖ": "ㅒ", "ㅚ": "ㅙ", "ㅞ": "ㅙ"}              # 구별되지 않는 모음
NEAR = ["ㄱㄲㅋ", "ㄷㄸㅌ", "ㅂㅃㅍ", "ㅈㅉㅊ", "ㅅㅆ", "ㅓㅗ", "ㅜㅡ", "ㅏㅑ", "ㅓㅕ", "ㅓㅝ", "ㅁㄴㅇ"]
SEND, ASK, GAP = 0.2, 0.5, 0.08     # 다른 정도: 이하면 고쳐 보냄 / 이하면 확인 / 뜻이 다른 다음 후보와의 차이
VERBS = ["깨워", "일정", "청소", "순찰", "따라와", "안내", "데려다", "가져다", "갖다", "가져와", "어디야", "주변", "충전",
         "일어났", "받았", "됐어", "한 바퀴", "몇 시"]


def sounds(text):
    out = []
    for c in text:
        k = ord(c) - 0xAC00
        if 0 <= k < 11172:
            a, b, e = CHO[k // 588], JUNG[k % 588 // 28], JONG[k % 28]
            out += [x for x in (a if a != "ㅇ" else "", SAME.get(b, b), e if e != "-" else "") if x]
        elif c.isalnum():
            out.append(c.lower())
    return out


def differ(a, b):
    """두 소리가 다른 정도 0~1. 비슷한 소리(ㄱ/ㅋ, ㅜ/ㅡ)끼리는 덜 다르게 센다."""
    d = list(range(len(b) + 1))
    for i, x in enumerate(a, 1):
        prev, d[0] = d[0], i
        for j, y in enumerate(b, 1):
            sub = 0 if x == y else 0.4 if any(x in g and y in g for g in NEAR) else 1
            prev, d[j] = d[j], min(d[j] + 1, d[j - 1] + 1, prev + sub)
    return d[-1] / max(len(a), len(b), 1)


def ro(word):
    k = (ord(word[-1]) - 0xAC00) % 28
    return "로" if k in (0, 8) else "으로"


def commands():
    """[(뜻, 문장, 소리), ...]"""
    places = load_places()["places"]
    out = []
    for key, p in places.items():
        for w in p["ko"]:
            if len(w) > 1:
                out += [(f"go {key}", f"{w}{ro(w)} 가 줘"), (f"go {key}", f"{w}{ro(w)} 가"), (f"guide {key}", f"{w}까지 안내해 줘"),
                        (f"guide {key}", f"{w}{ro(w)} 데려다줘"), (f"clean {key}", f"{w} 청소해 줘"),
                        (f"patrol {key}", f"{w} 순찰해 줘"), (f"place {key}", w)]
    for key, w in KO.items():
        out += [(f"fetch {key}", f"{w} 가져다줘"), (f"fetch {key}", f"{w} 갖다줘"), (f"item {key}", w)]
    out += [(s, s) for s in ("집 한 바퀴 돌아 줘", "나 따라와", "됐어", "받았어", "일어났어", "주변에 뭐가 있어?", "지금 어디야?",
                             "오늘 일정 알려 줘", "재개", "충전하러 가", "이제 잘게", "나 잘 거야", "지금 몇 시야?", "오늘 며칠이야?",
                             "도와줘", "불이야", "약 먹었어", "나 약 먹었나?", "알람 몇 시야?", "물 좀 줘", "목말라", "화장실 가고 싶어")]
    return [(k, s, sounds(s)) for k, s in out]


_known = []


def understand(text):
    """음성 인식 결과 -> ("send"|"ask"|"again", 문장)"""
    if is_stop(text) or is_resume(text) or asks_now(text) or off_to_bed(text) or care.shout(text) or any(p.match(text) for p in (care.ASK_TOOK, care.NOT_TOOK, care.TOOK, care.ASK_ALARM)):
        return "send", text
    if not _known:
        _known.extend(commands())
    me = sounds(text)
    rank = sorted(((differ(me, s), key, c) for key, c, s in _known), key=lambda r: r[0])
    d, key, best = rank[0]
    other = next((r[0] for r in rank if r[1] != key), 1.0)
    squeezed = text.replace(" ", "")
    if d == 0:                                      # 소리가 같다 ("재게" = "재개")
        return "send", best
    if d <= SEND and other - d >= GAP and len(me) >= 4:
        return ("ask" if is_resume(best) else "send"), best      # 정지를 푸는 말은 비슷한 것만으로 보내지 않는다
    names = [s for k, s, _ in _known if k.startswith(("place ", "item "))]
    if any(w.replace(" ", "") in squeezed for w in VERBS + names):
        return "send", text
    return ("ask", best) if d <= ASK else ("again", "")
