"""얼마나 빨리 갈지 정한다 (사람형 로봇). ROS 없이 시험할 수 있다.

트인 길에서 혼자 갈 때는 빠르게, 사람 곁·좁은 길·물컵을 든 때는 천천히, 불이 났거나 사람이 쓰러졌을 때는 더 빠르게 간다.
choose()가 까닭마다 낼 수 있는 속도를 셈해 가장 느린 것을 고르고, 그 까닭을 그래프(monitor)에 함께 보낸다.
여기서 정한 값은 바라는 속도일 뿐이다. safety_guard가 앞이 트인 거리, 젖은 바닥, 장애물을 보고 더 줄인다.
에이전트가 멈추거나 말이 없으면 safety_guard는 BASE로 돌아간다.
"""
BASE, USUAL, FAST = 0.30, 0.50, 0.65     # 사람 곁이나 좁은 길, 평소, 급할 때 [m/s]
CUP = 0.40                               # 물컵을 들었을 때
GUIDE = (0.25, 0.45)                     # 안내할 때: 뒤따라오는 사람의 걸음에 맞춘다
TIGHT, OPEN = 0.35, 0.60                 # 길 가운데에서 가장 가까운 벽·가구까지: 이보다 좁으면 BASE, 이보다 넓으면 제 속도 [m]
NEAR, AWAY = 1.2, 2.0                    # 앞에 있는 사람과의 거리: 이보다 가까우면 BASE, 이보다 멀면 제 속도 [m]
SPIN = {"fast": 1.5, "usual": 1.2, "calm": 0.9}      # 도는 빠르기 [rad/s]


def between(v, lo, hi, slow, fast):
    """v가 lo 이하면 slow, hi 이상이면 fast, 그 사이는 비례"""
    return slow + (fast - slow) * min(1.0, max(0.0, (v - lo) / (hi - lo)))


def narrow(clear, top=USUAL):
    """벽·가구까지 clear m인 곳에서 낼 수 있는 속도"""
    return between(clear, TIGHT, OPEN, min(BASE, top), top)


def choose(fast=False, guide=None, person=None, cup=False, clear=None):
    """{"v": 속도, "w": 도는 빠르기, "soft": 가속을 줄이는 비율, "why": 까닭}
    fast: 급한 일인가. guide: 안내 중이면 뒤따르는 사람과의 거리(모르면 0), 아니면 None. person: 앞에 있는 사람과의 거리. cup: 물컵을 들었는가. clear: 갈 길에서 가장 좁은 곳의 여유"""
    top = FAST if fast else USUAL
    can = [(top, "급한 일" if fast else "트인 길")]
    if clear is not None:
        can.append((narrow(clear, top), "좁은 길"))
    if guide is not None:                    # 사람이 바짝 따라오면 조금 빨리, 뒤처지면 천천히
        can.append((min(GUIDE[1], max(GUIDE[0], BASE + 0.6 * (1.15 - guide))) if guide else BASE, "사람 걸음에 맞춤"))
    elif person is not None:
        can.append((between(person, NEAR, AWAY, BASE, top), "앞에 사람"))
    if cup:
        can.append((CUP, "물컵을 들고 감"))
    v, why = min(can, key=lambda c: c[0])
    return {"v": round(v, 2), "w": SPIN["calm" if cup or guide is not None else "fast" if fast else "usual"], "soft": 0.5 if cup else 1.0, "why": why}


def ahead(front, near):
    """앞 front m가 트여 있을 때 낼 수 있는 속도. near(감속 거리)에서는 BASE이고, 트인 만큼 빨라진다. 멈추는 데 드는 거리를 늘 남긴다"""
    return BASE + 0.6 * max(0.0, front - near)
