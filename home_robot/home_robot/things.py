"""기억해 둔 가구의 자리(config/house.yaml)로, 센서에 걸린 것이 무엇인지 안다.

LiDAR에는 침대도 상자도 똑같이 '가까운 점'이다. 그 점이 지도의 어디인지 셈해 가구의 자리와 겹치면 가구 이름으로 부른다.
부르는 이름만 바뀐다. 가까우면 속도를 줄이고 멈추는 것은 무엇이든 똑같다(safety_guard).
"""
import math

import yaml

from .paths import config_dir, world_name

MARGIN = 0.2                    # 위치 추정 오차와 센서 오차 [m]
_known = None


def known():
    """[(이름, x 최소, x 최대, y 최소, y 최대), ...]. 기본 집(house)에는 침대만 같은 자리에 있다"""
    global _known
    if _known is None:
        d = yaml.safe_load(open(config_dir() / "house.yaml", encoding="utf-8"))
        _known = [(n, *b) for n, b in zip(d["furniture_names"], d["furniture"]) if n == "침대" or world_name() == "home"]
    return _known


def name_at(x, y, margin=MARGIN):
    """지도의 (x, y)에 있는 가구 이름. 없으면 ''"""
    out = [(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)), n) for n, x0, x1, y0, y1 in known()]
    d, n = min(out, default=(math.inf, ""))
    return n if d <= margin else ""


def ahead(pose, dist, bearing=0.0):
    """pose(x, y, 방향)에서 bearing 쪽으로 dist 떨어진 곳의 가구 이름. 위치를 모르면 ''"""
    if pose is None or not math.isfinite(dist):
        return ""
    return name_at(pose[0] + dist * math.cos(pose[2] + bearing), pose[1] + dist * math.sin(pose[2] + bearing))


def ga(word):
    """'침대가', '소화기 받침이'"""
    return word + ("이" if (ord(word[-1]) - 0xAC00) % 28 else "가")
