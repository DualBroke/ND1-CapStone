"""LiDAR로 사람 다리를 찾고 따라간다 (카메라 없이). 기상 확인, 안내, 따라가기가 함께 쓴다.

지도에 있는 벽·가구에서 떨어진 점만 남겨 덩어리로 묶고, 다리만 한 덩어리 두 개가 붙어 있으면 사람으로 본다.
한계: 다리 폭의 물건 두 개(의자 다리)도 사람으로 보일 수 있다. 그래서 처음 찾을 때는 가까운 것을,
      그다음에는 직전 위치에서 이어지는 것만 고른다. 누가 누구인지는 구별하지 못한다.
"""
import math

import numpy as np

CLOCK = ["열두", "한", "두", "세", "네", "다섯", "여섯", "일곱", "여덟", "아홉", "열", "열한"]


def clock(angle):
    """로봇이 보는 쪽을 12시로 한 방향 (반시계 각도 -> 시계 방향 말)"""
    return CLOCK[round(-angle / (math.pi / 6)) % 12] + " 시"


def meters(d):
    return f"{d:.1f}".rstrip("0").rstrip(".") + "미터"


class Seer:
    def __init__(self, mapcheck, far=0.22, near=0.12):
        self.m = mapcheck
        self.far, self.near = self._grow(far), self._grow(near)

    def _grow(self, r):
        """지도의 막힌 칸에서 r m 안"""
        k, out = int(round(r / self.m.res)), self.m.occ.copy()
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                if dx * dx + dy * dy <= k * k:
                    out |= np.roll(np.roll(self.m.occ, dy, 0), dx, 1)
        return out

    def points(self, ranges, angle_min, angle_inc, pose, near=False):
        """지도에 없는 점 [(x, y), ...] (지도 좌표, 빔 순서). 지도 밖은 뺀다."""
        r = np.asarray(ranges, float)
        a = angle_min + angle_inc * np.arange(len(r)) + pose[2]
        ok = np.isfinite(r) & (r > 0.12) & (r < 3.45)
        x, y = pose[0] + r[ok] * np.cos(a[ok]), pose[1] + r[ok] * np.sin(a[ok])
        i = np.floor((x - self.m.ox) / self.m.res).astype(int)
        j = self.m.occ.shape[0] - 1 - np.floor((y - self.m.oy) / self.m.res).astype(int)
        inside = (i >= 0) & (i < self.m.occ.shape[1]) & (j >= 0) & (j < self.m.occ.shape[0])
        x, y, i, j = x[inside], y[inside], i[inside], j[inside]
        free = ~(self.near if near else self.far)[j, i]
        return np.c_[x[free], y[free]]


    def open(self, pts):
        """점마다 벽과 가구에서 far m 넘게 떨어졌는가"""
        i = np.clip(np.floor((pts[:, 0] - self.m.ox) / self.m.res).astype(int), 0, self.m.occ.shape[1] - 1)
        j = np.clip(self.m.occ.shape[0] - 1 - np.floor((pts[:, 1] - self.m.oy) / self.m.res).astype(int), 0, self.m.occ.shape[0] - 1)
        return ~self.far[j, i]

    def off_wall(self, pts):
        """지도의 벽과 가구에서 떨어진 점만 (near m)"""
        i = np.floor((pts[:, 0] - self.m.ox) / self.m.res).astype(int)
        j = self.m.occ.shape[0] - 1 - np.floor((pts[:, 1] - self.m.oy) / self.m.res).astype(int)
        ok = (i >= 0) & (i < self.m.occ.shape[1]) & (j >= 0) & (j < self.m.occ.shape[0])
        ok[ok] = ~self.near[j[ok], i[ok]]
        return pts[ok]


def blobs(pts, gap=0.12):
    """이어진 점끼리 묶는다: [(x, y, 폭), ...]"""
    if len(pts) == 0:
        return []
    cut = np.nonzero(np.hypot(*np.diff(pts, axis=0).T) > gap)[0] + 1
    parts = np.split(pts, cut)
    if len(parts) > 1 and np.hypot(*(parts[0][0] - parts[-1][-1])) <= gap:     # 스캔의 처음과 끝은 이어져 있다
        parts[0] = np.r_[parts.pop(), parts[0]]
    return [(*p.mean(0), float(np.hypot(*(p.max(0) - p.min(0))))) for p in parts]


def people(pts):
    """사람 후보 [(x, y, 다리가 둘 보였나), ...]. 두 다리가 겹쳐 하나로 보이기도 한다."""
    legs = [b for b in blobs(pts) if b[2] < 0.22]
    out, used = [], set()
    for i, a in enumerate(legs):
        near = [(math.hypot(a[0] - b[0], a[1] - b[1]), j) for j, b in enumerate(legs) if j > i and j not in used]
        if i not in used and near and min(near)[0] < 0.42:
            j = min(near)[1]
            used |= {i, j}
            out.append(((a[0] + legs[j][0]) / 2, (a[1] + legs[j][1]) / 2, True))
    out += [(a[0], a[1], False) for i, a in enumerate(legs) if i not in used]
    out += [(b[0], b[1], False) for b in blobs(pts) if 0.22 <= b[2] < 0.45]
    return out


class Track:
    """한 사람을 이어서 따라간다. 시각은 부르는 쪽이 준다(시뮬레이션 시간)."""

    def __init__(self, gate=0.45, widen=0.6, most=2.5):
        self.gate, self.widen, self.most = gate, widen, most
        self.xy, self.seen = None, -1e9

    def start(self, cands, at, now, reach=2.5):
        """at에서 reach m 안의 가장 가까운 사람. 두 다리가 보인 후보를 먼저 고른다."""
        c = [(not p[2], math.hypot(p[0] - at[0], p[1] - at[1]), p) for p in cands]
        c = [v for v in c if v[1] < reach]
        if c:
            self.xy, self.seen = min(c)[2][:2], now
        return bool(c)

    def update(self, cands, now):
        """안 보인 시간이 길수록 넓게 찾는다. 이번에 보였으면 True"""
        if self.xy is None:
            return False
        lost = max(0.0, now - self.seen - 0.4)
        gate = min(self.most, self.gate + self.widen * lost)
        c = [(math.hypot(p[0] - self.xy[0], p[1] - self.xy[1]), p) for p in cands]
        # 오래 놓쳤으면 두 다리가 보여야 한다. 단, 마지막으로 본 곳에서 1 m 안이면 하나로 보여도 된다: 모퉁이에서 옆모습을
        # 보면 두 다리가 겹쳐 하나로 보이는데, 바로 뒤에 선 사람을 끝내 못 찾았다(점검 G3, 2026-12-31).
        c = [v for v in c if v[0] < gate and (v[1][2] or lost < 1.0 or v[0] < 1.0)]
        if c:
            self.xy, self.seen = min(c)[1][:2], now
        return bool(c)
