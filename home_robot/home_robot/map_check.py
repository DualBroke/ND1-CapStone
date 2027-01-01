"""추정 위치가 믿을 만한지 LiDAR로 확인한다 (도착 확인에 쓴다).

위치 추정(AMCL)은 지도에 없는 큰 물건 옆에서 끌려가기도 한다. 목표가 상자로 막힌 문제에서 실제로는 1.5 m 떨어져
있는데 도착했다고 확인한 일이 있었다(2026-12-31 시험). 위치로 완료를 판정해도 그 위치가 틀리면 소용이 없다.

방법: 추정 위치에서 지도로 "벽까지 이만큼이어야 한다"를 계산하고 LiDAR 값과 비교한다.
  - LiDAR가 벽보다 짧다: 지도에 없는 물건이 앞에 있을 수 있다. 위치가 틀렸다는 근거가 아니다.
  - LiDAR가 벽보다 길다: 벽을 뚫고 볼 수는 없으므로 위치가 틀렸다는 근거다. 이런 빔의 비율이 through다.
벽만 비교하고 가구는 뺀다. 주방 탁자, 우체통, 식탁 다리는 지도에는 있지만 LiDAR 높이에서는 비어 있어서, 맞는 위치에서도
뚫고 본 것으로 나왔다(주방에서 항상 0.19). 가구는 옮겨지기도 한다.
"""
import math

import numpy as np
import yaml

from .paths import map_yaml

THROUGH_MAX = 0.05      # 이보다 크면 위치를 믿지 않는다 (아래 NEAR와 함께 정함)
NEAR_YAW = np.deg2rad(np.arange(-30, 31, 5))        # 추정 위치에서 이만큼 안의 자세 가운데 가장 잘 맞는 것으로 본다
NEAR_XY = (0.0, -0.075, 0.075, -0.15, 0.15)
# 미끄러운 바닥에서는 0.1 m 안에 도착하고도 방향이 0.1~0.7 rad 틀어져, 추정 자세만 보면 정상 도착의 49%를 의심했다.
# 멈춘 자리 300곳(tools/check_fit.py)에서 정상 위치를 의심한 비율: 보통 바닥 0.8%, 미끄러운 바닥 1.6%.
# 0.5 m 넘게 틀린 위치를 잡아낸 비율: 82%
# 간격은 0.15 m였다가 0.075 m로 줄였다. 현관은 문틈으로 빠져나가는 빔이 있어, 추정 위치가 10 cm만 어긋나도 정상 도착의
# 10%를 의심했다(평가 시드 105의 3번). 줄인 뒤 0%, 다른 장소는 줄이기 전에도 0% (tools/scan_places.py 기록으로 계산).
TOL = 0.3               # 벽보다 이만큼 넘게 길면 뚫고 본 것으로 센다 [m]
WALL_CELLS = 60         # 가로나 세로가 이만큼(3 m) 되는 덩어리만 벽으로 본다 (주방 탁자는 2.7 m)
FAR = 3.2               # LiDAR가 볼 수 있는 거리(3.5 m) 안의 벽만 비교한다 [m]


def walls(occ):
    """지도에서 벽만 남긴다: 한 칸 두께의 선(가상 울타리, 다리)과 벽에 이어지지 않은 덩어리(가구)를 뺀다."""
    core = occ[:-1, :-1] & occ[1:, :-1] & occ[:-1, 1:] & occ[1:, 1:]
    thick = np.zeros_like(occ)
    for dy in (0, 1):
        for dx in (0, 1):
            thick[dy:occ.shape[0] - 1 + dy, dx:occ.shape[1] - 1 + dx] |= core
    left, parts = set(zip(*(v.tolist() for v in np.nonzero(thick)))), []
    while left:                                   # 이어진 칸끼리 묶는다
        todo = [left.pop()]
        part = list(todo)
        while todo:
            y, x = todo.pop()
            for c in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if c in left:
                    left.remove(c)
                    todo.append(c)
                    part.append(c)
        parts.append(part)
    out = np.zeros_like(occ)
    for part in parts:
        ys, xs = zip(*part)
        if max(max(ys) - min(ys), max(xs) - min(xs)) >= WALL_CELLS:
            out[ys, xs] = True
    return out


def read_pgm(path):
    b = open(path, "rb").read()
    parts, i = [], 0
    while len(parts) < 4:                         # P5 폭 높이 최댓값 (주석 줄은 건너뛴다)
        if b[i:i + 1] == b"#":
            i = b.index(b"\n", i) + 1
        elif b[i:i + 1].isspace():
            i += 1
        else:
            j = i
            while not b[j:j + 1].isspace():
                j += 1
            parts.append(b[i:j])
            i = j
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(b, np.uint8, w * h, i + 1).reshape(h, w)


class MapCheck:
    def __init__(self, path=None):
        path = path or map_yaml()
        info = yaml.safe_load(open(path, encoding="utf-8"))
        self.occ = read_pgm(path.parent / info["image"]) < 90
        self.res, (self.ox, self.oy) = info["resolution"], info["origin"][:2]
        self.wall = walls(self.occ)
        self.steps = np.arange(0.12, 3.5, 0.04)

    def cast(self, x, y, angles):
        """(x, y)에서 각 방향으로 벽까지의 거리. 3.5 m 안에 벽이 없으면 9."""
        X = x + np.cos(angles)[:, None] * self.steps
        Y = y + np.sin(angles)[:, None] * self.steps
        i = np.floor((X - self.ox) / self.res).astype(int)
        j = self.occ.shape[0] - 1 - np.floor((Y - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (i < self.occ.shape[1]) & (j >= 0) & (j < self.occ.shape[0])
        hit = np.zeros(X.shape, bool)
        hit[ok] = self.wall[j[ok], i[ok]]
        return np.where(hit.any(1), self.steps[hit.argmax(1)], 9.0)

    def at(self, x, y, grid=None):
        """(x, y)의 칸이 막혔는가. 지도 밖은 막힌 것으로 본다"""
        i, j = int((x - self.ox) / self.res), self.occ.shape[0] - 1 - int((y - self.oy) / self.res)
        g = self.occ if grid is None else grid
        return not (0 <= i < g.shape[1] and 0 <= j < g.shape[0]) or bool(g[j, i])

    def open_line(self, a, b, short=0.0):
        """a에서 b까지 벽이 없는가 (b 앞 short m는 보지 않는다). 가구는 낮으므로 가리지 않는 것으로 친다"""
        d = math.dist(a, b)
        return all(not self.at(a[0] + (b[0] - a[0]) * s / d, a[1] + (b[1] - a[1]) * s / d, self.wall) for s in np.arange(0.1, d - short, 0.04))

    def one(self, x, y, yaw, r, angles):
        wall = self.cast(x, y, yaw + angles)
        wall = np.max([np.roll(wall, k) for k in (-1, 0, 1)], axis=0)  # 빔 하나(2도) 차이는 봐준다
        seen = wall < FAR
        return float((r[seen] > wall[seen] + TOL).mean()) if seen.sum() > 5 else 0.0

    def through(self, pose, ranges, angle_min, angle_inc):
        """벽을 뚫고 본 빔의 비율 (0~1). pose는 지도에서 LiDAR의 (x, y, yaw). 근처 자세 가운데 가장 작은 값."""
        r = np.asarray(ranges, dtype=float)
        step = max(1, round(math.radians(2) / abs(angle_inc)))
        angles = (angle_min + angle_inc * np.arange(len(r)))[::step]
        r = np.where(np.isfinite(r) & (r > 0.1), r, 9.0)[::step]
        best = self.one(*pose, r, angles)
        for dx in NEAR_XY:
            for dy in NEAR_XY:
                for t in NEAR_YAW:
                    if best <= THROUGH_MAX:
                        return best
                    best = min(best, self.one(pose[0] + dx, pose[1] + dy, pose[2] + t, r, angles))
        return best
