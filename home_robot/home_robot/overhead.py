"""머리 센서로 LiDAR가 못 보는 물건을 찾는다: 매달린 등, 열린 찬장 문, 벽 선반처럼 바닥에는 없고 가슴이나 머리 높이에 있는 것.

LiDAR는 바닥에서 18 cm 높이만 본다. 머리(높이 1.47 m)의 깊이 센서가 본 점 가운데 지도에 있는 벽·가구에서 떨어진 것만
0.1 m 칸에 모으고, 이어진 칸을 하나의 물건으로 묶는다. 한 번 본 물건은 기억해 다음 길을 고를 때 쓴다(rehearse.py).
"""
import math
import time

import numpy as np

CELL, NEED, MOST = 0.10, 3, 12      # 칸 크기 [m], 이만큼 여러 번 보여야 물건으로 친다, 기억하는 횟수의 끝
LOW, HIGH = 0.30, 2.05              # 살피는 높이 [m]
SIGHT = 3.2                         # 이보다 먼 점은 쓰지 않는다 [m]
MOVES = 10.0                        # 바닥부터 머리까지 이어진 것은 사람일 수 있다. 안 보이면 이만큼만 기억한다 [초]


class Overhead:
    def __init__(self, mapcheck, margin=0.25, furniture=()):
        from .person import Seer
        self.m, self.grown = mapcheck, Seer(mapcheck, far=margin, near=0.05).far
        self.last = None
        self.furniture = furniture          # 늘 있는 가구 [(x0, x1, y0, y1), ...]
        self.cells = {}                     # (i, j) -> [횟수, 가장 낮은 높이, 가장 높은 높이, 마지막 시각]

    def add(self, pts, pose, height, people=()):
        """pts: 센서 좌표의 점 (n, 3). pose: 센서의 (x, y, yaw). height: 센서 높이. people: 물건으로 치지 않을 사람 자리"""
        if self.last and math.dist(self.last[:2], pose[:2]) > 0.5:      # 위치를 새로 잡았다: 틀린 자리에 적은 것을 버린다
            self.cells.clear()
        self.last = pose
        p = pts[np.isfinite(pts).all(1)]
        r = np.hypot(p[:, 0], p[:, 1])
        p = p[(r > 0.5) & (r < SIGHT)]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x, y, z = pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1], height + p[:, 2]
        ok = (z > LOW) & (z < HIGH)
        for px, py in people:
            ok &= np.hypot(x - px, y - py) > 0.55
        for x0, x1, y0, y1 in self.furniture:
            ok &= ~((x > x0 - 0.25) & (x < x1 + 0.25) & (y > y0 - 0.25) & (y < y1 + 0.25) & (z < 1.0))
        x, y, z = x[ok], y[ok], z[ok]
        i, j = np.floor((x - self.m.ox) / self.m.res).astype(int), self.m.occ.shape[0] - 1 - np.floor((y - self.m.oy) / self.m.res).astype(int)
        inside = (i >= 0) & (i < self.m.occ.shape[1]) & (j >= 0) & (j < self.m.occ.shape[0])
        x, y, z, i, j = (v[inside] for v in (x, y, z, i, j))
        free = ~self.grown[j, i]
        x, y, z = x[free], y[free], z[free]
        now, seen = time.time(), {}
        for a, b, h in zip(np.floor(x / CELL).astype(int).tolist(), np.floor(y / CELL).astype(int).tolist(), z.tolist()):
            k = seen.setdefault((a, b), [h, h])
            k[0], k[1] = min(k[0], h), max(k[1], h)
        for k, (lo, hi) in seen.items():
            v = self.cells.setdefault(k, [0, lo, hi, now])
            v[0], v[1], v[2], v[3] = min(MOST, v[0] + 1), min(v[1], lo), max(v[2], hi), now
        for k in [k for k, v in self.cells.items() if v[1] < 0.9 and any(math.hypot((k[0] + 0.5) * CELL - px, (k[1] + 0.5) * CELL - py) < 0.45 for px, py in people)]:
            del self.cells[k]                   # 사람이 지금 있는 자리에 적힌 것은 그 사람이다
        for k in list(self.cells):              # 보여야 할 자리인데 안 보이면 잊는다(치운 물건)
            if k in seen:
                continue
            v = self.cells[k]
            dx, dy = (k[0] + 0.5) * CELL - pose[0], (k[1] + 0.5) * CELL - pose[1]
            d, a = math.hypot(dx, dy), math.remainder(math.atan2(dy, dx) - pose[2], 2 * math.pi)
            up = math.atan2((v[1] + v[2]) / 2 - height, max(d, 0.1))
            if 0.7 < d < 2.4 and abs(a) < math.radians(38) and math.radians(-55) < up < math.radians(16) and self.m.open_line(pose[:2], (pose[0] + dx, pose[1] + dy), 0.3):
                v[0] -= 0.5
                if v[0] <= 0:
                    del self.cells[k]

    def things(self):
        """[{"x", "y", "r", "low", "high"}, ...]"""
        left, out = {k for k, v in self.cells.items() if v[0] >= NEED}, []
        while left:
            todo, part = [left.pop()], []
            while todo:
                c = todo.pop()
                part.append(c)
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        n = (c[0] + di, c[1] + dj)
                        if n in left:
                            left.remove(n)
                            todo.append(n)
            xy = (np.array(part) + 0.5) * CELL
            mid = (xy.min(0) + xy.max(0)) / 2
            v = [self.cells[c] for c in part]
            if min(a[1] for a in v) < 0.6 and max(a[2] for a in v) > 1.4 and len(part) < 40 and time.time() - max(a[3] for a in v) > MOVES:
                continue
            out.append({"x": round(float(mid[0]), 2), "y": round(float(mid[1]), 2), "r": round(float(np.hypot(*(xy - mid).T).max()) + CELL / 2, 2),
                        "low": round(min(a[1] for a in v), 2), "high": round(max(a[2] for a in v), 2)})
        return sorted(out, key=lambda t: (t["x"], t["y"]))
