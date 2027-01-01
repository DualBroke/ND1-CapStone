"""시뮬레이션 속 사람이 지날 수 있는 곳 (person_sim, person_keys). 사람 모형은 벽을 뚫을 수 있어서 지도를 보고 막는다.

침대와 로봇 팔 작업대는 지도에 없어서 따로 더한다. 작업대는 팔이 켜져 있을 때(/arm/state)만 있다.
"""
import heapq
import math

import numpy as np

from .arm_model import COUNTER, STATION
from .map_check import MapCheck

BED = (0.55, 1.95)              # 침대 가운데 (0.9 x 1.6 m, 높이 0.4)
BODY = 0.15                     # 벽에서 두는 거리 [m]. 0.2면 앞문과 그 앞 우체통 사이로 곧게 지날 폭이 10 cm뿐이다
BED_BOX = (*BED, 0.45, 0.8)     # 가운데 x, y와 크기의 절반 [m]
COUNTER_BOX = (*STATION[:2], COUNTER[1], COUNTER[0])      # 팔 받침이 90도 돌아 있어 x와 y가 바뀐다


class Walls:
    """사람이 설 수 없는 곳(no): 지도의 벽과 가구에서 BODY 안. solid는 벽과 가구 그 자체"""

    def __init__(self):
        m = MapCheck()
        self.res, self.ox, self.oy = m.res, m.ox, m.oy
        self.solid = m.occ.copy()
        n = math.ceil(BODY / m.res)
        h, w = m.occ.shape
        pad = np.pad(m.occ, n)
        self.no = np.zeros_like(m.occ)
        for dy in range(-n, n + 1):
            for dx in range(-n, n + 1):
                if math.hypot(dx, dy) * m.res <= BODY:
                    self.no |= pad[n + dy:n + dy + h, n + dx:n + dx + w]
        self.add(BED_BOX)

    def add(self, box):
        cx, cy, hx, hy = box
        h, w = self.no.shape
        x = self.ox + (np.arange(w) + 0.5) * self.res
        y = (self.oy + (h - 0.5 - np.arange(h)) * self.res)[:, None]
        self.no |= np.hypot(np.maximum(abs(x - cx) - hx, 0), np.maximum(abs(y - cy) - hy, 0)) <= BODY

    def cell(self, x, y):
        """(행, 열)"""
        return self.no.shape[0] - 1 - math.floor((y - self.oy) / self.res), math.floor((x - self.ox) / self.res)

    def xy(self, c):
        return self.ox + (c[1] + 0.5) * self.res, self.oy + (self.no.shape[0] - 0.5 - c[0]) * self.res

    def at(self, grid, c):
        h, w = grid.shape
        return not (0 <= c[0] < h and 0 <= c[1] < w) or bool(grid[c])

    def blocked(self, x, y):
        return self.at(self.no, self.cell(x, y))

    def line(self, grid, a, b):
        """a에서 b까지 곧은 길에서 막힌 점이 이어지는지 [막혔나, ...] (반 칸 간격)"""
        n = max(1, math.ceil(math.dist(a, b) / (self.res / 2)))
        return [self.at(grid, self.cell(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)) for i in range(n + 1)]

    def clear(self, a, b):
        """곧게 걸어가도 되는가. 처음과 끝이 벽 가까이인 것은 봐준다: 사람도 로봇도 이미 거기 있다"""
        if any(self.line(self.solid, a, b)):
            return False
        hit = self.line(self.no, a, b)
        free = [i for i, h in enumerate(hit) if not h]
        return not free or not any(hit[free[0]:free[-1] + 1])

    def open_near(self, p):
        """p에서 벽을 지나지 않고 닿는 가장 가까운 빈 칸 (1.2 m 안). 없으면 None"""
        r0, c0 = self.cell(*p)
        n = round(1.2 / self.res)
        near = sorted((math.hypot(i, j), (r0 + i, c0 + j)) for i in range(-n, n + 1) for j in range(-n, n + 1))
        return next((c for _, c in near if not self.at(self.no, c) and not any(self.line(self.solid, p, self.xy(c)))), None)

    def route(self, a, b):
        """a에서 b까지 벽과 가구를 돌아가는 길 [(x, y), ...] (a는 빼고 b는 넣는다). 길이 없으면 None"""
        if self.clear(a, b):
            return [b]
        start, goal = self.open_near(a), self.open_near(b)
        if not start or not goal:
            return None
        cost, came, todo = {start: 0.0}, {start: None}, [(0.0, start)]
        while todo:
            _, c = heapq.heappop(todo)
            if c == goal:
                break
            for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                n, g = (c[0] + i, c[1] + j), cost[c] + math.hypot(i, j)
                if g < cost.get(n, math.inf) and not self.at(self.no, n):
                    cost[n], came[n] = g, c
                    heapq.heappush(todo, (g + math.dist(n, goal), n))
        else:
            return None
        cells, c = [], goal
        while c:
            cells.append(self.xy(c))
            c = came[c]
        cells = [*cells[::-1], b]
        out, here, i = [], a, 0
        while i < len(cells):                     # 곧게 갈 수 있는 가장 먼 점으로 이어 계단 모양을 편다
            far = next((k for k in range(len(cells) - 1, i, -1) if self.clear(here, cells[k])), i)
            here, i = cells[far], far + 1
            out.append(here)
        return out

    def reach(self, x, y, angle):
        """(x, y)에서 그 방향으로 갈 수 있는 거리 [m]. 이미 벽에 붙어 있으면 벗어날 때까지는 막지 않는다."""
        c, s, step = math.cos(angle), math.sin(angle), self.res / 2
        d, free = 0.0, not self.blocked(x, y)
        while d < 30:
            no = self.blocked(x + (d + step) * c, y + (d + step) * s)
            if no and free:
                break
            free = free or not no
            d += step
        return d if free else 0.0
