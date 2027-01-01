"""집 안 불의 간단한 계산: 불의 세기, 방 온도, 천장 온도 센서, 소화. ROS 없이 돌아간다(시뮬레이션, 예행연습, 실험이 함께 쓴다).

불의 세기 Q [kW]   : t제곱 화재 Q = ALPHA t^2, 한곳에서 타는 동안은 CAP을 넘지 않다가 SPREAD초 뒤 옆으로 번진다
센서 위 기온       : 방 평균 온도 + Alpert의 천장 제트 식 (r > 0.18 H 이면 5.38 (Q/r)^(2/3) / H, 아니면 16.9 Q^(2/3) / H^(5/3))
방 평균 온도       : 방마다 하나의 온도로 보는 열수지 (벽으로 나가는 열, 문으로 섞이는 열)
센서               : 기온을 늦게 따라가는 1차 지연 + 잡음
복사열             : q = 0.35 Q / (4 pi r^2) [kW/m2]. 사람이 견디는 한계로 흔히 쓰는 2.5를 기준으로 한다
연기, 산소 부족, 재료별 차이는 계산하지 않는다. 실제 불을 예측하는 용도가 아니라 로봇의 판단 순서를 시험하는 용도다.
"""
import math

import numpy as np

from .paths import world_name

T0, H = 22.0, 2.3
ALPHA = {"slow": 0.00293, "medium": 0.01172, "fast": 0.0469}      # t제곱 화재의 표준 성장 계수 [kW/s^2]
CAP, SPREAD, MOST = 60.0, 260.0, 1500.0
CHI, LIMIT = 0.35, 2.5
RTI = 40.0                           # 센서의 느림 [(m s)^0.5]
#            x 범위, y 범위, 센서 자리
ROOMS = {"living_room": ((-5.84, -0.08), (-0.05, 5.74), (-2.9, 2.8)), "entrance": ((-0.08, 2.33), (-0.05, 0.87), (1.1, 0.4)),
         "bedroom": ((0.08, 2.25), (1.03, 5.74), (1.2, 3.0)), "kitchen": ((2.33, 8.02), (-0.05, 5.74), (5.2, 2.9))}
DOORS = [("living_room", "entrance", 0.9), ("entrance", "kitchen", 0.9), ("bedroom", "kitchen", 0.45)]        # 섞이는 정도 [kW/K]
if world_name() == "home":                                    # 마당이 있는 집에만 화장실이 있다
    ROOMS["bathroom"] = ((-3.42, -0.58), (5.90, 8.07), (-2.0, 7.0))
    DOORS.append(("living_room", "bathroom", 0.45))
SITES = {"stove": ("kitchen", 6.45, 5.36, 0.97), "outlet": ("living_room", -0.42, 3.30, 0.48)}               # 불이 나기 쉬운 곳
SITE_KO = {"stove": "가스레인지", "outlet": "텔레비전 옆 콘센트"}
NAMES = list(ROOMS)


def area(room):
    (x0, x1), (y0, y1), _ = ROOMS[room]
    return (x1 - x0) * (y1 - y0), 2 * (x1 - x0 + y1 - y0) * H


CAPACITY = np.array([1.2 * 1.005 * area(r)[0] * H for r in NAMES])                 # [kJ/K]
LOSS = np.array([0.012 * (area(r)[0] + area(r)[1]) for r in NAMES])                # [kW/K]


def room_of(x, y):
    for k, ((x0, x1), (y0, y1), _) in ROOMS.items():
        if x0 <= x <= x1 and y0 <= y <= y1:
            return k
    return None


def jet(q, r, h):
    """천장 제트가 방 온도보다 얼마나 뜨거운가 [K]"""
    q = np.maximum(q, 0.0)
    return np.where(r > 0.18 * h, 5.38 * (q / np.maximum(r, 0.18 * h)) ** (2 / 3) / h, 16.9 * q ** (2 / 3) / h ** (5 / 3))


def q_from_jet(dt, r, h):
    """천장 온도 상승 -> 불의 세기 (jet의 반대, r > 0.18 h)"""
    return r * (np.maximum(dt, 0.0) * h / 5.38) ** 1.5


def heat_at(q, r):
    """불에서 r m 떨어진 곳의 복사열 [kW/m2]"""
    return CHI * q / (4 * math.pi * np.maximum(r, 0.3) ** 2)


def keep_off(q, flux=1.0):
    """복사열이 flux 아래인 가장 가까운 거리 [m]"""
    return np.sqrt(CHI * np.maximum(q, 0.0) / (4 * math.pi * flux))


class Fire:
    """시뮬레이션의 불 하나와 네 방의 온도"""

    def __init__(self, seed=None):
        self.rng = np.random.default_rng(seed)
        self.clear()

    def clear(self):
        self.site, self.alpha, self.q, self.age, self.steady = None, 0.0, 0.0, 0.0, 0.0
        self.room = np.full(len(NAMES), T0)
        self.sensor = np.full(len(NAMES), T0)
        self.burned, self.agent, self.after, self.out_at = 0.0, 12.0, 0.0, None      # 탄 열량 [kJ], 남은 소화제 [s], 꺼진 뒤 더 뿌린 시간
        self.t, self.relit = 0.0, 0

    def start(self, site, alpha=ALPHA["medium"]):
        self.site, self.alpha, self.q, self.age, self.steady = site, alpha, 0.0, 0.0, 0.0
        self.agent, self.after, self.out_at, self.burned = 12.0, 0.0, None, 0.0

    def cook(self, kw=3.0):
        """불이 아니라 요리하는 열"""
        self.site, self.alpha, self.steady, self.q, self.out_at = "stove", 0.0, kw, 0.0, None

    @property
    def on(self):
        return self.site is not None and self.alpha > 0 and self.out_at is None

    def step(self, dt, spray=False, dist=1.6, miss=0.0):
        """spray: 소화제를 뿌리는 중인가. dist: 불까지 거리 [m], miss: 겨눈 방향이 빗나간 각도 [rad]"""
        self.t += dt
        hit = spray and self.agent > 0 and 0.7 < dist < 2.8 and abs(miss) < math.radians(14)
        if spray and self.agent > 0:
            self.agent -= dt
        if self.on:
            self.age += dt
            grow = 2 * math.sqrt(self.alpha * max(self.q, 0.02))
            if self.q >= CAP and self.age < SPREAD:
                grow = 0.0
            self.q = min(MOST, self.q + grow * dt)
            if hit:
                self.q -= dt * 11.0 * self.rng.uniform(0.7, 1.1) * (1 - 0.5 * abs(miss) / math.radians(14))
            if self.q <= 0:
                self.q, self.out_at, self.after = 0.0, self.t, 0.0
        elif self.out_at is not None:
            self.after += dt * hit
            if self.after < 2.0 and self.t - self.out_at > 8.0:      # 불꽃만 꺼지고 덜 식었다: 다시 붙는다
                self.out_at, self.q, self.age, self.relit = None, 1.0, 5.0, self.relit + 1
        q = np.zeros(len(NAMES))
        heat = self.q + self.steady
        if self.site:
            q[NAMES.index(SITES[self.site][0])] = heat
        flow = np.zeros(len(NAMES))
        for a, b, k in DOORS:
            i, j = NAMES.index(a), NAMES.index(b)
            f = k * (self.room[i] - self.room[j])
            flow[i] -= f
            flow[j] += f
        self.room = self.room + dt * ((1 - CHI) * q + flow - LOSS * (self.room - T0)) / CAPACITY
        self.burned += self.q * dt
        for i, k in enumerate(NAMES):
            gas, u = self.room[i], 0.1
            if self.site and SITES[self.site][0] == k and heat > 0:
                _, x, y, z = SITES[self.site]
                r, h = math.dist((x, y), ROOMS[k][2]), H - z
                gas = gas + float(jet(heat, r, h))
                u = max(u, 0.195 * heat ** (1 / 3) * h ** 0.5 / max(r, 0.2) ** (5 / 6))
            self.sensor[i] += dt * math.sqrt(u) / RTI * (gas - self.sensor[i])

    def read(self):
        """온도 센서 값 {방: 도}"""
        return {k: round(float(v + self.rng.normal(0, 0.15)), 2) for k, v in zip(NAMES, self.sensor)}


# ---------------------------------------------------------------- 로봇 쪽: 불 알아채기
RATE, RISE, FIXED = 8.3, 6.0, 57.0   # 1분에 오르는 온도 [도], 평소보다 오른 온도 [도], 정온식 기준 [도]


class Watch:
    """온도 센서 값만 보고 불을 알아챈다. 온도가 빨리 오르거나(차동식) 기준을 넘으면(정온식) 경보."""

    def __init__(self, rate=RATE, rise=RISE, fixed=FIXED, window=20.0, need=3):
        self.rate, self.rise, self.fixed, self.window, self.need = rate, rise, fixed, window, need
        self.h, self.base, self.count = {k: [] for k in NAMES}, {}, dict.fromkeys(NAMES, 0)

    def add(self, t, temps):
        """값을 넣고, 경보를 울릴 방과 이유를 돌려준다: (방, 'rate'|'fixed') 또는 None"""
        found = None
        for k, v in temps.items():
            h = self.h[k]
            h.append((t, v))
            while t - h[0][0] > 600:
                h.pop(0)
            old = [x for s, x in h if t - s > 60]
            self.base[k] = float(np.median(old)) if len(old) > 20 else min(T0 + 3, float(np.median([x for _, x in h[:20]])))
            fast = self.slope(k, t) >= self.rate and v - self.base[k] >= self.rise
            self.count[k] = self.count[k] + 1 if fast or v >= self.fixed else 0
            if self.count[k] >= self.need and (found is None or v > temps[found[0]]):
                found = (k, "fixed" if v >= self.fixed else "rate")
        return found

    def slope(self, k, t=None):
        """최근 window초의 기울기 [도/분]"""
        h = self.h[k]
        t = t if t is not None else h[-1][0]
        a = np.array([p for p in h if t - p[0] <= self.window])
        if len(a) < 5 or a[-1, 0] - a[0, 0] < self.window * 0.4:
            return 0.0
        x = a[:, 0] - a[:, 0].mean()
        return float((x * (a[:, 1] - a[:, 1].mean())).sum() / (x * x).sum() * 60)

    def growth(self, room, site):
        """센서 값에서 불의 세기를 거꾸로 셈한다: (지금 Q [kW], 성장 계수 alpha). sqrt(Q)는 시간에 비례한다"""
        _, x, y, z = SITES[site]
        r, h, now = math.dist((x, y), ROOMS[room][2]), H - z, self.h[room][-1][0]
        a = np.array([p for p in self.h[room] if now - p[0] <= 300])
        if len(a) < 10:
            return 5.0, ALPHA["medium"]
        u = 0.45                                             # 천장 제트의 대략 빠르기로 센서의 늦음을 되돌린다
        k = np.ones(5) / 5
        s = np.convolve(a[:, 1], k, "valid")
        ts = np.convolve(a[:, 0], k, "valid")
        gas = s + np.gradient(s, ts) * RTI / math.sqrt(u)
        # 방 평균 온도는 재지 못하므로 함께 셈한다. 빼지 않으면 불이 그대로여도 방이 더워지는 만큼 커진 것으로 본다
        i, mean, q = NAMES.index(room), self.base[room], np.zeros(len(gas))
        out = LOSS[i] + 0.6 * sum(c for x1, x2, c in DOORS if room in (x1, x2))
        for n, g in enumerate(gas):
            q[n] = float(q_from_jet(g - mean, r, h)) if g - self.base[room] > 1.0 else 0.0
            step = ts[n] - ts[n - 1] if n else 0.0
            mean += step * ((1 - CHI) * q[n] - out * (mean - self.base[room])) / CAPACITY[i]
        q, ts = q[-26:], ts[-26:]
        half = len(q) // 2
        sq = np.sqrt(np.maximum(q[half:], 0.01))
        slope = np.polyfit(ts[half:], sq, 1)[0] if len(sq) > 3 else 0.1
        return float(np.median(q[-4:])), float(np.clip(slope, 0.03, 0.4) ** 2)
