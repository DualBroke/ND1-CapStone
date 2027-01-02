"""마당이 있는 집(home 월드)을 만든다: 벽·창·가구·무늬 -> Gazebo 월드와 정답 지도.

  bash tools/setup_home.sh          # 처음 한 번: 가구 모델 내려받기 (AWS RoboMaker Small House, MIT-0)
  python3 tools/make_home.py        # home_robot/worlds/home.world, worlds/capstone_home(무늬), maps/home.pgm·yaml

집을 고치려면 아래 WALLS(벽), PROPS(가구), DECO(꾸미기)를 고치고 다시 실행한다. 단위 m, 좌표는 지도와 같다.
장소(places.yaml), 침대(person_sim), 팔 작업대(arm_model), 앞문의 자리는 house 월드와 같게 두었다. 그래서 같은 명령과
평가 시나리오를 두 월드에서 모두 쓴다. 확인: python3 tools/check_places.py home
가구의 부딪히는 모양은 메시를 높이별로 잘라 상자 몇 개로 바꾼다. 메시를 그대로 쓰면 계산이 느리고, 범위 상자로 하면
탁자 밑이나 ㄱ자 소파 안쪽까지 막힌다.
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sculpt import Sculpt                                # noqa: E402
from sdf_to_map import pose_matrix                       # noqa: E402

ROOT = Path(__file__).resolve().parents[1] / "home_robot"
AWS = Path.home() / ".cache/aws_small_house/models"
PRE = "aws_robomaker_residential_"
MODEL = ROOT / "worlds/capstone_home"
H, T = 2.3, 0.16                     # 벽 높이, 두께
RES = 0.05                           # 지도 한 칸
LOW, MID, TOP = 0.03, 0.27, 0.6      # 충돌 상자의 층: 바퀴 로봇과 LiDAR(0.17)가 만나는 아래층, 그보다 높은 몸이 만나는 위층

# ---------------------------------------------------------------- 집의 구조
# (x0, y0, x1, y1, 왼쪽 면, 오른쪽 면): 시작점에서 끝점을 볼 때 왼쪽·오른쪽 면의 무늬
W, E = -5.92, 8.1                    # 서쪽, 동쪽 벽의 가운데 선
S, N = -0.125, 5.82
BW, BE, BN = -3.5, -0.5, 8.15          # 화장실의 서쪽, 동쪽, 북쪽 벽. 거실 북쪽 벽에 붙어 있다
WET = 0.15                           # 화장실 바닥의 마찰 계수 (물기). 다른 바닥은 100
WALLS = [
    (W, S, 0.70, S, "paper", "brick"), (1.55, S, E, S, "tile_wall", "brick"),          # 앞벽 (앞문 x 0.70~1.55)
    (E, S, E, N, "tile_wall", "brick"),
    (E, N, 2.33, N, "tile_wall", "brick"), (2.33, N, 0.0, N, "paper_blue", "brick"), (0.0, N, BE, N, "paper", "brick"),
    (BE, N, -1.45, N, "paper", "tile_wall"), (-2.35, N, BW, N, "paper", "tile_wall"), (BW, N, W, N, "paper", "brick"),       # 거실 | 화장실 (문 x -2.35~-1.45)
    (BE, N + T / 2, BE, BN, "tile_wall", "brick"), (BE, BN, BW, BN, "tile_wall", "brick"), (BW, BN, BW, N + T / 2, "tile_wall", "brick"),      # 화장실
    (W, N, W, S, "paper_green", "brick"),
    (0.0, 0.95, 0.0, N, "paper", "paper_blue"),                                        # 거실 | 침실
    (0.0, 0.95, 2.33, 0.95, "paper_blue", "paper"),                                    # 침실 | 현관 복도
    (2.33, 0.95, 2.33, 4.18, "paper_blue", "paper"), (2.33, 5.06, 2.33, N, "paper_blue", "paper"),   # 침실 | 주방 (문 y 4.18~5.06)
]
DOORS = [(0.70, S, 1.55, S), (-1.45, N, -2.35, N), (2.33, 4.18, 2.33, 5.06)]
FLOORS = [("deck", W, -2.45, E, S), ("oak", W, S, 2.33, N), ("oak_dark", 0.0, 0.95, 2.33, N), ("tile", 2.33, S, E, N), ("bath", BW, N, BE, BN)]
YARD = (-5.92, -5.0, 8.1)            # 울타리: 서쪽 x, 남쪽 y, 동쪽 x

# (모델, x, y, 방향[도], 바닥에서 높이, 부딪히는가, 크기배율)   부딪히는가: 1 메시대로, 2 지도에서만 바닥 전체를 막음, 3 LiDAR에도 바닥 전체가 막힘, 0 장식
# 벽에 붙은 책상은 3으로 한다. 2로 하면 지도에서는 벽의 일부인데 LiDAR는 다리 사이로 뚫고 봐서, 위치 확인(map_check)이 틀렸다고 의심한다
PROPS = [
    # 거실
    ("Sofa_01", -4.62, 4.50, 0, 0, 1, 1), ("CoffeeTable_01", -2.72, 2.70, 90, 0, 2, 1), ("SofaB_01", -5.25, 2.35, 0, 0, 1, 1),
    ("TVCabinet_01", -0.27, 3.30, 180, 0, 1, (0.6, 1, 1)), ("TV_01", -0.10, 3.30, 180, 0.72, 0, 1),
    ("AirconditionerB_01", -0.40, 5.45, 225, 0, 1, 1), ("ReadingDesk_01", -5.55, 0.62, 180, 0, 3, 1), ("ChairA_01", -5.10, 0.70, 90, 0, 3, 1),
    ("ShoeRack_01", -3.05, 0.13, 180, 0, 1, 1),
    # 침실
    ("NightStand_01", 1.32, 1.20, 0, 0, 1, 0.6), ("Wardrobe_01", 0.62, 5.40, 0, 0, 1, 1), ("Trash_01", 2.05, 1.25, 0, 0, 1, 0.8),
    # 주방
    ("KitchenCabinet_01", 6.40, 4.45, 270, 0, 1, 1), ("Refrigerator_01", 4.20, 5.28, 0, 0, 1, 1), ("KitchenTable_01", 4.95, 2.80, 0, 0, 2, 1),
    ("ChairD_01", 5.62, 3.25, 180, 0, 2, 1), ("ChairD_01", 5.62, 2.35, 180, 0, 2, 1), ("ChairD_01", 4.28, 3.25, 0, 0, 2, 1),
    ("ChairD_01", 4.28, 2.35, 0, 0, 2, 1), ("Tableware_01", 4.95, 3.2, 90, 0.80, 0, 1), ("Vase_01", 4.95, 2.6, 0, 0.80, 0, 1),
    ("Rangehood_01", 6.5, 5.5, 270, 1.35, 0, 1), ("CookingBench_01", 6.5, 5.42, 270, 0.92, 0, 1),
    ("Trash_01", 3.35, 5.50, 0, 0, 1, 1),
    # 마당
    ("BalconyTable_01", 4.6, -1.55, 0, 0, 2, 1.5), ("ChairD_01", 5.45, -1.55, 180, 0, 2, 1), ("ChairD_01", 3.75, -1.55, 0, 0, 2, 1),
]
WINDOWS = [(-4.6, S, 0), (-2.0, S, 0), (4.2, S, 0), (-4.55, N, 0, 1.5), (W, 1.6, 90), (E, 1.6, 90), (3.0, N, 0, 0.9)]     # 가운데 x, y, 방향, 폭
RUGS = [("rug", -2.75, 2.75, 2.6, 2.3), ("rug_blue", 1.45, 2.9, 1.1, 1.9), ("mat", 1.12, 0.32, 0.8, 0.5), ("mat", 1.12, -0.55, 0.8, 0.45), ("mat", -1.9, 5.45, 0.75, 0.42)]
ARTS = [("art1", 0.0, 1.45, 180, 0.9, 0.65), ("art2", 0.5, 0.95, 270, 0.5, 0.65), ("art3", 1.8, 0.95, 270, 0.5, 0.65),
        ("art4", 2.33, 2.5, 0, 0.9, 0.65), ("art2", 0.0, 2.2, 0, 0.7, 0.55), ("art3", 2.33, 3.3, 180, 0.5, 0.65)]
PLANTS = [(-5.5, 1.45, 0.75), (-0.42, 0.95 + 0.4, 0.6), (7.7, 0.35, 0.8), (2.72, 0.32, 0.0)]     # x, y, 크기 (0이면 놓지 않음)
HEDGES = [(-5.55, -4.72, 1.05, -4.72), (2.35, -4.72, 7.75, -4.72)]                                # 울타리 안쪽 산울타리
TREES = [(-7.4, -3.2, 1.2), (-3.6, -6.6, 1.0), (4.0, -6.9, 1.3), (9.7, -2.6, 1.1), (9.9, 3.8, 1.3), (-7.8, 3.0, 1.3), (1.9, 8.4, 1.2), (5.5, 8.6, 1.4)]


# ---------------------------------------------------------------- 무늬 (이어 붙여도 이음매가 없다)
SIZE = {"oak": (2.4, 1.2), "oak_dark": (2.4, 1.2), "bath": (0.8, 0.8), "tile": (1.2, 1.2), "deck": (2.4, 1.2), "grass": (3, 3), "brick": (1.2, 0.9),
        "paper": (1.5, 1.5), "paper_green": (1.5, 1.5), "paper_blue": (1.5, 1.5), "tile_wall": (0.6, 0.6), "leaf": (0.8, 0.8),
        "fence": (1.0, 1.0), "stone": (1.0, 1.0)}      # 무늬 한 장의 실제 크기 [m]. 없으면 한 장을 늘여 붙인다
rng = np.random.default_rng(7)


def noise(h, w, *sig):
    """겹친 잡음 -1~1쯤. sig: (세로, 가로) 번짐"""
    out = np.zeros((h, w))
    for s in sig:
        a = ndimage.gaussian_filter(rng.normal(size=(h, w)), s, mode="wrap")
        out += a / a.std()
    return out / len(sig)


def planks(rows, length, base, gap, vary, w=1024, h=512):
    """마룻널: 줄마다 이음매가 어긋나고 널마다 색과 결이 다르다"""
    img, rh = np.zeros((h, w, 3)), h // rows
    grain = noise(h, w, (1.2, 45), (3, 90))
    ring = noise(h, w, (10, 120))
    for r in range(rows):
        off, n = int(rng.integers(0, w)), max(1, round(w / length))
        lw = w // n
        for k in range(n):
            tone = 1 + vary * rng.normal()
            tint = np.array(base) * tone * (1 + 0.02 * rng.normal(size=3))
            xs = (np.arange(k * lw, (k + 1) * lw if k < n - 1 else w) + off) % w
            sh = int(rng.integers(0, h))
            g = np.roll(grain, sh, 0)[r * rh:(r + 1) * rh][:, xs]
            q = np.roll(ring, sh, 0)[r * rh:(r + 1) * rh][:, xs]
            img[r * rh:(r + 1) * rh, xs] = tint * (1 + 0.045 * g + 0.06 * np.sin(6 * q))[..., None]
            img[r * rh:(r + 1) * rh, xs[:gap]] *= 0.55
        img[r * rh:r * rh + gap] *= 0.55
    return img


def grout(img, nx, ny, w, color, shift=0.0):
    H0, W0 = img.shape[:2]
    for r in range(ny):
        y = r * H0 // ny
        img[y:y + w] = color
        for c in range(nx):
            x = int((c + (r % 2) * shift) * W0 / nx)
            img[y:y + H0 // ny, x:x + w] = color
    return img


def textures():
    t, n = {}, 512
    t["oak"] = planks(8, 620, (196, 158, 112), 2, 0.05)
    t["oak_dark"] = planks(8, 620, (146, 104, 70), 2, 0.06)
    t["deck"] = planks(10, 1024, (150, 108, 76), 5, 0.07)
    m = noise(1024, 1024, (60, 60), (25, 25))
    vein = np.exp(-(noise(1024, 1024, (45, 45), (18, 18)) / 0.05) ** 2)
    a = np.array([206, 202, 194]) * (1 + 0.018 * m - 0.07 * vein)[..., None]
    t["tile"] = grout(a, 2, 2, 5, (158, 154, 147))
    a = np.array([112, 148, 78]) * (1 + 0.17 * noise(1024, 1024, (1, 1), (2.5, 1.2)) + 0.03 * noise(1024, 1024, (40, 40)))[..., None]
    a[..., 0] += 4 * noise(1024, 1024, (50, 50))
    t["grass"] = a
    a, rows, cols = np.zeros((768, 1024, 3)), 12, 5
    for r in range(rows):
        for c in range(-1, cols + 1):
            x = int((c + 0.5 * (r % 2)) * 1024 / cols)
            tone = np.array([178, 118, 92]) * (1 + 0.09 * rng.normal()) * (1 + 0.02 * rng.normal(size=3))
            if c in (-1, cols):
                rng.normal()
            a[r * 64:(r + 1) * 64, max(0, x):max(0, x + 1024 // cols + 1)] = tone
    for r in range(rows):                                # 오른쪽 끝에서 잘린 벽돌은 왼쪽 끝과 같은 색이어야 이어진다
        if r % 2:
            half = 1024 // cols // 2
            a[r * 64:(r + 1) * 64, :half] = a[r * 64, -1]
    a *= (1 + 0.06 * noise(768, 1024, (1, 1), (6, 6)))[..., None]
    t["brick"] = grout(a, cols, rows, 7, (205, 198, 188), 0.5)
    for k, c in (("paper", (236, 231, 222)), ("paper_green", (158, 174, 156)), ("paper_blue", (150, 170, 190))):
        t[k] = np.array(c) * (1 + 0.012 * noise(n, n, (1, 1), (0.7, 14), (14, 0.7)))[..., None]
    a = np.array([240, 240, 236]) * (1 + 0.008 * noise(n, n, (20, 20)))[..., None]
    t["tile_wall"] = grout(a, 2, 4, 4, (205, 204, 200), 0.5)
    a = np.array([70, 108, 52]) * (1 + 0.3 * noise(n, n, (3, 3), (7, 7)))[..., None]
    t["leaf"] = a
    a = np.array([214, 206, 192]) * (1 + 0.03 * noise(n, n, (60, 1.5)))[..., None]
    for x in range(0, n, n // 8):
        a[:, x:x + 5] *= 0.55
    t["fence"] = a
    t["stone"] = np.array([170, 166, 158]) * (1 + 0.05 * noise(n, n, (1, 1), (8, 8)))[..., None]
    yy, xx = np.mgrid[0:n, 0:n] / n
    edge = np.minimum(np.minimum(xx, 1 - xx), np.minimum(yy, 1 - yy))
    weave = 1 + 0.05 * noise(n, n, (0.8, 0.8)) + 0.03 * np.sin(yy * n * 1.5)
    for k, c, c2 in (("rug", (222, 212, 196), (150, 132, 112)), ("rug_blue", (206, 212, 220), (92, 112, 142))):
        dia = np.abs(((xx * 5) % 1) - 0.5) + np.abs(((yy * 5) % 1) - 0.5)
        line = (np.abs(dia - 0.5) < 0.035) & (edge > 0.09) | (np.abs(edge - 0.05) < 0.012)
        t[k] = np.where(line[..., None], c2, c) * weave[..., None]
    t["mat"] = np.where((np.abs(edge - 0.07) < 0.015)[..., None], (200, 180, 140), (92, 84, 76)) * weave[..., None]
    t["glass"] = np.stack([176 + 50 * (1 - yy), 204 + 32 * (1 - yy), 226 + 20 * (1 - yy)], -1) * (1 + 0.10 * (np.abs(xx - yy * 0.4 - 0.35) < 0.07))[..., None]
    t["door"] = planks(1, 512, (150, 100, 62), 0, 0, n, n)
    for x0, y0, x1, y1 in ((0.14, 0.07, 0.86, 0.45), (0.14, 0.53, 0.86, 0.93)):
        d = np.maximum(np.abs(xx - (x0 + x1) / 2) - (x1 - x0) / 2, np.abs(yy - (y0 + y1) / 2) - (y1 - y0) / 2)
        t["door"] *= np.where(np.abs(d) < 0.012, 0.62, np.where(d < 0, 1.08, 1.0))[..., None]
    for i, (bg, cs) in enumerate([((236, 228, 212), [(206, 122, 84), (90, 118, 128), (226, 182, 110)]),
                                  ((232, 234, 228), [(92, 124, 98), (160, 180, 140), (214, 196, 150)]),
                                  ((240, 232, 226), [(200, 140, 140), (120, 110, 140), (232, 196, 160)]),
                                  ((222, 230, 236), [(70, 100, 140), (140, 172, 196), (236, 212, 160)])], 1):    # 직접 그린 추상화
        im = Image.new("RGB", (n, n), bg)
        d = ImageDraw.Draw(im)
        for k, c in enumerate(cs):
            y = n * (0.45 + 0.17 * k)
            pts = [(x, y + 34 * math.sin(x / 70 + i + 2 * k) + 16 * math.sin(x / 31 + k)) for x in range(0, n + 8, 8)]
            d.polygon([(0, n), *pts, (n, n)], fill=c)
        d.ellipse([n * (0.2 + 0.1 * i), n * 0.12, n * (0.2 + 0.1 * i) + 95, n * 0.12 + 95], fill=cs[-1])
        t[f"art{i}"] = np.array(im, float)
    a = np.array([128, 158, 166]) * (1 + 0.03 * noise(512, 512, (30, 30), (4, 4)))[..., None]
    a *= np.kron(1 + 0.05 * np.random.default_rng(5).normal(size=(4, 4)), np.ones((128, 128)))[..., None]
    t["bath"] = grout(a, 4, 4, 5, (206, 212, 212))
    return t


# ---------------------------------------------------------------- 월드 조각
used = {}


def mat(tex, w=None, h=None, shine=0.05):
    """무늬를 실제 크기에 맞게 반복하는 Gazebo 재질 이름"""
    sx, sy = SIZE.get(tex, (None, None))
    rx, ry = (max(1e-3, w / sx), max(1e-3, h / sy)) if sx and w else (1, 1)
    name = f"Home/{tex}_{rx:.2f}_{ry:.2f}"
    used[name] = (tex, rx, ry, shine)
    return (f"<material><script><uri>model://capstone_home/materials/scripts</uri><uri>model://capstone_home/materials/textures</uri>"
            f"<name>{name}</name></script></material>")


def color(r, g, b, shine=0.1, a=1.0):
    c = f"{r / 255:.3f} {g / 255:.3f} {b / 255:.3f}"
    return (f"<material><ambient>{c} {a}</ambient><diffuse>{c} {a}</diffuse><specular>{shine} {shine} {shine} 1</specular></material>"
            + (f"<transparency>{1 - a:.2f}</transparency>" if a < 1 else ""))


WHITE, WOOD, DARK, POT = color(244, 243, 239), color(150, 104, 66), color(58, 54, 52), color(196, 120, 88)
vis, col, solid, shade = [], [], [], []      # 보이는 모양, 부딪히는 모양, 지도에 칠할 다각형, 바닥에 그림자를 그릴 다각형


def box(x, y, z, sx, sy, sz, m, yaw=0.0, shadow=True):
    vis.append(f"<visual name='v{len(vis)}'><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}"
               f"</size></box></geometry>{m}{'' if shadow else '<cast_shadows>0</cast_shadows>'}</visual>")


def shape(kind, x, y, z, r, h, m):
    g = f"<sphere><radius>{r}</radius></sphere>" if kind == "s" else f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>"
    vis.append(f"<visual name='v{len(vis)}'><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose><geometry>{g}</geometry>{m}</visual>")


def corners(x, y, sx, sy, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a * sx / 2 - s * b * sy / 2, y + s * a * sx / 2 + c * b * sy / 2) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def block(x, y, z0, z1, sx, sy, yaw=0.0, on_map=True):
    col.append(f"<collision name='c{len(col)}'><pose>{x:.4f} {y:.4f} {(z0 + z1) / 2:.4f} 0 0 {yaw:.4f}</pose>"
               f"<geometry><box><size>{sx:.4f} {sy:.4f} {z1 - z0:.4f}</size></box></geometry></collision>")
    shade.append(corners(x, y, sx, sy, yaw))
    if on_map:
        solid.append(corners(x, y, sx, sy, yaw))


def wall(x0, y0, x1, y1, left, right):
    ln, yaw = math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
    cx, cy, nx, ny = (x0 + x1) / 2, (y0 + y1) / 2, -math.sin(yaw), math.cos(yaw)
    full = ln + T
    block(cx, cy, 0, H, full if (x0, y0, x1, y1) not in free_ends else ln, T, yaw)
    full = ln + T if (x0, y0, x1, y1) not in free_ends else ln
    for side, tex in ((1, left), (-1, right)):
        # 모서리에서 옆 벽의 면을 덮지 않게 방 안쪽 면은 벽 길이보다 짧다. 바깥 면(벽돌)은 모서리까지 덮는다
        k = full if tex == "brick" else full - 0.004
        box(cx + side * nx * T / 4, cy + side * ny * T / 4, H / 2, k, T / 2, H, mat(tex, k, H), yaw)
        if tex != "brick":                                # 걸레받이
            box(cx + side * nx * (T / 2 + 0.006), cy + side * ny * (T / 2 + 0.006), 0.045, k, 0.012, 0.09, WHITE, yaw)
    box(cx, cy, H + 0.012, full, T + 0.004, 0.024, color(92, 88, 84), yaw)        # 위에서 내려다볼 때 보이는 벽의 윗면


def doorway(x0, y0, x1, y1):
    ln, yaw = math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
    c, s = math.cos(yaw), math.sin(yaw)
    for d in (0.02, ln - 0.02):                           # 문틀 (벽보다 조금 두껍게). 폭을 줄이지 않게 얇게 한다
        box(x0 + c * d, y0 + s * d, 1.05, 0.04, T + 0.05, 2.1, WOOD, yaw)
    box((x0 + x1) / 2, (y0 + y1) / 2, 2.13, ln + 0.08, T + 0.05, 0.06, WOOD, yaw)
    box((x0 + x1) / 2, (y0 + y1) / 2, (2.16 + H) / 2, ln, T, H - 2.16, mat("paper", ln, H - 2.16), yaw)


def window(x, y, deg, w=1.7):
    yaw, h, z = math.radians(deg), 1.15, 1.4
    c, s = math.cos(yaw), math.sin(yaw)
    box(x, y, z, w, T + 0.015, h, mat("glass", shine=0.6), yaw, False)
    for u, v, a, b in ((0, h / 2, w + 0.12, 0.07), (0, -h / 2, w + 0.12, 0.07), (-w / 2, 0, 0.07, h), (w / 2, 0, 0.07, h), (0, 0, 0.05, h)):
        box(x + c * u, y + s * u, z + v, a, T + 0.05, b, WHITE, yaw)
    box(x, y, z - h / 2 - 0.045, w + 0.2, T + 0.12, 0.03, WHITE, yaw)


def dae_triangles(path):
    """COLLADA 메시의 삼각형들 (n, 3, 3) [m]"""
    root = ET.parse(path).getroot()
    q = "{" + root.tag.split("}")[0].strip("{") + "}"
    unit = float(getattr(root.find(f"{q}asset/{q}unit"), "attrib", {}).get("meter", 1))
    geoms = {}
    for g in root.iter(q + "geometry"):
        arr = {s.get("id"): np.array(s.find(q + "float_array").text.split(), float) for s in g.iter(q + "source") if s.find(q + "float_array") is not None}
        vert = {v.get("id"): next(i.get("source")[1:] for i in v.iter(q + "input") if i.get("semantic") == "POSITION") for v in g.iter(q + "vertices")}
        tris = []
        for kind in ("triangles", "polylist", "polygons"):
            for t in g.iter(q + kind):
                ins = t.findall(q + "input")
                step = max(int(i.get("offset")) for i in ins) + 1
                vi = next(i for i in ins if i.get("semantic") == "VERTEX")
                P = arr[vert[vi.get("source")[1:]]].reshape(-1, 3)
                for p in t.findall(q + "p"):
                    idx = np.array(p.text.split(), int).reshape(-1, step)[:, int(vi.get("offset"))]
                    n = [3] * (len(idx) // 3) if kind == "triangles" else [len(idx)] if kind == "polygons" else map(int, t.findtext(q + "vcount").split())
                    i = 0
                    for m in n:
                        tris += [(idx[i], idx[i + j], idx[i + j + 1]) for j in range(1, m - 1)]
                        i += m
                    tris = [P[list(a)] if not isinstance(a, np.ndarray) else a for a in tris]
        geoms[g.get("id")] = np.array(tris)
    out = []

    def walk(node, M):
        for t in node:
            tag, v = t.tag.replace(q, ""), t.text
            A = np.eye(4)
            if tag == "matrix":
                A = np.array(v.split(), float).reshape(4, 4)
            elif tag == "translate":
                A[:3, 3] = np.array(v.split(), float)
            elif tag == "scale":
                A[:3, :3] = np.diag(np.array(v.split(), float))
            elif tag == "rotate":
                x, y, z, a = np.array(v.split(), float)
                k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                a = math.radians(a)
                A[:3, :3] = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
            else:
                continue
            M = M @ A
        for ig in node.findall(q + "instance_geometry"):
            g = geoms[ig.get("url")[1:]]
            if len(g):
                out.append(g @ M[:3, :3].T + M[:3, 3])
        for ch in node.findall(q + "node"):
            walk(ch, M)

    for sc in root.iter(q + "visual_scene"):
        for n in sc.findall(q + "node"):
            walk(n, np.eye(4))
    a = np.concatenate(out) * unit
    return np.stack([a[..., 0], -a[..., 2], a[..., 1]], -1) if root.findtext(f"{q}asset/{q}up_axis") == "Y_UP" else a


def slab(tris, z0, z1, cell=0.05):
    """z0~z1 사이에 있는 부분을 위에서 본 모양 -> 직사각형 [(x0, y0, x1, y1)]"""
    pts = []
    for t in tris[(tris[..., 2].max(1) >= z0) & (tris[..., 2].min(1) <= z1)]:
        n = max(1, int(np.ceil(max(np.linalg.norm(t[1] - t[0]), np.linalg.norm(t[2] - t[0]), np.linalg.norm(t[2] - t[1])) / (cell * 0.45))))
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        k = i + j <= n
        a, b = i[k] / n, j[k] / n
        p = t[0] + a[:, None] * (t[1] - t[0]) + b[:, None] * (t[2] - t[0])
        pts.append(p[(p[:, 2] >= z0) & (p[:, 2] <= z1)])
    pts = np.concatenate(pts) if pts else np.zeros((0, 3))
    if not len(pts):
        return []
    lo, hi = pts[:, :2].min(0), pts[:, :2].max(0)
    nxy = np.maximum(1, np.round((hi - lo) / cell).astype(int))
    c = (hi - lo) / nxy                                   # 칸을 물체 끝에 맞춘다
    g = np.zeros(nxy, bool)
    ij = np.clip(((pts[:, :2] - lo) / np.maximum(c, 1e-9)).astype(int), 0, nxy - 1)
    g[ij[:, 0], ij[:, 1]] = True
    g, out = ndimage.binary_fill_holes(g), []
    while g.any():                                        # 가장 큰 직사각형부터 떼어 낸다
        best, h = (0, None), np.zeros(g.shape[1], int)
        for i in range(g.shape[0]):
            h = np.where(g[i], h + 1, 0)
            for a in range(len(h)):
                m = h[a]
                for b in range(a, len(h)):
                    m = min(m, h[b])
                    if not m:
                        break
                    if m * (b - a + 1) > best[0]:
                        best = (m * (b - a + 1), (i - m + 1, a, i + 1, b + 1))
        i0, j0, i1, j1 = best[1]
        g[i0:i1, j0:j1] = False
        out.append((lo[0] + i0 * c[0], lo[1] + j0 * c[1], lo[0] + i1 * c[0], lo[1] + j1 * c[1]))
    return out


_slabs = {}


def prop(name, x, y, deg, z, hit, scale):
    root = ET.parse(AWS / (PRE + name) / "model.sdf").getroot()
    sc = np.array(scale if isinstance(scale, tuple) else (scale,) * 3, float)
    yaw = math.radians(deg)
    c, s = math.cos(yaw), math.sin(yaw)
    for v in root.iter("visual"):
        g, inner = v.find("geometry"), pose_matrix(v.findtext("pose"))
        px, py, pz = inner[:3, 3] * sc
        X, Y = x + c * px - s * py, y + s * px + c * py
        m = v.find("material")
        if g.find("mesh") is not None:
            geo = f"<mesh><uri>{g.find('mesh').findtext('uri')}</uri><scale>{sc[0]} {sc[1]} {sc[2]}</scale></mesh>"
        else:
            r = float(g.find("sphere").findtext("radius")) * sc[0]
            geo, pz = f"<sphere><radius>{r}</radius></sphere>", r
        vis.append(f"<visual name='v{len(vis)}'><pose>{X:.4f} {Y:.4f} {z + pz + 0.004:.4f} 0 0 {yaw:.4f}</pose><geometry>{geo}</geometry>"
                   + (ET.tostring(m, encoding="unicode") if m is not None else "") + "</visual>")
    if not hit:
        return
    if (name, tuple(sc)) not in _slabs:
        uri = next(root.iter("collision")).find("geometry/mesh/uri").text.replace("model://", "")
        t = dae_triangles(AWS / uri) * sc
        _slabs[name, tuple(sc)] = slab(t, LOW, MID), slab(t, MID, TOP), slab(t, 0, TOP + 0.3)
    low, mid, _ = _slabs[name, tuple(sc)]
    for boxes, z0, z1 in ((low, 0, MID), (mid, MID, TOP)):
        for x0, y0, x1, y1 in boxes:
            u, v = (x0 + x1) / 2, (y0 + y1) / 2
            block(x + c * u - s * v, y + s * u + c * v, z0, z1, x1 - x0, y1 - y0, yaw, z0 == 0)
    if hit >= 2:                                          # 탁자 밑, 의자 다리 사이로는 길을 내지 않는다
        a = np.array(low + mid)
        x0, y0, x1, y1 = a[:, 0].min(), a[:, 1].min(), a[:, 2].max(), a[:, 3].max()
        u, v = (x0 + x1) / 2, (y0 + y1) / 2
        solid.append(corners(x + c * u - s * v, y + s * u + c * v, x1 - x0, y1 - y0, yaw))
        if hit == 3:
            block(x + c * u - s * v, y + s * u + c * v, 0, MID, x1 - x0, y1 - y0, yaw)


def plant(x, y, k):
    if not k:
        return
    shape("c", x, y, 0.16 * k + 0.02, 0.17 * k, 0.32 * k, POT)
    shape("c", x, y, 0.55 * k, 0.02, 0.6 * k, WOOD)
    r = np.random.default_rng(int(abs(x * 100)))
    for i in range(11):
        a, h = i * 2.4, 0.62 + 0.075 * i
        d = 0.2 * k * (1 - i / 14)
        g = int(r.integers(-14, 14))
        shape("s", x + d * math.cos(a), y + d * math.sin(a), h * k, 0.135 * k * (1 - i / 26), 0, color(62 + g, 112 + g, 58 + g))
    block(x, y, 0, 0.6, 0.3 * k, 0.3 * k)


def tree(x, y, k):
    shape("c", x, y, 0.8 * k, 0.1 * k, 1.6 * k, color(112, 84, 62))
    r = np.random.default_rng(int(abs(x * 10)))
    for i in range(34):                                   # 공 모양 수관 위에 작은 잎 뭉치를 고르게 놓는다
        u, a = 1 - 2 * (i + 0.5) / 34, i * 2.4
        q, g = math.sqrt(1 - u * u) * 0.72, int(r.integers(-18, 18))
        shape("s", x + q * k * math.cos(a), y + q * k * math.sin(a), (2.25 + 0.75 * u) * k, r.uniform(0.3, 0.42) * k, 0, color(88 + g, 136 + g, 66 + g // 2))


def floor(tex, ppm=142):
    """바닥 전체 그림: 바닥재, 러그, 충전 표시 위에 벽·가구의 그림자를 미리 그려 넣는다. Gazebo의 그림자는 전등과 함께 쓰면
    햇빛까지 모두 가려져 쓰지 않는다(2026-12-31 확인). 화면 계산도 가벼워진다."""
    x0, y0, x1, y1 = YARD[0] - 0.12, YARD[1] - 0.12, YARD[2] + 0.12, BN + 0.12
    w, h = int((x1 - x0) * ppm), int((y1 - y0) * ppm)
    img = np.zeros((h, w, 3))
    X, Y = x0 + (np.arange(w) + 0.5) / ppm, y1 - (np.arange(h) + 0.5) / ppm

    def lay(name, a, b, c, d, stretch=False):
        i, j = np.where((X >= a) & (X < c))[0], np.where((Y >= b) & (Y < d))[0]
        t = tex[name]
        if not stretch:                                   # 실제 크기로 줄여서 이어 붙인다
            sx, sy = SIZE[name]
            t = np.array(Image.fromarray(np.clip(t, 0, 255).astype(np.uint8)).resize((int(sx * ppm), int(sy * ppm)), Image.LANCZOS), float)
        u = ((X[i] - a) / (c - a) * t.shape[1]).astype(int) if stretch else i % t.shape[1]
        v = ((d - Y[j]) / (d - b) * t.shape[0]).astype(int) if stretch else j % t.shape[0]
        img[np.ix_(j, i)] = t[np.ix_(v, u)]

    lay("grass", x0, y0, x1, y1)
    for f in FLOORS:
        lay(*f)
    for name, x, y, sx, sy in RUGS:
        lay(name, x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, True)
    j, i = np.where((Y > N) & (Y < BN))[0], np.where((X > BW) & (X < BE))[0]                     # 물기: 젖은 곳은 어둡고 가장자리가 반짝인다
    g = ndimage.gaussian_filter(np.random.default_rng(11).normal(size=(len(j), len(i))), 0.17 * ppm)
    g /= g.std()
    wet = np.clip((g - 0.1) * 6, 0, 1)
    shine = np.exp(-((g - 0.13) / 0.07) ** 2)
    a = img[np.ix_(j, i)] * (1 - 0.30 * wet)[..., None]
    img[np.ix_(j, i)] = a + (np.array((236, 246, 250)) - a) * (0.55 * np.clip(shine, 0, 1))[..., None]
    for k, c in ((0.25, (62, 68, 76)), (0.19, (104, 214, 160)), (0.165, (62, 68, 76)), (0.05, (104, 214, 160))):      # 충전소 표시
        img[np.ix_(np.abs(Y + 1.5) < k, np.abs(X + 2.0) < k)] = c
    im = Image.new("L", (w, h))
    d = ImageDraw.Draw(im)
    for q in shade:
        d.polygon([((x - x0) * ppm, (y1 - y) * ppm) for x, y in q], fill=255)
    occ = np.array(im, float) / 255
    near = ndimage.gaussian_filter(occ, 0.05 * ppm)       # 물체 바로 밑의 어두운 그림자
    wide = ndimage.gaussian_filter(occ, 0.22 * ppm)       # 벽과 큰 가구 둘레의 옅은 그늘
    cast = ndimage.gaussian_filter(np.roll(occ, (int(-0.13 * ppm), int(0.12 * ppm)), (0, 1)), 0.05 * ppm)      # 햇빛 반대쪽
    return img * (1 - 0.40 * np.clip(near * 1.5, 0, 1) - 0.22 * np.clip(wide * 1.6, 0, 1) - 0.16 * cast)[..., None]


def bathroom():
    """욕조, 변기, 세면대, 샤워기, 미끄럼 주의 표지판. 내려받은 모델에 없어 직접 만든다"""
    steel, water, yellow = color(196, 200, 204, 0.9), color(150, 200, 220, 0.9, 0.75), color(246, 200, 40, 0.3)
    x, y, lx, ly = BW + T / 2 + 0.38, 7.24, 0.76, 1.64                                            # 욕조
    box(x, y, 0.13, lx, ly, 0.26, WHITE)
    for dx, dy, a, b in ((lx / 2 - 0.04, 0, 0.08, ly), (0.04 - lx / 2, 0, 0.08, ly), (0, ly / 2 - 0.05, lx, 0.10), (0, 0.05 - ly / 2, lx, 0.10)):
        box(x + dx, y + dy, 0.28, a, b, 0.56, WHITE)
    box(x, y, 0.43, lx - 0.12, ly - 0.16, 0.01, water, shadow=False)
    block(x, y, 0, 0.56, lx, ly)
    shape("c", BW + T / 2 + 0.05, y + 0.45, 1.3, 0.014, 1.3, steel)                               # 샤워기
    box(BW + T / 2 + 0.16, y + 0.45, 1.95, 0.24, 0.025, 0.025, steel)
    shape("c", BW + T / 2 + 0.28, y + 0.45, 1.93, 0.09, 0.02, steel)
    x, y = -1.25, BN - T / 2                                                                      # 변기
    box(x, y - 0.10, 0.60, 0.40, 0.19, 0.40, WHITE)
    box(x, y - 0.10, 0.81, 0.43, 0.21, 0.03, WHITE)
    box(x, y - 0.24, 0.19, 0.24, 0.40, 0.38, WHITE)
    for k, h, c in ((0.20, 0.04, WHITE), (0.13, 0.05, color(186, 212, 222, 0.8))):
        shape("c", x, y - 0.44, 0.39, k, h, c)
    shape("c", x, y - 0.44, 0.20, 0.15, 0.36, WHITE)
    block(x, y - 0.33, 0, 0.80, 0.42, 0.66)
    x, y = BE - T / 2 - 0.23, 6.62                                                                # 세면대와 거울
    box(x + 0.01, y, 0.40, 0.42, 0.80, 0.76, WOOD)
    for dy in (-0.2, 0.2):
        box(x - 0.205, y + dy, 0.42, 0.012, 0.37, 0.62, color(170, 122, 80))
        box(x - 0.215, y + dy * 0.3, 0.55, 0.014, 0.02, 0.14, steel)
    box(x, y, 0.80, 0.46, 0.84, 0.05, WHITE)
    shape("c", x - 0.02, y, 0.828, 0.17, 0.012, color(206, 218, 222, 0.7))
    shape("c", x + 0.17, y, 0.90, 0.014, 0.16, steel)
    box(x + 0.11, y, 0.975, 0.13, 0.022, 0.02, steel)
    box(BE - T / 2 - 0.012, y, 1.50, 0.024, 0.72, 0.86, WOOD)
    box(BE - T / 2 - 0.022, y, 1.50, 0.024, 0.66, 0.80, mat("glass", shine=0.8))
    block(x, y, 0, 0.82, 0.46, 0.84)
    for dz, c in ((0.0, (222, 232, 236)), (0.34, (120, 160, 176))):                               # 수건
        box(BW + T / 2 + 1.6, BN - T / 2 - 0.03, 1.15 + dz, 0.5, 0.03, 0.28, color(*c))
    x, y = -2.72, 6.10                                                                            # 미끄럼 주의 표지판
    for s in (1, -1):
        vis.append(f"<visual name='v{len(vis)}'><pose>{x} {y + 0.065 * s} 0.25 {0.26 * s} 0 0</pose><geometry><box><size>0.24 0.012 0.50</size></box></geometry>{yellow}</visual>")
        vis.append(f"<visual name='v{len(vis)}'><pose>{x} {y + 0.075 * s} 0.27 {0.26 * s} 0 0</pose><geometry><box><size>0.035 0.012 0.17</size></box></geometry>{DARK}</visual>")
        vis.append(f"<visual name='v{len(vis)}'><pose>{x} {y + 0.108 * s} 0.14 {0.26 * s} 0 0</pose><geometry><box><size>0.035 0.012 0.035</size></box></geometry>{DARK}</visual>")
    block(x, y, 0, 0.5, 0.24, 0.24)


def build():
    x0, y0, x1, y1 = YARD[0] - 0.12, YARD[1] - 0.12, YARD[2] + 0.12, BN + 0.12
    vis.append(f"<visual name='floor'><pose>{(x0 + x1) / 2} {(y0 + y1) / 2} 0.001 0 0 0</pose><cast_shadows>0</cast_shadows><geometry><plane>"
               f"<normal>0 0 1</normal><size>{x1 - x0} {y1 - y0}</size></plane></geometry>{mat('floor', shine=0.08)}</visual>")
    for w in WALLS:
        wall(*w)
    for d in DOORS:
        doorway(*d)
    for w in WINDOWS:
        window(*w)
    for p in PROPS:
        prop(*p)
    for tex, x, y, deg, w, h in ARTS:                     # deg: 그림이 바라보는 방향
        a = math.radians(deg)
        for d, k, m in ((T / 2 + 0.012, 0.05, WOOD), (T / 2 + 0.018, 0.0, mat(tex))):
            box(x + d * math.cos(a), y + d * math.sin(a), 1.5, w + k, 0.024, h + k, m, a + math.pi / 2)
    for p in PLANTS:
        plant(*p)
    bathroom()
    # 앞문은 바깥으로 활짝 열어 벽에 붙여 둔다
    box(2.02, S - T / 2 - 0.04, 1.03, 0.84, 0.045, 2.04, mat("door"))
    shape("s", 2.36, S - T / 2 - 0.085, 1.0, 0.03, 0, color(206, 178, 96, 0.8))
    block(2.02, S - T / 2 - 0.04, 0, TOP, 0.84, 0.045)
    # 마당
    xw, ys, xe = YARD
    for x0, y0, x1, y1 in ((xw, S, xw, ys), (xe, S, xe, ys), (xw, ys, 1.1, ys), (2.3, ys, xe, ys)):
        ln, yaw = math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
        box((x0 + x1) / 2, (y0 + y1) / 2, 0.55, ln, 0.05, 1.0, mat("fence", ln, 1.0), yaw)
        block((x0 + x1) / 2, (y0 + y1) / 2, 0, 1.05, ln, 0.06, yaw)
        box((x0 + x1) / 2, (y0 + y1) / 2, 1.07, ln, 0.09, 0.04, WHITE, yaw)
        for i in range(int(ln // 1.6) + 2):
            d = min(i * 1.6, ln)
            box(x0 + math.cos(yaw) * d, y0 + math.sin(yaw) * d, 0.58, 0.1, 0.1, 1.16, WHITE)
    box(1.7, ys, 0.5, 1.2, 0.05, 0.9, mat("door"))                                                  # 대문
    block(1.7, ys, 0, 1.0, 1.2, 0.06)
    for x0, y0, x1, y1 in HEDGES:
        box((x0 + x1) / 2, y0, 0.36, x1 - x0, 0.42, 0.72, mat("leaf", x1 - x0, 0.7))
        block((x0 + x1) / 2, y0, 0, 0.72, x1 - x0, 0.42)
        r = np.random.default_rng(3)
        for i in range(int((x1 - x0) / 0.42)):
            g = int(r.integers(-14, 14))
            shape("s", x0 + 0.22 + i * 0.42, y0 + r.uniform(-0.05, 0.05), 0.66 + r.uniform(-0.03, 0.05), 0.25, 0, color(70 + g, 112 + g, 54 + g))
    for i in range(5):
        shape("c", 1.4 + 0.12 * (-1) ** i, -2.78 - 0.43 * i, 0.0, 0.2, 0.012, mat("stone", 0.4, 0.4))          # 디딤돌
    for t in TREES:
        tree(*t)


def light(name, kind, pose, c, extra):
    return (f"<light name='{name}' type='{kind}'><pose>{pose}</pose><diffuse>{c} {c} {c * 0.94:.3f} 1</diffuse><specular>0.1 0.1 0.1 1</specular>{extra}</light>")


def floors():
    """바퀴가 닿는 바닥. 평면 하나로는 방마다 마찰을 다르게 할 수 없고, 얇은 판을 얹으면 턱이 생긴다. 그래서 윗면 높이가 같은 상자를 이어 놓는다"""
    def slab(name, x0, y0, x1, y1, mu, mu2):
        return (f"<collision name='{name}'><pose>{(x0 + x1) / 2} {(y0 + y1) / 2} -0.5 0 0 0</pose><geometry><box><size>{x1 - x0} {y1 - y0} 1</size></box></geometry>"
                f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu2}</mu2></ode></friction></surface></collision>")
    return slab("dry", -30, -30, 30, N + T / 2, 100, 50) + "\n" + slab("wet", BW, N + T / 2, BE, BN, WET, WET)


def world():
    ground = mat("grass", 60, 60, 0.0)
    lamps = [(-2.9, 2.8), (1.2, 3.0), (5.2, 2.6)]
    return f"""<?xml version="1.0"?>
<!-- tools/make_home.py 가 만든 파일. 직접 고치지 않는다. -->
<sdf version="1.6"><world name="default">
<scene><ambient>0.52 0.52 0.54 1</ambient><background>0.66 0.80 0.93 1</background><shadows>0</shadows><grid>0</grid><origin_visual>0</origin_visual></scene>
<gui fullscreen='0'><camera name='user_camera'><pose>-0.6 -9.2 8.6 0 0.76 1.5</pose><view_controller>orbit</view_controller></camera></gui>
<physics type="ode"><real_time_update_rate>1000.0</real_time_update_rate><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor>
<ode><solver><type>quick</type><iters>150</iters><precon_iters>0</precon_iters><sor>1.4</sor><use_dynamic_moi_rescaling>1</use_dynamic_moi_rescaling></solver>
<constraints><cfm>0.00001</cfm><erp>0.2</erp><contact_max_correcting_vel>2000</contact_max_correcting_vel><contact_surface_layer>0.01</contact_surface_layer></constraints></ode></physics>
{light("sun", "directional", "0 0 10 0 0 0", 0.62, "<cast_shadows>0</cast_shadows><direction>0.38 0.42 -0.82</direction>")}
{"".join(light(f"lamp{i}", "point", f"{x} {y} 2.1 0 0 0", 0.22, "<cast_shadows>0</cast_shadows><attenuation><range>25</range><constant>0.5</constant><linear>0.12</linear><quadratic>0.08</quadratic></attenuation>") for i, (x, y) in enumerate(lamps))}
<model name="ground_plane"><static>1</static><link name="link">{floors()}
<visual name="visual"><pose>0 0 -0.06 0 0 0</pose><cast_shadows>0</cast_shadows><geometry><box><size>60 60 0.1</size></box></geometry>{ground}</visual></link></model>
<model name="home"><static>1</static><link name="link">
{chr(10).join(col)}
{chr(10).join(vis)}
</link></model>
</world></sdf>
"""


def save_map(path):
    x0, y0, x1, y1 = YARD[0] - 0.6, YARD[1] - 0.6, YARD[2] + 0.6, BN + 0.6
    w, h = round((x1 - x0) / RES), round((y1 - y0) / RES)
    k = 4                                                 # 촘촘하게 그린 뒤, 조금이라도 걸린 칸을 막힘으로
    im = Image.new("L", (w * k, h * k))
    d = ImageDraw.Draw(im)
    for p in solid:
        q = [((x - x0) / RES * k, (y1 - y) / RES * k) for x, y in p]
        d.polygon(q, fill=255, outline=255)
    occ = np.array(im).reshape(h, k, w, k).mean((1, 3)) > 255 * 0.3
    inside = np.zeros((h, w), bool)
    i, j = int((-2.0 - x0) / RES), int((y1 + 0.5) / RES)
    lab, _ = ndimage.label(~occ)
    inside = lab == lab[j, i]                             # 시작점과 이어진 곳만 빈 곳, 나머지는 모름
    pgm = np.where(occ, 0, np.where(inside, 254, 205)).astype(np.uint8)
    Image.fromarray(pgm).save(path.with_suffix(".pgm"))
    path.with_suffix(".yaml").write_text(f"image: {path.name}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{x0:.3f}, {y0:.3f}, 0]\n"
                                         "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n", encoding="utf-8")
    return occ.shape


def person_mesh(path):
    """사람 모형의 겉모습(OBJ). 부딪히는 모양은 sim_models.person_sdf의 다리 원기둥이다. 원점은 두 발 사이, +x를 본다."""
    k = Sculpt()
    tube, ball = k.tube, k.ball
    for s in (1, -1):
        y = 0.11 * s
        tube("shoe", [(0.04, y, 0.0, 0.10, 0.045), (0.04, y, 0.03, 0.115, 0.05), (0.02, y, 0.07, 0.085, 0.046), (0.0, y, 0.10, 0.05, 0.045)])
        tube("pants", [(0, y, 0.07, 0.056, 0.054), (0, y, 0.40, 0.058, 0.055), (0, y * 0.95, 0.62, 0.075, 0.075), (0, y * 0.8, 0.80, 0.095, 0.088), (0, y * 0.7, 0.86, 0.09, 0.08)])
        tube("top", [(0, 0.150 * s, 1.24, 0.045, 0.045), (0, 0.188 * s, 1.20, 0.052, 0.05), (-0.01, 0.215 * s, 1.0, 0.044, 0.042), (0.01, 0.225 * s, 0.86, 0.037, 0.035)])
        tube("skin", [(0.01, 0.225 * s, 0.87, 0.028, 0.026), (0.025, 0.225 * s, 0.80, 0.036, 0.022), (0.035, 0.222 * s, 0.73, 0.012, 0.01)])
    tube("top", [(0, 0, 0.78, 0.085, 0.14), (0, 0, 0.82, 0.112, 0.168), (0, 0, 0.95, 0.106, 0.155), (0, 0, 1.10, 0.112, 0.168), (0, 0, 1.21, 0.095, 0.165), (0, 0, 1.265, 0.055, 0.075)])
    tube("skin", [(0, 0, 1.24, 0.045, 0.045), (0.005, 0, 1.32, 0.044, 0.044)])
    ball("skin", 0.012, 0, 1.40, 0.092, 0.078, 0.112)
    ball("skin", 0.105, 0, 1.392, 0.014, 0.012, 0.018)
    ball("hair", -0.012, 0, 1.418, 0.099, 0.088, 0.108, 0.12)
    tube("hair", [(-0.035, 0, 1.33, 0.05, 0.062), (-0.03, 0, 1.38, 0.072, 0.082), (-0.022, 0, 1.44, 0.088, 0.087)])
    for s in (1, -1):
        ball("eye", 0.098, 0.03 * s, 1.408, 0.006, 0.009, 0.009)
    colors = {"shoe": (0.92, 0.92, 0.90), "pants": (0.20, 0.27, 0.40), "top": (0.88, 0.62, 0.36), "skin": (0.95, 0.77, 0.65), "hair": (0.16, 0.12, 0.10), "eye": (0.1, 0.08, 0.08)}
    k.save(path, colors)


# 문에 닿는 벽은 길이를 늘이지 않는다(문이 좁아진다). 나머지는 모서리가 비지 않게 두께만큼 늘인다
free_ends = {w[:4] for w in WALLS for d in DOORS if w[2:4] == d[:2] or w[:2] == d[2:]}


def main():
    if not AWS.is_dir():
        sys.exit("가구 모델이 없다. 먼저 bash tools/setup_home.sh 를 실행한다.")
    build()
    text = world()
    (MODEL / "materials/scripts").mkdir(parents=True, exist_ok=True)
    (MODEL / "materials/textures").mkdir(parents=True, exist_ok=True)
    names = {v[0] for v in used.values()}
    tex = textures()
    tex["floor"] = floor(tex)
    for k, a in tex.items():
        if k in names:
            Image.fromarray(np.clip(a, 0, 255).astype(np.uint8)).save(MODEL / f"materials/textures/home_{k}.jpg", quality=88)
    (MODEL / "materials/scripts/home.material").write_text("".join(
        f"material {n}\n{{\n technique\n {{\n  pass\n  {{\n   ambient 1 1 1 1\n   diffuse 1 1 1 1\n   specular {s} {s} {s} 1 20\n"
        f"   texture_unit\n   {{\n    texture home_{t}.jpg\n    filtering anisotropic\n    max_anisotropy 8\n    scale {1 / rx:.5f} {1 / ry:.5f}\n   }}\n  }}\n }}\n}}\n"
        for n, (t, rx, ry, s) in sorted(used.items())), encoding="utf-8")
    (MODEL / "model.config").write_text('<?xml version="1.0"?>\n<model><name>capstone_home</name><version>1.0</version>'
                                        '<sdf version="1.6">model.sdf</sdf><description>home 월드의 무늬</description></model>\n', encoding="utf-8")
    (MODEL / "model.sdf").write_text('<?xml version="1.0"?>\n<sdf version="1.6"><model name="capstone_home"><static>1</static>'
                                     '<link name="link"/></model></sdf>\n', encoding="utf-8")
    person_mesh(MODEL / "meshes/person.obj")
    (ROOT / "worlds/home.world").write_text(text, encoding="utf-8")
    print("보이는 모양", len(vis), "부딪히는 상자", len(col), "지도", save_map(ROOT / "maps/home"))


if __name__ == "__main__":
    main()
