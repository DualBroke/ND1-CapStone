"""매끈한 겉모습(OBJ 메시)을 고리(ring)로 빚는다. 사람 모형(make_home.py)과 사람형 로봇(make_robot.py)이 함께 쓴다.
원점은 두 발 사이(로봇은 바닥 가운데), +x를 보고 +z가 위. 단위 m."""
import math

import numpy as np
from scipy.interpolate import PchipInterpolator


class Sculpt:
    def __init__(self):
        self.parts, self.nv = [], 1

    def add(self, m, P, quads):
        """P: (줄, 칸, 3) 격자. 바깥쪽 법선을 스스로 맞춘다"""
        n = P.shape[1]
        du, dv = np.roll(P, -1, 1) - np.roll(P, 1, 1), np.gradient(P, axis=0)
        N = np.cross(du, dv)
        N /= np.maximum(np.linalg.norm(N, axis=-1, keepdims=True), 1e-9)
        out = np.sum(N * (P - P.mean(1, keepdims=True)), -1).mean()
        N *= 1 if out >= 0 else -1
        f = []
        for i in range(len(P) - 1):
            for j in range(n):
                q = [self.nv + i * n + j, self.nv + i * n + (j + 1) % n, self.nv + (i + 1) * n + (j + 1) % n, self.nv + (i + 1) * n + j]
                q = q if out >= 0 else q[::-1]
                f += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
        self.parts.append((m, P.reshape(-1, 3), N.reshape(-1, 3), f))
        self.nv += P.shape[0] * n

    def tube(self, m, rings, n=20, power=2.0, fine=4):
        """rings: [(x, y, z, 앞뒤 반지름, 좌우 반지름)] 을 잇는 매끈한 관. power가 크면 단면이 네모에 가까워진다"""
        R = np.array(rings, float)
        t, tt = np.linspace(0, 1, len(R)), np.linspace(0, 1, fine * (len(R) - 1) + 1)
        R = np.stack([PchipInterpolator(t, R[:, i])(tt) for i in range(5)], 1)
        a = np.linspace(0, 2 * np.pi, n, endpoint=False)
        c, s = (np.sign(v) * np.abs(v) ** (2 / power) for v in (np.cos(a), np.sin(a)))
        self.add(m, np.stack([R[:, :1] + R[:, 3:4] * c, R[:, 1:2] + R[:, 4:5] * s, np.repeat(R[:, 2:3], n, 1)], -1), n)

    def ball(self, m, x, y, z, rx, ry, rz, lo=-1.0, n=20):
        u = np.linspace(math.asin(lo), math.pi / 2, 6)
        self.tube(m, [(x, y, z + rz * math.sin(k), max(1e-3, rx * math.cos(k)), max(1e-3, ry * math.cos(k))) for k in u], n)

    def pipe(self, m, pts, r, n=12):
        """점들을 잇는 굵기 r의 관 (손잡이처럼 아무 방향으로나 휘는 것)"""
        p = np.array(pts, float)
        t, tt = np.linspace(0, 1, len(p)), np.linspace(0, 1, 6 * (len(p) - 1) + 1)
        p = np.stack([PchipInterpolator(t, p[:, i])(tt) for i in range(3)], 1)
        d = np.gradient(p, axis=0)
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        up = np.where(np.abs(d[:, 2:3]) > 0.9, [[1.0, 0, 0]], [[0, 0, 1.0]])
        u = np.cross(d, up)
        u /= np.linalg.norm(u, axis=1, keepdims=True)
        v = np.cross(d, u)
        a = np.linspace(0, 2 * np.pi, n, endpoint=False)
        self.add(m, p[:, None] + r * (u[:, None] * np.cos(a)[None, :, None] + v[:, None] * np.sin(a)[None, :, None]), n)

    def save(self, path, colors):
        """colors: {재질: (r, g, b[, 빛남])}. 빛남이 있으면 스스로 빛나는 것처럼 밝게 보인다"""
        path.parent.mkdir(parents=True, exist_ok=True)
        path.with_suffix(".mtl").write_text("".join(
            f"newmtl {k}\nKa {c[0]} {c[1]} {c[2]}\nKd {c[0]} {c[1]} {c[2]}\n" + (f"Ke {c[0]} {c[1]} {c[2]}\n" if len(c) > 3 else "")
            + "Ks 0.05 0.05 0.05\nNs 10\n" for k, c in colors.items()))
        with open(path, "w") as o:
            o.write(f"mtllib {path.stem}.mtl\n")
            for i, (m, P, N, f) in enumerate(self.parts):
                o.write(f"o p{i}\n" + "".join("v %.4f %.4f %.4f\n" % tuple(v) for v in P) + "".join("vn %.3f %.3f %.3f\n" % tuple(v) for v in N))
                o.write(f"usemtl {m}\n" + "".join("f " + " ".join(f"{v}//{v}" for v in t) + "\n" for t in f))
