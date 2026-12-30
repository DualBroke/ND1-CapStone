"""Gazebo house 모델(SDF)의 충돌 도형을 2D 지도(pgm + yaml)로 바꾼다. SLAM 없이 정답 지도를 만든다.

LiDAR 높이(burger base_scan 약 0.17 m) 근처에 걸리는 도형만 벽으로 칠한다.
  상자(box): 회전까지 반영한 바닥 모양, 원기둥: 원, 메시: DAE 꼭짓점 범위를 상자로 근사
집 바깥(지도 가장자리에서 이어지는 빈 곳)은 '모름'으로 칠해 Nav2가 바깥으로 경로를 내지 않게 한다.

  python3 tools/sdf_to_map.py <model.sdf> <메시 폴더(~/.gazebo/models)> <출력 경로(확장자 없이)>
예(WSL):
  python3 tools/sdf_to_map.py ~/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/models/turtlebot3_house/model.sdf \
      ~/.gazebo/models home_robot/maps/house
"""
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

RES = 0.05                 # m/칸
Z_LO, Z_HI = 0.08, 0.30    # 이 높이 구간에 걸리는 도형만 벽으로 (LiDAR 0.17 m 포함)
MARGIN = 0.5               # 지도 가장자리 여유 [m]


def pose_matrix(text):
    v = [float(t) for t in (text or "0 0 0 0 0 0").split()] + [0] * 6
    x, y, z, r, p, w = v[:6]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    R = np.array([[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                  [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, [x, y, z]
    return T


def dae_bounds(path, scale):
    """DAE(COLLADA) 메시의 꼭짓점 범위 [m]. 장면의 노드 변환(matrix/translate/rotate/scale),
    단위(unit), 위쪽 축(up_axis)을 반영한다. 처음에 노드 변환을 무시했더니 쓰레기통이 25 m가 되었다."""
    root = ET.parse(path).getroot()
    ns = {"c": root.tag.split("}")[0].strip("{")}
    unit_el = root.find("c:asset/c:unit", ns)
    unit = float(unit_el.get("meter")) if unit_el is not None else 1.0
    up = root.findtext("c:asset/c:up_axis", "Z_UP", ns)
    geoms = {}
    for g in root.iterfind(".//c:library_geometries/c:geometry", ns):
        src = g.find(".//c:vertices/c:input[@semantic='POSITION']", ns)
        arr = g.find(f".//c:source[@id='{src.get('source').lstrip('#')}']/c:float_array", ns)
        a = np.array(arr.text.split(), float)
        geoms[g.get("id")] = a[: len(a) // 3 * 3].reshape(-1, 3)

    def local(node):
        T = np.eye(4)
        for t in node:
            tag, v = t.tag.split("}")[1], np.array((t.text or "").split(), float)
            M = np.eye(4)
            if tag == "matrix":
                M = v.reshape(4, 4)
            elif tag == "translate":
                M[:3, 3] = v
            elif tag == "scale":
                M[:3, :3] = np.diag(v)
            elif tag == "rotate":
                x, y, z, ang = v[0], v[1], v[2], math.radians(v[3])
                k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                M[:3, :3] = np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * k @ k
            else:
                continue
            T = T @ M
        return T

    pts = []

    def walk(node, T):
        T = T @ local(node)
        for ig in node.findall("c:instance_geometry", ns):
            p = geoms.get(ig.get("url").lstrip("#"))
            if p is not None:
                pts.append((T @ np.c_[p, np.ones(len(p))].T).T[:, :3])
        for ch in node.findall("c:node", ns):
            walk(ch, T)

    for scene in root.iterfind(".//c:library_visual_scenes/c:visual_scene", ns):
        for n in scene.findall("c:node", ns):
            walk(n, np.eye(4))
    p = np.concatenate(pts) * unit
    if up == "Y_UP":                       # (x, y, z) -> (x, -z, y)
        p = np.stack([p[:, 0], -p[:, 2], p[:, 1]], 1)
    p = p * np.array(scale)
    return p.min(0), p.max(0)


def shapes(sdf_path, mesh_root):
    """(이름, 'poly'|'circle', 데이터, zmin, zmax) 목록. 데이터는 월드 좌표."""
    out = []

    def walk(elem, T):
        for ch in elem:
            if ch.tag == "model":
                walk(ch, T @ pose_matrix(ch.findtext("pose")))
            elif ch.tag == "link":
                TL = T @ pose_matrix(ch.findtext("pose"))
                for c in ch.findall("collision"):
                    TC = TL @ pose_matrix(c.findtext("pose"))
                    g = c.find("geometry")[0]
                    name = f"{elem.get('name')}/{ch.get('name')}/{c.get('name')}"
                    if g.tag == "box":
                        sx, sy, sz = (float(t) for t in g.findtext("size").split())
                        lo, hi = np.array([-sx, -sy, -sz]) / 2, np.array([sx, sy, sz]) / 2
                    elif g.tag == "mesh":
                        uri = g.findtext("uri").replace("model://", "")
                        scale = [float(t) for t in (g.findtext("scale") or "1 1 1").split()]
                        lo, hi = dae_bounds(Path(mesh_root) / uri, scale)
                    elif g.tag == "cylinder":
                        r, ln = float(g.findtext("radius")), float(g.findtext("length"))
                        c3 = (TC @ [0, 0, 0, 1])[:3]
                        out.append((name, "circle", (c3[0], c3[1], r), c3[2] - ln / 2, c3[2] + ln / 2))
                        continue
                    else:
                        print("  건너뜀:", name, g.tag)
                        continue
                    corners = np.array([[x, y, z, 1] for x in (lo[0], hi[0])
                                        for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
                    w = (TC @ corners.T).T[:, :3]
                    out.append((name, "poly", w[:, :2], w[:, 2].min(), w[:, 2].max()))

    walk(ET.parse(sdf_path).getroot(), np.eye(4))
    return out


def hull(points):
    pts = sorted(map(tuple, points))
    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h
    lo, up = half(pts), half(reversed(pts))
    return lo[:-1] + up[:-1]


def main(sdf_path, mesh_root, out):
    items = shapes(sdf_path, mesh_root)
    xy = np.concatenate([s[2] if s[1] == "poly" else np.array([[s[2][0], s[2][1]]]) for s in items])
    x0, y0 = xy.min(0) - MARGIN
    x1, y1 = xy.max(0) + MARGIN
    W, H = int(math.ceil((x1 - x0) / RES)), int(math.ceil((y1 - y0) / RES))
    img = Image.new("L", (W, H), 0)
    d = ImageDraw.Draw(img)

    def px(x, y):
        return ((x - x0) / RES, H - (y - y0) / RES)

    used = 0
    for name, kind, data, zmin, zmax in items:
        if zmax < Z_LO or zmin > Z_HI:
            continue                       # LiDAR 높이에 걸리지 않음 (탁자 윗판 등)
        used += 1
        if kind == "poly":
            d.polygon([px(*p) for p in hull(data)], fill=255, outline=255)
        else:
            cx, cy = px(data[0], data[1])
            r = max(data[2] / RES, 1.0)
            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=255, outline=255)
    occ = np.array(img) > 0
    # house는 두 건물 사이 마당(로봇 시작 위치)이 남쪽으로 열려 있다. 그래서 바깥을 따로 칠할 수 없고,
    # 대신 도형 범위 바로 바깥 둘레(여백)를 가상 울타리로 막아 Nav2가 건물 밖을 돌아가지 않게 한다.
    m = int(MARGIN / RES)
    fence = np.zeros_like(occ)
    fence[: m - 1, :] = fence[-(m - 1):, :] = fence[:, : m - 1] = fence[:, -(m - 1):] = True
    pgm = np.full(occ.shape, 254, np.uint8)      # 빈 곳
    pgm[fence] = 205                              # 모름 (지도 바깥 여백)
    pgm[occ] = 0                                  # 벽
    edge = ndimage.binary_dilation(fence, np.ones((3, 3))) & ~fence
    pgm[edge] = 0                                 # 가상 울타리
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(pgm).save(f"{out}.pgm")
    Path(f"{out}.yaml").write_text(
        f"image: {Path(out).name}.pgm\nmode: trinary\nresolution: {RES}\n"
        f"origin: [{x0:.3f}, {y0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
        encoding="utf-8")
    print(f"도형 {len(items)}개 중 {used}개 사용, 지도 {W}x{H}칸 ({W * RES:.1f} x {H * RES:.1f} m), "
          f"원점 ({x0:.2f}, {y0:.2f}) -> {out}.pgm/.yaml")


if __name__ == "__main__":
    main(*sys.argv[1:4])
