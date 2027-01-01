"""places.yaml의 모든 점(장소, 경유점, 순찰·청소 경로)이 지도에서 쓸 수 있는지 확인한다.

  python tools/check_places.py [home]     (home: 마당이 있는 집의 지도로. Windows, WSL 어디서나. numpy, scipy, PyYAML 필요)

확인하는 것
  1) 여유 거리: 가장 가까운 벽·가구(지도의 검은 칸)까지 거리 >= CLEAR (기본 0.45 m)
  2) 갈 수 있음: 시작점에서 로봇 반지름 + 여유(0.1 m)만큼 벽을 부풀린 지도로 이어져 있는지
결과가 하나라도 XX이면 종료 코드 1.
"""
import sys
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1] / "home_robot"
sys.path.insert(0, str(ROOT))
from home_robot.paths import load_places        # noqa: E402

CLEAR = 0.45
INFLATE = 0.1               # 앞문 옆 우체통 때문에 문 근처 여유가 0.27 m뿐이다
START = (-2.0, -0.5)


def load_map(name=sys.argv[1] if len(sys.argv) > 1 else "house"):
    meta = yaml.safe_load(open(ROOT / f"maps/{name}.yaml", encoding="utf-8"))
    raw = (ROOT / "maps" / meta["image"]).read_bytes()
    # P5 PGM: 헤더 3줄(형식, 크기, 최댓값) 뒤에 픽셀
    parts, i = [], 0
    while len(parts) < 4:
        j = raw.index(b"\n", i)
        line = raw[i:j].split(b"#")[0].split()
        parts += line
        i = j + 1
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(raw[i:i + w * h], np.uint8).reshape(h, w)
    occ = img < 50                                   # 검은 칸 = 막힘
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    return occ, res, ox, oy, h


def main():
    occ, res, ox, oy, h = load_map()
    dist = ndimage.distance_transform_edt(~occ) * res           # 칸마다 가장 가까운 벽까지 [m]
    free = dist > (0.105 + INFLATE)

    def cell(x, y):
        return h - 1 - int((y - oy) / res), int((x - ox) / res)

    # 시작점에서 갈 수 있는 칸 (4방향 BFS)
    reach = np.zeros_like(free)
    q = deque([cell(*START)])
    reach[q[0]] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (r + dr, c + dc)
            if 0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1] and free[n] and not reach[n]:
                reach[n] = True
                q.append(n)

    d = load_places(ROOT / "config/places.yaml", sys.argv[1] if len(sys.argv) > 1 else "house")
    points = [(f"place {k}", v["x"], v["y"]) for k, v in d["places"].items()]
    points += [(f"via {k}", v["x"], v["y"]) for k, v in (d.get("via") or {}).items()]
    for name, pts in (d.get("routes") or {}).items():
        if pts and isinstance(pts[0], list):
            points += [(f"route {name}[{i}]", x, y) for i, (x, y) in enumerate(pts)]
        else:
            bad = [p for p in pts if p not in d["places"]]
            print(f"{'OK ' if not bad else 'XX '} route {name}: {pts}" + (f"  없는 장소 {bad}" if bad else ""))
    bad = 0
    for name, x, y in points:
        rc = cell(x, y)
        cl, ok_reach = dist[rc], bool(reach[rc])
        ok = cl >= CLEAR and ok_reach
        bad += not ok
        print(f"{'OK ' if ok else 'XX '} {name:24s} ({x:5.2f}, {y:5.2f})  여유 {cl:.2f} m  "
              f"{'갈 수 있음' if ok_reach else '갈 수 없음'}")
    print(f"\n문제 {bad}개 (여유 기준 {CLEAR} m, 시작점 {START})")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
