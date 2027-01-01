"""기록한 스캔으로 위치 추정(AMCL)을 다시 계산해 설정을 비교한다. ROS 없이 돌아간다 (약 30초).

  python tools/amcl_replay.py      # 입력 logs/experiments/loc_before/*.npz, 출력 logs/experiments/amcl_replay.json
시뮬레이션을 다시 돌리지 않고 같은 주행을 설정만 바꿔 계산한다. AMCL의 동작 모델(alpha)과 likelihood_field 관측 모델을
같은 식으로 옮겼고, 입자 수는 1000개로 고정했다. 바퀴 거리는 정답 이동량에 오차 배율(거리, 회전)을 곱해 만든다.
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot.map_check import MapCheck             # noqa: E402
from home_robot.paths import map_yaml                  # noqa: E402

EXP = ROOT / "logs/experiments"
RES, SIGMA, Z_HIT, Z_RAND, MAX_DIST, N = 0.05, 0.2, 0.5, 0.5, 2.0, 1000
BEAMS = np.deg2rad(np.arange(0, 360, 6))
M = MapCheck(map_yaml("house"))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def wall_distance():
    """칸마다 가장 가까운 벽까지의 거리 (MAX_DIST까지만)"""
    out = np.where(M.occ, 0.0, MAX_DIST)
    k = int(MAX_DIST / RES)
    ys, xs = np.nonzero(M.occ)
    dy, dx = np.mgrid[-k:k + 1, -k:k + 1]
    d = np.hypot(dx, dy) * RES
    for y, x in zip(ys, xs):
        y0, y1, x0, x1 = max(y - k, 0), min(y + k + 1, out.shape[0]), max(x - k, 0), min(x + k + 1, out.shape[1])
        np.minimum(out[y0:y1, x0:x1], d[y0 - y + k:y1 - y + k, x0 - x + k:x1 - x + k], out=out[y0:y1, x0:x1])
    return out


def load():
    for f in sorted((EXP / "loc_before").glob("*.npz")):
        z = np.load(f)["rows"]
        for run in sorted(set(z[:, 0])):
            yield f"{f.stem}_{int(run)}", z[z[:, 0] == run][5:]


def replay(job):
    z, alpha, kt, kr, field, seed = job
    rng = np.random.default_rng(seed)
    last = est = ref = z[0, 5:8]
    p = last + rng.normal(0, [.1, .1, .05], (N, 3))
    worst = 0.0
    for q in z[1:]:
        t = q[5:8]
        d, turn = np.hypot(*(t - last)[:2]), wrap(t[2] - last[2])
        if d < .1 and abs(turn) < .1:                  # update_min_d, update_min_a
            continue
        r1 = 0.0 if d < .01 else wrap(np.arctan2(t[1] - last[1], t[0] - last[0]) - last[2])
        r2 = wrap(turn - r1)
        d, r1, r2 = d * kt, r1 * (kr if abs(r1) < 1.6 else 1), r2 * (kr if abs(r2) < 1.6 else 1)
        a1, a2 = (min(abs(wrap(r)), abs(wrap(r - np.pi))) for r in (r1, r2))
        n1 = r1 - rng.normal(0, np.sqrt(alpha * (a1 ** 2 + d ** 2)) + 1e-9, N)
        nt = d - rng.normal(0, np.sqrt(alpha * (d ** 2 + a1 ** 2 + a2 ** 2)) + 1e-9, N)
        n2 = r2 - rng.normal(0, np.sqrt(alpha * (a2 ** 2 + d ** 2)) + 1e-9, N)
        p = p + np.stack([nt * np.cos(p[:, 2] + n1), nt * np.sin(p[:, 2] + n1), n1 + n2], 1)
        last = t
        r = q[11:][::6]
        ok = np.isfinite(r) & (r > .12) & (r < 3.5)
        if not ok.any():
            continue
        g = p[:, 2][:, None] + BEAMS[ok]
        x = p[:, 0][:, None] - .032 * np.cos(p[:, 2])[:, None] + r[ok] * np.cos(g)
        y = p[:, 1][:, None] - .032 * np.sin(p[:, 2])[:, None] + r[ok] * np.sin(g)
        i = np.floor((x - M.ox) / RES).astype(int)
        j = field.shape[0] - 1 - np.floor((y - M.oy) / RES).astype(int)
        inside = (i >= 0) & (i < field.shape[1]) & (j >= 0) & (j < field.shape[0])
        near = np.full(x.shape, MAX_DIST)
        near[inside] = field[j[inside], i[inside]]
        pz = Z_HIT * np.exp(-near ** 2 / (2 * SIGMA ** 2)) + Z_RAND / 3.5
        w = 1 + (pz ** 3).sum(1)
        w /= w.sum()
        est, ref = np.array([w @ p[:, 0], w @ p[:, 1]]), t
        worst = max(worst, float(np.hypot(est[0] - ref[0], est[1] - ref[1])))
        p = p[np.searchsorted(np.cumsum(w), (rng.random() + np.arange(N)) / N).clip(0, N - 1)]
    return worst


def main():
    field, runs, out = wall_distance(), dict(load()), []
    with ProcessPoolExecutor(6) as ex:
        for kt, kr in ((1, 1), (1.05, 1.1), (1.1, 1.2)):
            for alpha in (.2, .05, .02, .01, .005):
                w = list(ex.map(replay, [(z, alpha, kt, kr, field, 0) for z in runs.values()]))
                out.append({"거리 배율": kt, "회전 배율": kr, "alpha": alpha, "최대 오차": dict(zip(runs, np.round(w, 3)))})
                print(f"바퀴 거리 x{kt} 회전 x{kr} alpha {alpha:<5}  주행별 최대 오차: 중앙값 {np.median(w):.2f}, 가장 큰 값 {max(w):.2f} m")
    json.dump(out, open(EXP / "amcl_replay.json", "w", encoding="utf-8"), ensure_ascii=False, default=float)


if __name__ == "__main__":
    main()
