"""위치 확인(map_check.py)이 맞는 위치와 틀린 위치를 얼마나 가르는지 센다. ROS 없이 돌아간다 (약 10초).

  python tools/check_fit.py       # 입력 logs/experiments/loc_*/*.npz (tools/record_localization.py 기록)
장소별 줄은 tools/scan_places.py 기록에서 추정 위치를 10 cm, 0.1 rad까지 일부러 어긋나게 해 의심한 비율이다.
로봇이 멈춰 있는 자리만 쓰고, 같은 자리는 한 번만 센다. loc_lowmu는 미끄러운 바닥(μ 0.5~1.0) 기록이다.
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot.map_check import THROUGH_MAX, MapCheck             # noqa: E402
from home_robot.paths import map_yaml                  # noqa: E402

EXP = ROOT / "logs/experiments"


def main():
    check, got = MapCheck(map_yaml("house")), {"보통": [], "미끄러움": [], "틀린 위치": []}
    for f in sorted(EXP.glob("loc_*/*.npz")):
        if f.parent.name == "loc_places":
            continue
        last = None
        z = np.load(f)["rows"]
        for a, b, c in zip(z, z[1:], z[2:]):
            still = (a[0] == c[0] and np.hypot(a[5] - c[5], a[6] - c[6]) < .005 and abs(a[7] - c[7]) < .01
                     and np.hypot(a[2] - c[2], a[3] - c[3]) < .02)
            same = last is not None and np.hypot(*(b[5:7] - last[5:7])) < .02 and np.hypot(*(b[2:4] - last[2:4])) < .03
            if not still or same:
                continue
            last, err = b, np.hypot(b[2] - b[5], b[3] - b[6])
            group = "틀린 위치" if err > .5 else ("미끄러움" if "lowmu" in str(f) else "보통") if err < .25 else None
            if group:
                got[group].append(check.through(b[2:5], b[11:371], 0.0, np.deg2rad(1)) > THROUGH_MAX)
    out = {k: [int(sum(v)), len(v)] for k, v in got.items()}
    for k, (n, m) in out.items():
        print(f"{k}: {m}곳 중 {n}곳을 의심 ({n / m * 100:.1f}%)")
    f, rng = EXP / "loc_places/places.npz", np.random.default_rng(1)
    if f.exists():
        z = np.load(f)["rows"][::3]
        for k in range(5):
            v = [check.through(b[2:5] + rng.uniform(-.1, .1, 3), b[11:371], 0.0, np.deg2rad(1)) > THROUGH_MAX
                 for b in z[z[:, 0] == k] for _ in range(6)]
            name = ("거실", "주방", "침실", "현관", "충전소")[k]
            out[f"어긋난 {name}"] = [int(sum(v)), len(v)]
            print(f"10 cm 어긋난 {name}: {len(v)}번 중 {sum(v)}번 의심")
    json.dump(out, open(EXP / "check_fit.json", "w", encoding="utf-8"), ensure_ascii=False)


if __name__ == "__main__":
    main()
