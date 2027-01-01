"""팔이 집는 물건. MuJoCo가 없는 PC에서도 에이전트가 읽을 수 있게 따로 둔다.
SHAPES: 모양(절반 크기 [m]), 손가락으로 쥐는 곳의 절반 폭, 질량, 색, 집는 높이(물건 가운데에서). 소화기의 가운데는 손잡이다."""
KO = {"cup": "컵", "medicine": "약통", "remote": "리모컨"}
NAMES = {**KO, "extinguisher": "소화기"}
SHAPES = {
    "cup": dict(type="cylinder", size=(0.032, 0.045), wide=0.032, mass=0.12, rgb="0.95 0.95 0.98", grasp=0.01),
    "medicine": dict(type="cylinder", size=(0.022, 0.035), wide=0.022, mass=0.05, rgb="0.95 0.55 0.1", grasp=0.0),
    "remote": dict(type="box", size=(0.075, 0.022, 0.014), wide=0.022, mass=0.1, rgb="0.12 0.12 0.15", grasp=0.004),
    "extinguisher": dict(type="extinguisher", size=(0.055, 0.335), wide=0.012, mass=1.9, rgb="0.82 0.07 0.07", grasp=0.0),
}
