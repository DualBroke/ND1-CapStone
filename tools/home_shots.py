"""집의 사진을 찍는다 (WSL, 화면 있는 곳에서).  python3 tools/home_shots.py [top|living|...]
top   : 상황판에 쓰는, 위에서 본 집 그림 -> home_robot/maps/home_top.jpg 와 크기 정보 home_top.yaml (집을 바꾸면 다시 찍는다)
그 밖 : docs/그림/ 아래에 넣을 장면 사진 (사람형 로봇이 거실에 서 있다)
Gazebo의 카메라를 아주 높은 곳에 두고 좁게 찍어, 벽이 기울지 않은 위에서 본 그림을 얻는다."""
import glob
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
from home_robot import human_model, sim_models      # noqa: E402

HIGH = 60.0
BOX = (-10.0, 12.2, -9.4, 10.6)                        # top이 담는 범위 [m]: x 최소, 최대, y 최소, 최대
#         x, y, z, 아래로, 방향, 시야
CAMS = {"over": (0.9, -9.6, 9.2, 0.80, 1.571, 1.0), "living": (-0.6, 0.4, 2.0, 0.28, 2.45, 1.35), "kitchen": (2.7, 0.5, 2.0, 0.24, 0.72, 1.35),
        "robot": (-1.9, 0.9, 1.25, 0.16, 2.65, 1.35), "bed": (2.1, 5.4, 2.0, 0.42, -1.95, 1.35), "bath": (-1.72, 5.35, 2.05, 0.62, 1.72, 1.5), "yard": (-4.9, -4.6, 2.2, 0.30, 0.60, 1.35)}


def shoot(pick, robot=True):
    out = Path.home() / ".cache/home_shot"
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    world, _ = sim_models.use_world("home", "human")
    text, cams = open(world, encoding="utf-8").read(), ""
    w, h = BOX[1] - BOX[0], BOX[3] - BOX[2]
    for k in pick:
        if k == "top":
            x, y, z, p, a, fov, px, py = (BOX[0] + BOX[1]) / 2, (BOX[2] + BOX[3]) / 2, HIGH, math.pi / 2, math.pi / 2, 2 * math.atan(w / 2 / HIGH), 2220, round(2220 * h / w)
        else:
            (x, y, z, p, a, fov), px, py = CAMS[k], 1280, 800
        cams += (f"<model name='cam_{k}'><static>1</static><pose>{x} {y} {z} 0 {p} {a}</pose><link name='l'><sensor name='c' type='camera'><update_rate>1</update_rate><always_on>1</always_on>"
                 f"<camera><horizontal_fov>{fov}</horizontal_fov><image><width>{px}</width><height>{py}</height></image><clip><near>0.05</near><far>90</far></clip>"
                 f"<save enabled='1'><path>{out}/{k}</path></save></camera></sensor></link></model>")
    if robot:
        body = human_model.plain(human_model.human_sdf(Path.home() / ".cache/panda_model")).split("<model name='human'>")[1].rsplit("</model>", 1)[0]
        cams += f"<model name='human'><static>1</static><pose>-3.2 1.6 0 0 0 0.5</pose>{body}</model>"
    # 시뮬레이션이 켜질 때 따로 놓는 것: 침대, 작업대와 물건, 소화기
    def put(xml, x, y, z=0.0, a=0.0):
        return "<model " + xml.split("<model ", 1)[1].rsplit("</model>", 1)[0].replace("<static>", f"<pose>{x} {y} {z} 0 0 {a}</pose><static>", 1) + "</model>"
    cams += put(sim_models.bed_sdf("bed"), 0.55, 1.95)
    cams += put(sim_models.station_sdf("counter", "counter", 1.20, 0.40, 0.75), 4.2, 0.30) + put(sim_models.station_sdf("stand", "stand", 0.24, 0.22, 0.36), -0.95, 0.085)
    cams += put(sim_models.item_sdf("ext", {"type": "extinguisher", "size": (0.05, 0.2)}), -0.95, 0.085, 0.36)
    path = out / "w.world"
    path.write_text(text.replace("</world>", cams + "</world>"), encoding="utf-8")
    env = dict(os.environ, GAZEBO_MASTER_URI="http://127.0.0.1:11399", GAZEBO_MODEL_DATABASE_URI="", GAZEBO_RESOURCE_PATH="/usr/share/gazebo-11")
    log = open(out / "log.txt", "w")
    p, t0 = subprocess.Popen(["gzserver", str(path)], env=env, stdout=log, stderr=log), time.time()
    while time.time() - t0 < 90 and p.poll() is None and not all(len(glob.glob(f"{out}/{k}/*.jpg")) >= 3 for k in pick):
        time.sleep(0.5)
    p.send_signal(signal.SIGINT)
    try:
        p.wait(10)
    except subprocess.TimeoutExpired:
        p.kill()
    return {k: sorted(glob.glob(f"{out}/{k}/*.jpg"))[-1] for k in pick if glob.glob(f"{out}/{k}/*.jpg")}


if __name__ == "__main__":
    pick = sys.argv[1:] or ["top"]
    got = shoot(pick, robot=pick != ["top"])
    for k, f in got.items():
        if k == "top":
            shutil.copy(f, ROOT / "home_robot/maps/home_top.jpg")
            (ROOT / "home_robot/maps/home_top.yaml").write_text("# home_top.jpg가 담은 범위 [m] (tools/home_shots.py)\n" + "".join(f"{n}: {v}\n" for n, v in zip(("x0", "x1", "y0", "y1"), BOX)), encoding="utf-8", newline="\n")
        else:
            (ROOT / "docs/그림").mkdir(exist_ok=True)
            shutil.copy(f, ROOT / f"docs/그림/{k}.jpg")
    print("찍음:", ", ".join(got) or "없음", "" if len(got) == len(pick) else f"(못 찍은 것: {set(pick) - set(got)}, ~/.cache/home_shot/log.txt 확인)")
