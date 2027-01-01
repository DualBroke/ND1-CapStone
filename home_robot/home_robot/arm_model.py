"""주방 작업대의 로봇 팔(Franka Panda, MuJoCo 물리 계산). ROS 없이 돌아간다. (로보틱스 실습 2의 arm.py, skills.py 기반)

좌표: 팔 받침이 원점, +x가 로봇이 서는 쪽, z = 0이 작업대 윗면. 집 지도에서의 자리는 STATION이다.
로봇의 쟁반(tray)은 그때그때 로봇이 선 자리로 옮긴다(place_tray). 물건을 집고 놓는 것은 손가락 마찰로 계산한다:
집은 뒤 들려 올라왔는지, 놓은 뒤 쟁반 위에 가만히 있는지를 물건의 실제 위치로 확인한다.

준비: bash tools/setup_arm.sh  (MuJoCo는 ~/.local/home_robot_arm, 모델은 ~/.cache/panda_model, git에는 없음)
"""
import math
import os
import re
import sys
import time
from pathlib import Path

import numpy as np

from .arm_items import KO, SHAPES

LIB = Path(os.environ.get("CAPSTONE_ARM_LIB", Path.home() / ".local/home_robot_arm"))
MODEL = Path(os.environ.get("CAPSTONE_ARM_MODEL", Path.home() / ".cache/panda_model"))

STATION = (4.2, 0.3, 0.3, math.pi / 2)     # 팔 받침의 지도 좌표 x, y, 작업대 높이 z, 방향
COUNTER = (0.2, 0.6)                       # 작업대 크기의 절반 (팔 좌표 x, y)
TRAY_Z, TRAY_R = 0.24, 0.10                # 로봇 위 쟁반의 높이(바닥에서)와 반지름 [m]
# 물건마다 팔 좌표에서 놓인 자리와 모양(arm_items.py)
ITEMS = {k: dict(at=at, **SHAPES[k]) for k, at in (("cup", (0.08, 0.46)), ("medicine", (0.08, -0.36)), ("remote", (0.08, -0.50)))}
assert ITEMS.keys() == KO.keys()
HOME = np.array([0, 0, 0, -1.57, 0, 1.57, -0.785])
DOWN = np.diag([1.0, -1.0, -1.0])          # 손끝이 아래를 보는 자세
TIP = np.array([0, 0, 0.103])              # 손목에서 손끝까지 [m]
REACH = (0.30, 0.78)                       # 쟁반을 채울 수 있는 거리(받침에서) [m]
UP = 0.13                                  # 집기 전후에 드는 높이 [m]


class ArmError(Exception):
    """code: GRASP_FAILED, PLACE_FAILED, OUT_OF_REACH, COLLISION, TIMEOUT, TRAY_MOVED, E_STOP, NO_ITEM"""

    def __init__(self, code, detail=""):
        super().__init__(f"{code}: {detail}")
        self.code, self.detail = code, detail


def ready():
    return (MODEL / "panda.xml").exists() and ((LIB / "mujoco").is_dir() or "CAPSTONE_ARM_LIB" in os.environ)


def shape(v):
    """물건 하나의 geom. 둥근 물건은 부딪히는 모양만 팔각기둥(돌려 겹친 상자 4개)으로 한다: 완전한 원기둥은 평평한 손가락과
    선으로만 닿아, 들고 옮기는 동안 옆으로 굴러 빠졌다(2026-12-31 시험)."""
    look = f'rgba="{v["rgb"]} 1"'
    touch = 'friction="1.2 .01 .001" condim="4"'
    if v["type"] == "box":
        return f'<geom type="box" size="{" ".join(map(str, v["size"]))}" mass="{v["mass"]}" {touch} {look}/>'
    r, h = v["size"]
    return f'<geom type="cylinder" size="{r} {h}" mass="0" contype="0" conaffinity="0" {look}/>' + "".join(
        f'<geom type="box" size="{r} {r * 0.4142:.4f} {h}" euler="0 0 {k * math.pi / 4:.4f}" mass="{v["mass"] / 4}" '
        f'{touch} rgba="0 0 0 0"/>' for k in range(4))


def robot_xml(grip=1.0):
    """grip: 손가락을 조이는 세기 배율. 저장된 자세(keyframe)는 팔만 있을 때의 것이라 물건을 더하면 MuJoCo 3.2가 읽지 못한다. 그래서 뺀다."""
    text = re.sub(r"<keyframe>.*?</keyframe>", "", (MODEL / "panda.xml").read_text(encoding="utf-8"), flags=re.S)
    a = re.search(r'gainprm="([\d.]+) 0 0" biasprm="0 -100 -10"', text)
    if grip != 1.0 and a:
        text = text.replace(a[0], f'gainprm="{float(a[1]) * grip:.6f} 0 0" biasprm="0 {-100 * grip:.0f} {-10 * math.sqrt(grip):.1f}"')
    return text


def scene_xml():
    rim = "".join(f'<geom type="box" size=".004 .028 .006" pos="{TRAY_R * math.cos(a):.4f} {TRAY_R * math.sin(a):.4f} .006" '
                  f'euler="0 0 {a:.4f}" rgba=".3 .5 .7 1"/>' for a in (k * math.pi / 6 for k in range(12)))
    plate = "".join(f'<geom type="box" size="{TRAY_R} {TRAY_R * 0.4142:.4f} .02" pos="0 0 -.02" euler="0 0 {k * math.pi / 4:.4f}" '
                    f'rgba="0 0 0 0"/>' for k in range(4))
    items = "".join(f'<body name="{k}" pos="{v["at"][0]} {v["at"][1]} {v["size"][-1] + 0.001}"><freejoint/>{shape(v)}</body>'
                    for k, v in ITEMS.items())
    # 쟁반은 계산할 때만 두께 4 cm의 팔각판으로 한다: 얇은 원판이면 놓은 물건이 뚫고 떨어졌다(특히 MuJoCo 3.3~3.5). cone, impratio는 집은 물건이 덜 밀리게 한다.
    return f"""<mujoco><include file="home_panda.xml"/><option cone="elliptic" impratio="10"/>
<visual><headlight diffuse=".6 .6 .6" ambient=".4 .4 .4"/></visual>
<worldbody><light pos="0 0 3" dir="0 0 -1" directional="true"/>
<geom name="floor" type="plane" size="3 3 .1" pos="0 0 {-STATION[2]}" rgba=".8 .78 .72 1"/>
<geom name="counter" type="box" size="{COUNTER[0]} {COUNTER[1]} {STATION[2] / 2}" pos="0 0 {-STATION[2] / 2}" rgba=".55 .42 .3 1"/>
<body name="tray" mocap="true" pos="3 0 0"><geom type="cylinder" size="{TRAY_R} .003" pos="0 0 -.003" contype="0" conaffinity="0" rgba=".35 .55 .75 1"/>{plate}{rim}</body>
{items}</worldbody></mujoco>"""


class Arm:
    """load(item)은 한 번에 끝까지 하고, 도중에 tick(self)을 0.02초(시뮬레이션 시간)마다 부른다(멈춤 확인, 화면 갱신)."""

    FILE, SCENE, ROBOT = "home_station.xml", staticmethod(scene_xml), ("home_panda.xml", robot_xml)

    def __init__(self, tick=None, seed=None):
        if LIB.is_dir() and str(LIB) not in sys.path:
            sys.path.append(str(LIB))
        import mujoco
        self.mj, self.tick = mujoco, tick or (lambda arm: None)
        path = MODEL / self.FILE
        for f, text in ((MODEL / self.ROBOT[0], self.ROBOT[1]()), (path, self.SCENE())):
            if not f.exists() or f.read_text(encoding="utf-8") != text:
                tmp = f.with_suffix(f".{os.getpid()}")           # 여러 벌이 동시에 켜져도 반쯤 쓴 파일을 읽지 않게
                tmp.write_text(text, encoding="utf-8")
                os.replace(tmp, f)
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        self.rng = np.random.default_rng(seed)
        self.hand = self.model.body("hand").id
        fingers = {self.model.body("left_finger").id, self.model.body("right_finger").id}
        self.robot = set(range(self.model.body("link0").id, self.model.body("right_finger").id + 1))
        self.fingers = fingers
        self.on_tray = None                # 쟁반에 있는 물건
        self.target, self.slip, self.end = None, 0, 0.0
        self.reset()

    def reset(self):
        self.mj.mj_resetData(self.model, self.data)
        self.data.qpos[:9] = [*HOME, 0.04, 0.04]
        self.data.ctrl[:] = [*HOME, 255]
        self.on_tray = self.target = None
        self.park_tray()
        self.mj.mj_forward(self.model, self.data)

    # ---------- 물건과 쟁반 ----------
    def where(self, name):
        return self.data.body(name).xpos.copy()

    def seen(self, name):
        """카메라로 본 위치: 실제 위치에 표준편차 3 mm 오차를 더한다(그림 인식은 하지 않는다)."""
        p = self.where(name)
        p[:2] += self.rng.normal(0, 0.003, 2)
        return p

    def put(self, name, pos, quat=(1, 0, 0, 0)):
        j = self.model.body(name).jntadr[0]
        q, v = self.model.jnt_qposadr[j], self.model.jnt_dofadr[j]
        self.data.qpos[q:q + 7] = [*pos, *quat]
        self.data.qvel[v:v + 6] = 0

    def restock(self, name):
        """물건을 작업대의 제자리로 되돌린다."""
        self.put(name, (*ITEMS[name]["at"], ITEMS[name]["size"][-1] + 0.001))
        if self.on_tray == name:
            self.on_tray = None
        self.mj.mj_forward(self.model, self.data)

    def place_tray(self, x, y, yaw=0.0):
        k = self.model.body("tray").mocapid[0]
        self.data.mocap_pos[k] = [x, y, TRAY_Z - STATION[2]]
        self.data.mocap_quat[k] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.mj.mj_forward(self.model, self.data)

    def park_tray(self):
        self.place_tray(3.0, 0.0)

    # ---------- 움직임 ----------
    def ik(self, pos, yaw=0.0, near=None):
        """손끝이 pos에서 아래를 보는 관절 각도. yaw: 손의 방향(0이면 손가락이 좌우로 벌어진다). near: 이 자세에서부터 찾는다"""
        d, c, s = self.mj.MjData(self.model), math.cos(yaw), math.sin(yaw)
        down = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ DOWN
        d.qpos[:7] = HOME
        d.qpos[0] = math.atan2(pos[1], pos[0])
        if near is not None:
            d.qpos[:7] = near
        J = np.zeros((6, self.model.nv))
        for _ in range(300):
            self.mj.mj_kinematics(self.model, d)
            self.mj.mj_comPos(self.model, d)
            R = d.xmat[self.hand].reshape(3, 3)
            tip = d.xpos[self.hand] + R @ TIP
            err = np.concatenate([pos - tip, 0.5 * np.cross(R.T, down.T).sum(0)])
            if np.linalg.norm(err) < 0.001:
                return d.qpos[:7].copy()
            self.mj.mj_jac(self.model, d, J[:3], J[3:], tip, self.hand)
            j = J[:, :7]
            d.qpos[:7] = np.clip(d.qpos[:7] + j.T @ np.linalg.solve(j @ j.T + 0.01 * np.eye(6), err),
                                 *self.model.jnt_range[:7].T)
        return None

    def check(self):
        """팔이 집으려는 물건 말고 다른 것(작업대, 쟁반, 다른 물건, 바닥)에 닿았으면 멈춘다."""
        for a, b in self.model.geom_bodyid[self.data.contact.geom].reshape(-1, 2):
            other = b if a in self.robot else a if b in self.robot else None
            if other is None or other in self.robot:
                continue
            if self.target is None or other != self.model.body(self.target).id:
                raise ArmError("COLLISION", self.model.body(other).name or "작업대")
        if self.data.time > self.end:
            raise ArmError("TIMEOUT", "40초 초과")

    def wait(self, sec, goal=None):
        n = int(sec / self.model.opt.timestep)
        start = self.data.ctrl[:7].copy()
        for i in range(n):
            if goal is not None:
                s = (i + 1) / n
                self.data.ctrl[:7] = start + (goal - start) * s * s * (3 - 2 * s)      # 부드럽게 출발하고 멈춘다
            self.mj.mj_step(self.model, self.data)
            self.check()
            if i % 10 == 0:
                self.tick(self)

    def move(self, pos, sec=1.0):
        q = self.ik(np.asarray(pos, float))
        if q is None:
            raise ArmError("OUT_OF_REACH", f"{np.hypot(*pos[:2]):.2f} m")
        self.wait(sec, q)

    def grip(self, opened):
        self.data.ctrl[7] = 255 if opened else 0
        self.wait(0.5)

    # ---------- 스킬 ----------
    def load(self, item, tray):
        """작업대의 item을 집어 쟁반(tray = 카메라로 본 쟁반 가운데 x, y)에 놓는다. 실패하면 ArmError."""
        if self.on_tray == item:
            return
        if self.on_tray:
            raise ArmError("TRAY_FULL", self.on_tray)
        r = math.hypot(*tray)
        if not REACH[0] <= r <= REACH[1] or tray[0] < COUNTER[0] + 0.12:
            raise ArmError("OUT_OF_REACH", f"쟁반까지 {r:.2f} m")
        half, up, p = ITEMS[item]["size"][-1], np.array([0, 0, UP]), self.where(item)
        if abs(p[2] - half) > 0.01 or abs(p[0]) > COUNTER[0] or abs(p[1]) > COUNTER[1]:
            raise ArmError("NO_ITEM", "작업대에 없어요")
        self.end, self.target = self.data.time + 40, item
        try:
            p = self.seen(item) + [0, 0, ITEMS[item]["grasp"]]
            for k in range(3):                              # 놓치면 다시 본다
                self.grip(True)
                self.move(p + up, 1.6)
                self.move(p, 0.9)
                self.grip(False)
                if self.slip > 0:                           # 시험용: 일부러 놓친다
                    self.slip -= 1
                    self.grip(True)
                self.move(p + up, 0.9)
                if self.where(item)[2] > half + UP * 0.6:
                    break
                if k == 2:
                    raise ArmError("GRASP_FAILED", "세 번 놓쳤어요")
                self.grip(True)
                p = self.seen(item) + [0, 0, ITEMS[item]["grasp"]]
            drop = np.array([*tray, TRAY_Z - STATION[2] + half + ITEMS[item]["grasp"] + 0.004])
            self.move(drop + up, 2.0)
            self.move(drop, 0.9)
            self.grip(True)
            self.move(drop + up, 0.9)
            self.target = None
            self.wait(1.4, HOME)
            q, t = self.where(item), self.where("tray")
            if math.hypot(*(q - t)[:2]) > TRAY_R - 0.02 or abs(q[2] - t[2] - half) > 0.01:
                raise ArmError("PLACE_FAILED", "쟁반 위에 놓이지 않았어요")
            self.on_tray = item
        except ArmError:
            self.target = None
            raise

    def retreat(self):
        """실패하고 다시 움직여도 될 때: 손을 열고 위로 빠져 처음 자세로 돌아간다. 부딪힘은 보지 않는다."""
        check, self.check = self.check, lambda: None
        try:
            self.data.ctrl[7] = 255
            self.wait(0.5)
            tip = self.data.xpos[self.hand] + self.data.xmat[self.hand].reshape(3, 3) @ TIP
            if (q := self.ik(tip + [0, 0, UP])) is not None:
                self.wait(1.0, q)
            self.wait(1.4, HOME)
        finally:
            self.check = check

    def poses(self):
        """화면에 그릴 (이름, 위치, 회전 wxyz) — 팔 마디와 물건, 팔 좌표"""
        for i in sorted(self.robot):
            yield self.model.body(i).name, self.data.xpos[i], self.data.xquat[i]
        for k in ITEMS:
            b = self.data.body(k)
            yield k, b.xpos, b.xquat


def to_world(p, q=(1, 0, 0, 0)):
    """팔 좌표 -> 지도 좌표 (위치, 회전 wxyz)"""
    x, y, z, a = STATION
    c, s = math.cos(a), math.sin(a)
    h, k = math.cos(a / 2), math.sin(a / 2)
    w, i, j, m = q
    return (x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], z + p[2]), (h * w - k * m, h * i - k * j, h * j + k * i, h * m + k * w)


def to_arm(x, y, yaw=0.0):
    c, s = math.cos(STATION[3]), math.sin(STATION[3])
    dx, dy = x - STATION[0], y - STATION[1]
    return c * dx + s * dy, -s * dx + c * dy, yaw - STATION[3]


if __name__ == "__main__":             # 시험: python3 -m home_robot.arm_model  [횟수] (로봇이 조금씩 다르게 섰을 때)
    rng, bad, t0 = np.random.default_rng(0), {}, time.time()
    arm = Arm(seed=0)
    n = int(sys.argv[1]) if sys.argv[1:] else 30
    for k in range(n):
        item = list(ITEMS)[k % 3]
        arm.reset()
        arm.slip = int(k % 10 == 9)
        x, y, a = to_arm(4.2 + rng.uniform(-0.2, 0.2), 0.9 + rng.uniform(-0.12, 0.12), rng.uniform(-0.3, 0.3))
        arm.place_tray(x, y, a)
        try:
            arm.load(item, (x + rng.normal(0, 0.003), y + rng.normal(0, 0.003)))
        except ArmError as e:
            bad[k] = (item, round(x, 2), round(y, 2), str(e))
    print(f"{n}번 중 {n - len(bad)}번 성공, {time.time() - t0:.0f}초, 한 번에 {arm.data.time:.0f}초(팔 시간)", bad)
