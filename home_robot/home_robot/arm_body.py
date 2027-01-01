"""사람형 로봇의 몸에 달린 팔(Franka Panda). 물리는 MuJoCo가 계산하고, 관절 값을 Gazebo의 로봇에 그대로 옮겨 그린다.

arm_model.py(주방 작업대에 고정된 팔)와 다른 점
  - 팔이 로봇과 함께 다닌다. 작업대·소화기 받침은 로봇이 멈춰 선 자리에서 본 위치에 놓고 계산한다.
  - 쟁반 없이 손으로 들고 가서 사람에게 내민다. 소화기도 같은 손으로 집는다.
  - 팔이 자기 몸통이나 머리에 닿아도 멈춘다.
물건의 자리는 머리 센서로 본다고 가정하고, 정답 위치에 표준편차 3 mm 오차를 더한다(그림 인식은 하지 않는다).
로봇이 달리는 동안 손에 든 물건이 흔들리는 것은 계산하지 않는다(팔을 접은 자세 그대로 손에 붙여 그린다).

  /arm/request {"id", "cmd": load|offer|take|stow|aim|place|restock, "item"} -> /arm/result, /arm/state {"tray": 손에 든 물건, "hand": true, ...}
시험: python3 -m home_robot.arm_body [횟수] [난수 시드]
"""
import json
import math
import queue
import sys
import threading
import time

import numpy as np

from . import arm_model as am
from .arm_items import SHAPES
from .human_model import ARM, AWAY, JOINTS

ArmError = am.ArmError
# 받침: 지도 좌표 x, y, 방향, 절반 크기(가로 x 세로), 높이
STATIONS = {"counter": dict(at=(4.2, 0.30, 0.0), half=(0.60, 0.20), h=0.75),
            "stand": dict(at=(-0.95, 0.085, 0.0), half=(0.12, 0.11), h=0.36)}
# 물건: 놓인 받침, 받침 좌표에서의 자리와 방향 (소화기 손잡이는 +x가 노즐이라 앞뒤로 놓는다)
SPOTS = {"cup": ("counter", 0.22, 0.05, 0.0), "medicine": ("counter", 0.0, 0.07, 0.0), "remote": ("counter", -0.24, 0.05, math.pi / 2),
         "extinguisher": ("stand", 0.0, 0.02, math.pi / 2)}
CARRY = (0.30, 0.0, 0.58)            # 들고 다닐 때 손끝 (팔 좌표)
OFFER = (0.56, 0.0, 0.50)            # 사람에게 내밀 때 (바닥에서 0.92 m)
AIM = (0.42, 0.0, 0.40)              # 소화기를 겨눌 때
BEST = 0.45                          # 물건이 팔의 이만큼 앞에 있을 때 가장 잘 집힌다. 0.35~0.50 m에서 네 물건 모두 집혔다(2027-01-01, 880번)
UP = 0.12
STIFF = 5000.0                       # 조이는 힘 = STIFF x (물건의 절반 폭 - 목표 폭) [N]
FAR = (0.0, -20.0, 0.0)


def low(item):
    """물건의 원점에서 바닥까지"""
    s = SHAPES[item]
    return s["size"][1] if s["type"] == "extinguisher" else s["size"][-1]


def scene_xml():
    def body(k):
        s = SHAPES[k]
        if s["type"] != "extinguisher":
            return am.shape(s)
        r, h = s["size"]
        return (f'<geom type="cylinder" size="{r} {(h - 0.085) / 2}" pos="0 0 {-(h + 0.085) / 2}" mass="1.7" rgba="{s["rgb"]} 1" friction="1 .01 .001" condim="4"/>'
                f'<geom type="cylinder" size=".016 .03" pos="0 0 -.056" mass=".05" rgba=".7 .7 .7 1"/>'
                f'<geom type="box" size=".05 .012 .026" mass=".15" rgba=".15 .15 .15 1" friction="1.2 .01 .001" condim="4"/>')
    z0 = -ARM[2]
    items = "".join(f'<body name="{k}" pos="{i} -15 0"><freejoint/>{body(k)}</body>' for i, k in enumerate(SPOTS))
    st = "".join(f'<body name="{k}" mocap="true" pos="{i} -20 0"><geom name="{k}" type="box" size="{v["half"][0]} {v["half"][1]} {v["h"] / 2}" rgba=".55 .42 .3 1"/></body>'
                 for i, (k, v) in enumerate(STATIONS.items()))
    a = ARM[0]
    return f"""<mujoco><include file="home_panda_body.xml"/><option cone="elliptic" impratio="10"/>
<visual><headlight diffuse=".6 .6 .6" ambient=".4 .4 .4"/><global offwidth="960" offheight="720"/></visual>
<worldbody><light pos="0 0 3" dir="0 0 -1" directional="true"/>
<geom name="바닥" type="plane" size="30 30 .1" pos="0 0 {z0}" rgba=".8 .78 .72 1"/>
<geom name="받침대" type="cylinder" size=".20 .1" pos="{-a} 0 -.105" rgba=".93 .94 .95 1"/>
<geom name="몸통" type="box" size=".05 .17 .40" pos="{-a - .15} 0 .40" rgba=".93 .94 .95 1"/>
<geom name="머리" type="sphere" size=".115" pos="{-a - .08} 0 {1.425 + z0}" rgba=".93 .94 .95 1"/>
{st}{items}</worldbody></mujoco>"""


def turn(q, a):
    """회전 wxyz에 z축 회전 a를 앞에서 곱한다"""
    h, k = math.cos(a / 2), math.sin(a / 2)
    w, x, y, z = q
    return h * w - k * z, h * x - k * y, h * y + k * x, h * z + k * w


def to_arm(p, q, robot):
    """지도 좌표 (위치, 회전) -> 로봇이 robot = (x, y, 방향)에 섰을 때의 팔 좌표"""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    dx, dy = p[0] - robot[0], p[1] - robot[1]
    return np.array([c * dx + s * dy - ARM[0], -s * dx + c * dy - ARM[1], p[2] - ARM[2]]), turn(q, -robot[2])


def to_world(p, q, robot):
    c, s = math.cos(robot[2]), math.sin(robot[2])
    x, y = p[0] + ARM[0], p[1] + ARM[1]
    return np.array([robot[0] + c * x - s * y, robot[1] + s * x + c * y, p[2] + ARM[2]]), turn(q, robot[2])


def yaw(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


def home_pose(item):
    """물건의 제자리 (지도 좌표)"""
    st, u, v, a = SPOTS[item]
    x, y, b = STATIONS[st]["at"]
    c, s = math.cos(b), math.sin(b)
    return np.array([x + c * u - s * v, y + s * u + c * v, STATIONS[st]["h"] + low(item) + 0.001]), turn((1, 0, 0, 0), a + b)


class BodyArm(am.Arm):
    # 1.9 kg 소화기는 원래 모델의 조이는 힘(약 1 N)으로는 미끄러진다. 실제 Panda의 손은 70 N까지 조인다: 여기서는 약 30 N
    FILE, SCENE, ROBOT = "home_body.xml", staticmethod(scene_xml), ("home_panda_body.xml", lambda: am.robot_xml(STIFF / 100))

    def reset(self):
        self.mj.mj_resetData(self.model, self.data)
        self.held, self.on_tray, self.target, self.ghost = None, None, None, False
        self.items = {k: home_pose(k) for k in SPOTS}               # 손에 들지 않은 물건이 있는 곳 (지도 좌표)
        q = self.ik(CARRY)
        self.data.qpos[:9] = [*q, 0.04, 0.04]
        self.data.ctrl[:] = [*q, 255]
        self.mj.mj_forward(self.model, self.data)

    def check(self):
        geoms = self.data.contact.geom
        for (ga, gb), (a, b) in zip(geoms, self.model.geom_bodyid[geoms].reshape(-1, 2)):
            other, g = (b, gb) if a in self.robot else (a, ga) if b in self.robot else (None, None)
            if other is None or other in self.robot or self.target and other == self.model.body(self.target).id:
                continue
            raise ArmError("COLLISION", self.model.geom(g).name or self.model.body(other).name)
        if self.data.time > self.end:
            raise ArmError("TIMEOUT", "50초 초과")

    def look(self, robot, noise=True):
        """로봇이 선 자리에서 받침과 물건을 본 위치에 놓는다"""
        self.robot_at = robot
        for k, v in STATIONS.items():
            x, y, a = v["at"]
            p, q = to_arm((x, y, v["h"] / 2), turn((1, 0, 0, 0), a), robot)
            i = self.model.body(k).mocapid[0]
            self.data.mocap_pos[i], self.data.mocap_quat[i] = p, q
        for k, (p, q) in self.items.items():
            if k != self.held:
                self.put(k, *to_arm(p, q, robot))
        self.mj.mj_forward(self.model, self.data)

    def grip(self, opened):
        """물건의 무게에 맞는 힘으로 조인다. 가벼운 것을 세게 쥐면 튕겨 나간다(2026-12-31 시험: 100 N에서 40번 중 4번 놓침)"""
        force = 60.0 if self.target == "extinguisher" else 10.0
        self.data.ctrl[7] = 255 if opened else max(0.0, SHAPES[self.target]["wide"] - force / STIFF) / 0.04 * 255
        self.wait(0.5)

    def saw(self, name):
        p, q = self.where(name), self.data.body(name).xquat
        p[:2] += self.rng.normal(0, 0.003, 2)
        a = math.remainder(yaw(q) + self.rng.normal(0, 0.01), math.pi)          # 손가락은 앞뒤가 같다
        return p, a if SHAPES[name]["type"] != "cylinder" else 0.0

    def go(self, pos, a=0.0, sec=1.0):
        q = self.ik(np.asarray(pos, float), a)
        if q is None:
            raise ArmError("OUT_OF_REACH", f"{np.hypot(*pos[:2]):.2f} m")
        self.wait(sec, q)

    def tip(self):
        return self.data.xpos[self.hand] + self.data.xmat[self.hand].reshape(3, 3) @ am.TIP

    def pick(self, item, robot):
        """robot 자리에 선 채 물건을 집어 들고 다니는 자세로 돌아온다"""
        if self.held == item:
            return
        if self.held:
            raise ArmError("TRAY_FULL", self.held)
        self.look(robot)
        p, q = self.items[item]
        here, _ = to_arm(p, q, robot)
        r = math.hypot(here[0], here[1])
        if not 0.30 <= r <= 0.80 or here[0] < 0.25:
            raise ArmError("OUT_OF_REACH", f"물건까지 {r:.2f} m, shift={here[0] - BEST:+.2f}")
        if abs(self.where(item)[2] - here[2]) > 0.02 or p[2] < 0:
            raise ArmError("NO_ITEM", "제자리에 없어요")
        self.end, self.target = self.data.time + 50, item
        lift = np.array([0, 0, UP])
        try:
            for k in range(3):
                self.grip(True)
                p, a = self.saw(item)
                p = p + [0, 0, SHAPES[item]["grasp"]]
                self.go(p + lift, a, 1.6)
                self.go(p, a, 0.9)
                self.grip(False)
                if self.slip > 0:
                    self.slip -= 1
                    self.grip(True)
                self.go(p + lift, a, 0.9)
                if self.where(item)[2] > here[2] + UP * 0.6:
                    break
                if k == 2:
                    raise ArmError("GRASP_FAILED", "세 번 놓쳤어요")
            self.held = self.on_tray = item
            self.go((max(CARRY[0], p[0] - 0.12), p[1] * 0.4, CARRY[2]), 0.0, 1.4)
            self.go(CARRY, 0.0, 1.0)
            self.holding(item)
        except ArmError as e:
            if self.held:
                self.held = self.on_tray = None
            if e.code in ("COLLISION", "OUT_OF_REACH"):
                raise ArmError(e.code, f"{e.detail}, shift={here[0] - BEST:+.2f}")
            raise

    def holding(self, item):
        if np.linalg.norm(self.where(item) + [0, 0, SHAPES[item]["grasp"]] - self.tip()) > 0.04:
            raise ArmError("PLACE_FAILED", "옮기다가 떨어뜨렸어요")

    def reach(self, pos, sec=1.6):
        """들고 있는 채로 손을 옮긴다 (내밀기, 겨누기, 접기)"""
        self.end, self.target = self.data.time + 50, self.held
        self.go(pos, 0.0, sec)
        if self.held:
            self.holding(self.held)

    def let_go(self):
        """사람이 가져갔다"""
        self.end, self.target = self.data.time + 50, self.held
        self.data.ctrl[7] = 255
        self.put(self.held, (0.0, -15.0, 1.0))
        self.items[self.held] = (np.array([0.0, 0.0, -5.0]), (1, 0, 0, 0))
        self.held = self.on_tray = None
        self.mj.mj_forward(self.model, self.data)
        self.wait(0.6)
        self.go(CARRY, 0.0, 1.4)

    def place(self, item, robot):
        """들고 있는 물건을 제자리에 내려놓는다"""
        if self.held != item:
            raise ArmError("NO_ITEM", "손에 없어요")
        self.look(robot)
        p, q = to_arm(*home_pose(item), robot)
        a = math.remainder(yaw(q), math.pi) if SHAPES[item]["type"] != "cylinder" else 0.0
        p = p + [0, 0, SHAPES[item]["grasp"]]
        r = math.hypot(p[0], p[1])
        if not 0.30 <= r <= 0.80:
            raise ArmError("OUT_OF_REACH", f"{r:.2f} m")
        self.end, self.target = self.data.time + 50, item
        lift = np.array([0, 0, UP])
        self.go(p + lift, a, 2.0)
        self.go(p + [0, 0, 0.004], a, 1.0)
        self.held = self.on_tray = None
        self.grip(True)
        self.wait(0.4)
        self.items[item] = tuple(np.array(v) for v in to_world(self.where(item), self.data.body(item).xquat, robot))
        self.go(p + lift, a, 0.9)
        self.go(CARRY, 0.0, 1.6)

    def restock(self, name=None):
        for k in [name] if name else SPOTS:
            if self.held == k:
                self.held = self.on_tray = None
                self.data.ctrl[7] = 255
            self.items[k] = home_pose(k)

    def calm(self):
        """정지했거나 실패한 뒤: 손을 열고 위로 빠져 접은 자세로 돌아간다. 부딪힘은 보지 않는다"""
        keep, self.check = self.check, lambda: None
        try:
            if not self.held:
                self.data.ctrl[7] = 255
                self.wait(0.5)
            for p in (self.tip() + [0, 0, 0.1], (0.42, 0, 0.6), CARRY):
                if (q := self.ik(np.array(p, float))) is not None:
                    self.wait(1.0, q)
        finally:
            self.check = keep

    def joints(self):
        """Gazebo에 그릴 관절 값 (human_model.JOINTS 순서)"""
        q = self.data.qpos
        return [*q[:7], q[7], q[8], *(0.0 if k == self.held else AWAY for k in ("cup", "medicine", "remote", "extinguisher"))]


def trial(n=30, seed=0, picture=None):
    """로봇이 조금씩 다르게 섰을 때 집고, 내밀고, 돌아오기"""
    rng, bad, t0 = np.random.default_rng(seed), {}, time.time()
    arm = BodyArm(seed=seed)
    for k in range(n):
        item = list(SPOTS)[k % 4]
        arm.reset()
        arm.slip = int(k % 10 == 9)
        x, y, _ = STATIONS[SPOTS[item][0]]["at"]
        stop = {"counter": 0.90, "stand": 0.68}[SPOTS[item][0]]
        robot = (x + rng.uniform(-0.12, 0.12), stop + rng.uniform(-0.08, 0.08), -math.pi / 2 + rng.uniform(-0.25, 0.25))
        try:
            arm.pick(item, robot)
            arm.reach(AIM if item == "extinguisher" else OFFER)
            if picture and k < 4:
                picture(arm, k)
            if item == "extinguisher":
                arm.reach(CARRY)
                arm.place(item, robot)
            else:
                arm.let_go()
        except ArmError as e:
            bad[k] = (item, [round(float(v), 2) for v in robot], str(e))
    print(f"{n}번 중 {n - len(bad)}번 성공, {time.time() - t0:.0f}초, 팔 시간 {arm.data.time:.0f}초", bad)


if __name__ == "__main__" and "--ros-args" not in sys.argv:
    trial(*map(int, sys.argv[1:3]))
