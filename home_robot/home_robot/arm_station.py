"""주방 작업대의 로봇 팔 노드 (시뮬레이션). sim.launch.py arm:=true 로 켠다. 준비: bash tools/setup_arm.sh

팔과 물건의 물리는 MuJoCo(arm_model.py)가 계산하고, 집과 로봇은 Gazebo가 계산한다. 이 노드가 둘을 잇는다.
  /arm/request  {"id", "cmd": load|take|restock, "item"}  ->  /arm/result {"id", "code", "detail"}
  /arm/state    {"tray": 쟁반의 물건 또는 "", "busy", "ready"}  (래치)
쟁반의 자리는 작업대 위 카메라로 본다고 가정하고, 로봇의 정답 위치에 표준편차 3 mm 오차를 더해 흉내 낸다.
로봇이 달리는 동안 쟁반 위 물건은 로봇에 붙여서 그린다(흔들려 떨어지는 것은 계산하지 않는다).
싣는 도중 안전 정지가 걸리면 팔도 그 자리에서 멈춘다. '재개' 뒤 첫 요청에서 손을 놓고 처음 자세로 돌아가며,
들고 있던 물건은 사람이 작업대에 다시 올려놓은 것으로 친다.
"""
import json
import math
import queue
import threading
import time

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from . import arm_model as am
from .sim_models import arm_link_sdf, counter_sdf, item_sdf
from .sim_tools import yaw_of


class ArmStation(Node):
    def __init__(self):
        super().__init__("arm_station", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.show = bool(self.declare_parameter("show", False).value)      # 화면이 있을 때만 팔 마디를 그린다
        self.arm = am.Arm(tick=self.tick)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
        self.setter = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.pub_state = self.create_publisher(String, "/arm/state", latched)
        self.pub_result = self.create_publisher(String, "/arm/result", 10)
        self.robot, self.safety, self.jobs = None, {}, queue.Queue()
        self.busy, self.made, self.need, self.stuck = False, 0, -1, None
        self.offset, self.drawn = {}, 0.0                                  # 쟁반 위 물건의 자리 (로봇 기준)
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 10)
        self.create_subscription(String, "/safety/state", lambda m: setattr(self, "safety", json.loads(m.data)), latched)
        self.create_subscription(String, "/arm/request", lambda m: self.jobs.put(json.loads(m.data)), 10)
        self.create_timer(0.05, self.carry)
        threading.Thread(target=self.work, daemon=True).start()

    def on_robot(self, m):
        p, t = m.pose.pose, m.twist.twist
        self.robot = (p.position.x, p.position.y, yaw_of(p.orientation), math.hypot(t.linear.x, t.linear.y) + abs(t.angular.z) * 0.1)

    def state(self):
        self.pub_state.publish(String(data=json.dumps({"tray": self.arm.on_tray or "", "busy": self.busy, "ready": True})))

    # ---------- Gazebo 화면 ----------
    def add(self, name, xml, p, q=(1, 0, 0, 0)):
        r = SpawnEntity.Request(name=name, xml=xml, reference_frame="world")
        o, w = r.initial_pose.position, r.initial_pose.orientation
        o.x, o.y, o.z = map(float, p)
        w.w, w.x, w.y, w.z = map(float, q)
        self.spawn.call_async(r).add_done_callback(lambda f: self.on_made(name, f.result()))

    def on_made(self, name, r):
        self.made += 1
        if not r.success:
            self.get_logger().error(f"{name} 만들기 실패: {r.status_message}")
        self.next_part()

    def next_part(self):
        """하나가 만들어지면 다음을 보낸다. 15개를 한꺼번에 보냈더니 요청 줄(10칸)이 넘쳐 4개가 사라졌다."""
        if self.parts:
            t = self.parts.pop(0)
            self.add("arm_" + t[0], *t[1:])

    def set(self, name, p, q=(1, 0, 0, 0)):
        s = EntityState(name="arm_" + name, reference_frame="world")
        s.pose.position.x, s.pose.position.y, s.pose.position.z = map(float, p)
        o = s.pose.orientation
        o.w, o.x, o.y, o.z = map(float, q)
        self.setter.call_async(SetEntityState.Request(state=s))

    def build(self):
        x, y, z, a = am.STATION
        half = (math.cos(a / 2), 0, 0, math.sin(a / 2))
        todo = [("counter", counter_sdf("arm_counter", 2 * am.COUNTER[0], 2 * am.COUNTER[1], z), (x, y, 0), half)]
        for name, p, q in self.arm.poses():
            if name in am.ITEMS:
                todo.append((name, item_sdf("arm_" + name, am.ITEMS[name]), *am.to_world(p, q)))
            elif self.show:
                todo.append((name, arm_link_sdf("arm_" + name, name, am.MODEL / "assets"), *am.to_world(p, q)))
        self.need = len(todo)
        self.parts = todo
        self.next_part()

    def draw(self):
        for name, p, q in list(self.arm.poses()):
            if (self.show or name in am.ITEMS) and name != "link0":
                self.set(name, *am.to_world(p, q))

    def carry(self):
        """로봇 위의 물건을 로봇과 함께 옮긴다."""
        if self.need < 0:
            if self.spawn.service_is_ready() and self.robot:
                self.need = 0
                self.build()
            return
        if 0 < self.need <= self.made:
            self.need = 0
            self.state()
            self.get_logger().info("팔 준비됨")
        item = self.arm.on_tray
        if item and not self.busy and item in self.offset:
            (dx, dy, z, da), (x, y, a, _) = self.offset[item], self.robot
            self.set(item, (x + math.cos(a) * dx - math.sin(a) * dy, y + math.sin(a) * dx + math.cos(a) * dy, z),
                     (math.cos((a + da) / 2), 0, 0, math.sin((a + da) / 2)))

    # ---------- 팔 ----------
    def tick(self, arm):
        """팔이 움직이는 동안 0.02초(시뮬레이션 시간)마다: 멈춤 확인, 실제 시간에 맞추기, 화면 갱신"""
        if self.safety.get("latched") and self.safety.get("level") in ("STOP", "FAULT"):
            raise am.ArmError("E_STOP", str(self.safety.get("reason")))
        if self.start and math.dist(self.start[:2], self.robot[:2]) > 0.02:
            raise am.ArmError("TRAY_MOVED", "싣는 동안 로봇이 움직였어요")
        late = time.time() - self.t0 - (arm.data.time - self.s0)
        if late < 0:
            time.sleep(-late)
        if time.time() - self.drawn > 0.1:
            self.drawn = time.time()
            self.draw()

    def clock(self):
        self.t0, self.s0 = time.time(), self.arm.data.time

    def load(self, item):
        arm = self.arm
        end = time.time() + 3.0
        while (self.robot is None or self.robot[3] > 0.01) and time.time() < end:
            time.sleep(0.05)
        self.start = None
        if self.stuck:                                      # 정지했던 팔을 푼다
            self.clock()
            arm.retreat()
            arm.restock(self.stuck)
            self.stuck = None
        self.start = self.robot
        x, y, a = am.to_arm(*self.robot[:3])
        arm.place_tray(x, y, a)
        self.clock()
        dx, dy = arm.rng.normal(0, 0.003, 2)
        try:
            arm.load(item, (x + dx, y + dy))
        except am.ArmError as e:
            if e.code == "E_STOP":
                self.stuck = item
            elif e.code not in ("OUT_OF_REACH", "NO_ITEM", "TRAY_FULL"):
                self.start = None
                self.clock()
                arm.retreat()
                if e.code == "TRAY_MOVED":
                    arm.restock(item)
            raise
        p, q = am.to_world(arm.where(item), arm.data.body(item).xquat)
        rx, ry, ra, _ = self.robot
        c, s = math.cos(ra), math.sin(ra)
        self.offset[item] = (c * (p[0] - rx) + s * (p[1] - ry), -s * (p[0] - rx) + c * (p[1] - ry), p[2],
                             math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)) - ra)

    def work(self):
        while True:
            job = self.jobs.get()
            code, detail, self.busy, self.start = "OK", "", True, None
            self.state()
            try:
                if job["cmd"] == "load":
                    self.load(job["item"])
                elif job["cmd"] == "take":                  # 사람이 가져갔다: 쟁반에서 치운다
                    self.arm.put(job["item"], (3.0, 3.0, 0.0))
                    self.arm.on_tray = None
                    self.set(job["item"], (0.0, 0.0, -2.0))
                elif job["cmd"] == "restock":
                    for k in am.ITEMS:
                        self.arm.restock(k)
            except am.ArmError as e:
                code, detail = e.code, e.detail
            except Exception as e:
                code, detail = "ERROR", repr(e)
            if job["cmd"] != "take":
                self.draw()
            self.arm.park_tray() if code == "OK" and job["cmd"] == "restock" else None
            self.busy = False
            self.state()
            self.get_logger().info(f"{job['cmd']} {job.get('item', '')}: {code} {detail}")
            self.pub_result.publish(String(data=json.dumps({"id": job["id"], "code": code, "detail": detail}, ensure_ascii=False)))


def main():
    rclpy.init()
    if not am.ready():
        print("로봇 팔 준비가 안 됨: bash tools/setup_arm.sh 를 먼저 실행해 주세요.", flush=True)
        return
    node = ArmStation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
