"""사람형 로봇의 팔 노드. human.launch.py가 켠다. 계산은 arm_body.py(MuJoCo), 그리기는 Gazebo.

  /arm/request  {"id", "cmd", "item"} -> /arm/result {"id", "code", "detail"}
    cmd: load 집어 들기, stash 든 약통을 받침의 약통 자리에 두기, lift 그 약통을 다시 들기, offer 앞으로 내밀기, take 사람이 가져감, drop 바닥에 내려놓기, stow 접기, aim 소화기 겨누기, place 제자리에 놓기, restock 모두 제자리로
  /arm/state    {"tray": 손에 든 물건, "deck": 약통 자리의 물건, "hand": true, "pose", "busy", "ready"}  (래치)
  /arm/joints   Gazebo 로봇의 팔 관절 값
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
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import arm_body as ab
from . import arm_model as am
from .human_model import JOINTS
from .sim_models import item_sdf, station_sdf
from .sim_tools import yaw_of

HAND = (0.035, -0.222, 0.74)         # 사람 모형의 오른손 (사람 좌표)


class BodyArmNode(Node):
    def __init__(self):
        super().__init__("arm_body", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.arm = ab.BodyArm(tick=self.tick)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
        self.setter = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.pub_state = self.create_publisher(String, "/arm/state", latched)
        self.pub_result = self.create_publisher(String, "/arm/result", 10)
        self.pub_joints = self.create_publisher(JointTrajectory, "/arm/joints", 10)
        self.robot, self.safety, self.jobs, self.person = None, {}, queue.Queue(), None
        self.busy, self.pose, self.stuck, self.fixed = False, "carry", False, None
        self.given, self.todo, self.ready, self.held = {}, None, False, None
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 10)
        self.create_subscription(String, "/sim/person_state", lambda m: setattr(self, "person", json.loads(m.data)), 10)
        self.create_subscription(String, "/safety/state", lambda m: setattr(self, "safety", json.loads(m.data)), latched)
        self.create_subscription(String, "/arm/request", lambda m: self.jobs.put(json.loads(m.data)), 10)
        self.create_timer(0.04, self.show)
        threading.Thread(target=self.work, daemon=True).start()

    def on_robot(self, m):
        p, t = m.pose.pose, m.twist.twist
        self.robot = (p.position.x, p.position.y, yaw_of(p.orientation), math.hypot(t.linear.x, t.linear.y) + abs(t.angular.z) * 0.1)

    def state(self):
        self.pub_state.publish(String(data=json.dumps({"tray": self.arm.held or "", "deck": self.arm.deck or "", "hand": True, "pose": self.pose, "busy": self.busy, "ready": self.ready})))

    # ---------- Gazebo 화면 ----------
    def build(self):
        self.todo = [(k, station_sdf("arm_" + k, k, 2 * v["half"][0], 2 * v["half"][1], v["h"]), (*v["at"][:2], 0.0), am_yaw(v["at"][2]))
                     for k, v in ab.STATIONS.items()]
        self.todo += [(k, item_sdf("arm_" + k, am.SHAPES[k]), *ab.home_pose(k)) for k in ab.SPOTS]
        self.next_part()

    def next_part(self, done=None):
        """하나가 만들어지면 다음을 보낸다(한꺼번에 보내면 요청이 사라진다)"""
        if done is not None and not done.result().success:
            self.get_logger().error(f"만들기 실패: {done.result().status_message}")
        if not self.todo:
            self.ready = True
            self.state()
            self.get_logger().info("팔 준비됨")
            return
        name, xml, p, q = self.todo.pop(0)
        r = SpawnEntity.Request(name="arm_" + name, xml=xml, reference_frame="world")
        fill(r.initial_pose, p, q)
        self.spawn.call_async(r).add_done_callback(self.next_part)

    def set(self, name, p, q=(1, 0, 0, 0)):
        s = EntityState(name="arm_" + name, reference_frame="world")
        fill(s.pose, p, q)
        self.setter.call_async(SetEntityState.Request(state=s))

    def show(self):
        """관절 값은 쉬는 동안에도 계속 보낸다. Gazebo의 관절은 붙잡아 주지 않으면 로봇이 돌 때 흔들린다."""
        if self.todo is None:
            if self.spawn.service_is_ready() and self.robot:
                self.build()
            return
        t = JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(positions=[float(v) for v in self.arm.joints()])])
        t.header.frame_id = "map"
        self.pub_joints.publish(t)
        if self.arm.held != self.held:                          # 집은 순간 받침 위의 것을 치우고, 놓은 순간 다시 놓는다
            for k in filter(None, (self.held, self.arm.held)):
                self.set(k, *(self.arm.items[k] if k != self.arm.held else ((0, 0, -5.0), (1, 0, 0, 0))))
            self.held = self.arm.held
        for k, end in list(self.given.items()):                 # 받아 간 물건은 잠시 사람 손에 있다가 사라진다
            if self.person and time.time() < end:
                a, c, s = self.person.get("yaw", 0.0), math.cos(self.person.get("yaw", 0.0)), math.sin(self.person.get("yaw", 0.0))
                z = 0.05 if self.person.get("mode") == "fall" else HAND[2]
                self.set(k, (self.person["x"] + c * HAND[0] - s * HAND[1], self.person["y"] + s * HAND[0] + c * HAND[1], z), am_yaw(a))
            else:
                self.set(k, (0, 0, -5.0))
                del self.given[k]

    # ---------- 일 ----------
    def tick(self, arm):
        """팔이 움직이는 동안 0.02초(시뮬레이션 시간)마다: 멈춤 확인, 실제 시간에 맞추기"""
        if self.safety.get("latched") and self.safety.get("level") in ("STOP", "FAULT"):
            raise ab.ArmError("E_STOP", str(self.safety.get("reason")))
        if self.fixed and math.dist(self.fixed[:2], self.robot[:2]) > 0.02:
            raise ab.ArmError("TRAY_MOVED", "집는 동안 로봇이 움직였어요")
        late = time.time() - self.t0 - (arm.data.time - self.s0)
        if late < 0:
            time.sleep(-late)

    def clock(self):
        self.t0, self.s0 = time.time(), self.arm.data.time

    def still(self):
        end = time.time() + 3.0
        while (self.robot is None or self.robot[3] > 0.01) and time.time() < end:
            time.sleep(0.05)
        self.fixed = self.robot
        return self.robot[:3]

    def do(self, cmd, item):
        arm = self.arm
        self.clock()
        if self.stuck:                                          # 정지했던 팔을 푼다. 집던 물건은 제자리로 되돌린 것으로 친다
            arm.calm()
            arm.look(self.robot[:3])
            self.stuck, self.pose = False, "carry"
        if cmd == "load":
            arm.pick(item, self.still())
        elif cmd == "place":
            arm.place(item, self.still())
        elif cmd in ("stash", "lift"):
            arm.look(self.still())
            try:
                getattr(arm, cmd)()
            except ab.ArmError as e:                            # 작업대에 바짝 섰다: 물러나 다시 하게 한다 (fetch.restand)
                raise ab.ArmError(e.code, f"{e.detail}, shift=-0.12") if e.code == "COLLISION" else e
        elif cmd in ("offer", "aim", "stow"):
            arm.reach({"offer": ab.OFFER, "aim": ab.AIM, "stow": ab.CARRY}[cmd], 1.2)
            self.pose = {"stow": "carry"}.get(cmd, cmd)
        elif cmd == "take":
            if arm.held and item != arm.deck:
                self.given[arm.held] = time.time() + 20
                arm.let_go()
            elif arm.deck:                                      # 약통 자리에서 바로 집어 갔다
                self.given[arm.deck], arm.deck = time.time() + 20, None
            self.pose = "carry"
        elif cmd == "drop":
            if k := arm.held:
                x, y, a = self.still()
                arm.let_go()
                self.set(k, (x + 0.42 * math.cos(a), y + 0.42 * math.sin(a), 0.0), am_yaw(a))
            self.pose = "carry"
        elif cmd == "restock":
            arm.restock(item or None)
            for k in [item] if item else ab.SPOTS:
                self.given.pop(k, None)
                if k != arm.held:
                    self.set(k, *arm.items[k])

    def work(self):
        while True:
            job = self.jobs.get()
            code, detail, self.busy, self.fixed = "OK", "", True, None
            self.state()
            try:
                self.do(job["cmd"], job.get("item"))
            except ab.ArmError as e:
                code, detail = e.code, e.detail
                self.fixed = None
                if code == "E_STOP":
                    self.stuck = True
                elif code not in ("OUT_OF_REACH", "NO_ITEM", "TRAY_FULL"):
                    self.clock()
                    try:
                        self.arm.calm()
                    except ab.ArmError:
                        self.stuck = True
            except Exception as e:
                code, detail = "ERROR", repr(e)
            self.busy = False
            self.state()
            self.get_logger().info(f"{job['cmd']} {job.get('item', '')}: {code} {detail}")
            self.pub_result.publish(String(data=json.dumps({"id": job["id"], "code": code, "detail": detail}, ensure_ascii=False)))


def am_yaw(a):
    return math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)


def fill(pose, p, q):
    pose.position.x, pose.position.y, pose.position.z = map(float, p)
    o = pose.orientation
    o.w, o.x, o.y, o.z = map(float, q)


def main():
    rclpy.init()
    if not am.ready():
        print("로봇 팔 준비가 안 됨: bash tools/setup_arm.sh 를 먼저 실행해 주세요.", flush=True)
        return
    node = BodyArmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
