"""시뮬레이션 속 사람·침대 (평가와 시연용. 로봇의 판단에는 쓰지 않는다). sim.launch.py assist:=true 로 켠다.

/sim/person 으로 시킨다:  ros2 topic pub --once /sim/person std_msgs/msg/String "data: stand"
  lie 침대에 눕기 · stand 침대 옆에 서기 · follow 로봇 뒤를 따라 걷기 · wait 그 자리에 서 있기
  fall 그 자리에 말없이 쓰러지기 (wait, walk, follow로 다시 일어남)
  at X Y 그 자리에 놓기 · walk X,Y;X,Y 그 점들을 지나 걷기 · speed V 걷는 속도 [m/s]
불이 나 있는 동안(/sim/fire_state) 따라 걷는 걸음은 HURRY배로 빨라진다.
/sim/person_state 로 정답 위치를 알린다. 사람은 다리 두 개(반지름 5 cm)와 몸통으로 된 모형이다.
"""
import json
import math

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .sim_models import bed_sdf, person_sdf
from .walls import BED, COUNTER_BOX, Walls

LIE = (0.55, 2.65)                       # 누웠을 때 발의 위치, 머리는 -y 쪽
STAND = (1.4, 2.5)                       # 일어나 서는 자리
GAP, SPEED = 0.8, 0.3                    # 로봇과 두는 거리 [m], 걷는 속도 [m/s]
HURRY = 1.5                              # 불이 났을 때 걸음이 빨라지는 정도
JUMP = 0.5                               # 로봇의 자리가 한 번에 이만큼 바뀌면 순간 이동한 것이다 [m]
RISE = 2.0                               # 눕거나 일어나는 데 걸리는 시간 [s]
FLAT = (0.5, 0.5, -0.5, 0.5)             # 누운 방향 (w, x, y, z): 천장을 보고, 머리는 -y 쪽


def down(a):
    """바닥에 등을 대고 누운 방향. 머리는 발에서 a 쪽"""
    c, s, h = math.cos(a / 2), math.sin(a / 2), math.sqrt(0.5)
    return -s * h, c * h, s * h, c * h           # z축 a 회전 · y축 90도 회전 · z축 180도 회전


def between(a, b, u):
    """두 방향 사이의 방향 (w, x, y, z)"""
    c = sum(p * q for p, q in zip(a, b))
    b, c = (b, c) if c > 0 else ([-v for v in b], -c)
    t = math.acos(min(1.0, c))
    if t < 1e-4:
        return tuple(b)
    return tuple((math.sin((1 - u) * t) * p + math.sin(u * t) * q) / math.sin(t) for p, q in zip(a, b))


class PersonSim(Node):
    def __init__(self):
        super().__init__("person_sim", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
        self.move = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.pub = self.create_publisher(String, "/sim/person_state", 10)
        self.create_subscription(String, "/sim/person", self.on_cmd, 10)
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 10)
        self.walls = Walls()
        self.create_subscription(String, "/arm/state", lambda _: self.walls.add(COUNTER_BOX),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.hurry = False
        self.create_subscription(String, "/sim/fire_state", lambda m: setattr(self, "hurry", bool(json.loads(m.data).get("on"))), 10)
        self.speed, self.seen = SPEED, None       # seen: 따라 걷는 길에 마지막으로 넣은 로봇의 자리
        self.mode, self.x, self.y, self.yaw = "lie", *LIE, 0.0
        self.path, self.robot, self.last = [], None, None
        self.body, self.turning = ((*LIE, 0.52), FLAT), None      # 그리는 자세, 눕거나 일어나는 중이면 (시작 시각, 처음 자세)
        self.ready = 0
        self.create_timer(0.05, self.tick)

    def add(self, name, xml, x, y):
        r = SpawnEntity.Request(name=name, xml=xml, reference_frame="world")
        r.initial_pose.position.x, r.initial_pose.position.y = float(x), float(y)
        self.spawn.call_async(r).add_done_callback(lambda f: setattr(self, "ready", self.ready + 1))

    def on_robot(self, m):
        p = m.pose.pose.position
        self.robot = (p.x, p.y)
        if self.mode == "follow" and (not self.seen or math.dist(self.seen, self.robot) > 0.05):
            # 로봇이 지난 자리를 그대로 밟는다. 처음에 로봇까지 갈 때와 로봇이 순간 이동했을 때는 벽을 돌아가는 길을 찾는다
            here = self.seen if self.seen and math.dist(self.seen, self.robot) < JUMP else None
            if here:
                self.path.append(self.robot)
            else:
                self.path = self.walls.route((self.x, self.y), self.robot) or []
                if not self.path:
                    self.get_logger().warn("로봇에게 걸어갈 길이 없어 그 자리에 서 있는다")
            self.seen = self.robot

    def on_cmd(self, m):
        c, *a = m.data.split(maxsplit=1)
        self.get_logger().info(f"사람: {m.data}")
        if c == "speed":
            self.speed = float(a[0])
            return
        if c == "lie":
            self.x, self.y = LIE
        elif c == "stand":
            self.x, self.y = STAND
        elif c == "at":
            self.x, self.y = map(float, a[0].split()[:2])
        self.seen = None
        if c == "fall" and self.mode != "fall":      # 뒤로 넘어진다. 벽에 걸리면 누울 자리가 있는 쪽으로
            turns = [math.pi, 0.0, math.pi / 2, -math.pi / 2, *(k * math.pi / 6 for k in range(12))]
            hit = lambda a: any(math.dist((self.x + d * math.cos(a), self.y + d * math.sin(a)), self.robot) < 0.55 for d in (0.3, 0.6, 0.9, 1.2, 1.5))      # noqa: E731  로봇 위로 넘어지지 않는다
            room = [(0.0 if hit(self.yaw + k) else min(1.7, self.walls.reach(self.x, self.y, self.yaw + k)), -i, self.yaw + k) for i, k in enumerate(turns)]
            self.yaw = max(room)[2]
        self.path = [tuple(map(float, p.split(","))) for p in a[0].split(";")] if c == "walk" else []
        if (c == "stand") != (self.mode == "stand") and "lie" in (c, self.mode) or c != "at" and c != self.mode and "fall" in (c, self.mode):
            self.turning = self.get_clock().now().nanoseconds * 1e-9, self.body
        self.mode = c

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.ready == 0:
            if self.spawn.service_is_ready() and self.robot:
                self.ready = 0.1
                self.add("bed", bed_sdf("bed"), *BED)
                self.add("person", person_sdf("person"), *LIE)
            return
        dt, self.last = min(0.2, now - (self.last or now)), now
        step = self.speed * (HURRY if self.hurry and self.mode == "follow" else 1.0) * dt
        if self.mode in ("follow", "walk") and not self.turning:
            while self.path and step > 0:
                if self.mode == "follow" and math.dist((self.x, self.y), self.robot) < GAP:
                    break
                tx, ty = self.path[0]
                d = math.dist((self.x, self.y), (tx, ty))
                if d <= step:
                    self.x, self.y, step = tx, ty, step - d
                    self.path.pop(0)
                else:
                    self.yaw = math.atan2(ty - self.y, tx - self.x)
                    self.x += step * (tx - self.x) / d
                    self.y += step * (ty - self.y) / d
                    step = 0
        s = EntityState(name="person", reference_frame="world")
        p, q = ((self.x, self.y, 0.52), FLAT) if self.mode == "lie" else ((self.x, self.y, 0.0), (math.cos(self.yaw / 2), 0.0, 0.0, math.sin(self.yaw / 2)))
        if self.mode == "fall":
            p, q = (self.x, self.y, 0.16), down(self.yaw)
        if self.turning:
            t0, (p0, q0) = self.turning
            u = min(1.0, max(0.0, (now - t0) / (1.0 if self.mode == "fall" else RISE)))
            u, self.turning = u * u * (3 - 2 * u), self.turning if u < 1 else None
            p, q = tuple(a + u * (b - a) for a, b in zip(p0, p)), between(q0, q, u)
        self.body = p, q
        s.pose.position.x, s.pose.position.y, s.pose.position.z = map(float, p)
        o = s.pose.orientation
        o.w, o.x, o.y, o.z = map(float, q)
        self.move.call_async(SetEntityState.Request(state=s))
        self.pub.publish(String(data=json.dumps({"mode": self.mode, "x": self.x, "y": self.y, "yaw": self.yaw,
                                                 "left": len(self.path), "ready": self.ready > 2})))


def main():
    rclpy.init()
    node = PersonSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
