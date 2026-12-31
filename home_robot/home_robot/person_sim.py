"""시뮬레이션 속 사람·침대 (평가와 시연용. 로봇의 판단에는 쓰지 않는다). sim.launch.py assist:=true 로 켠다.

/sim/person 으로 시킨다:  ros2 topic pub --once /sim/person std_msgs/msg/String "data: stand"
  lie 침대에 눕기 · stand 침대 옆에 서기 · follow 로봇 뒤를 따라 걷기 · wait 그 자리에 서 있기
  at X Y 그 자리에 놓기 · walk X,Y;X,Y 그 점들을 지나 걷기 · speed V 걷는 속도 [m/s]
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
from std_msgs.msg import String

from .sim_models import bed_sdf, person_sdf

BED = (0.55, 1.95)                       # 침대 가운데 (0.9 x 1.6 m, 높이 0.4)
LIE = (0.55, 2.65)                       # 누웠을 때 발의 위치, 머리는 -y 쪽
STAND = (1.4, 2.5)                       # 일어나 서는 자리
GAP, SPEED = 0.8, 0.3                    # 로봇과 두는 거리 [m], 걷는 속도 [m/s]


class PersonSim(Node):
    def __init__(self):
        super().__init__("person_sim", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
        self.move = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.pub = self.create_publisher(String, "/sim/person_state", 10)
        self.create_subscription(String, "/sim/person", self.on_cmd, 10)
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 10)
        self.speed = SPEED
        self.mode, self.x, self.y, self.yaw = "lie", *LIE, 0.0
        self.path, self.robot, self.last = [], None, None
        self.ready = 0
        self.create_timer(0.05, self.tick)

    def add(self, name, xml, x, y):
        r = SpawnEntity.Request(name=name, xml=xml, reference_frame="world")
        r.initial_pose.position.x, r.initial_pose.position.y = float(x), float(y)
        self.spawn.call_async(r).add_done_callback(lambda f: setattr(self, "ready", self.ready + 1))

    def on_robot(self, m):
        p = m.pose.pose.position
        self.robot = (p.x, p.y)
        if self.mode == "follow" and (not self.path or math.dist(self.path[-1], self.robot) > 0.05):
            self.path.append(self.robot)          # 로봇이 지난 자리를 그대로 밟는다(벽을 뚫지 않게)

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
        self.path = [tuple(map(float, p.split(","))) for p in a[0].split(";")] if c == "walk" else []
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
        step = self.speed * dt
        if self.mode in ("follow", "walk"):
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
        s.pose.position.x, s.pose.position.y = float(self.x), float(self.y)
        if self.mode == "lie":
            s.pose.position.z, s.pose.orientation.x, s.pose.orientation.w = 0.5, math.sqrt(0.5), math.sqrt(0.5)
        else:
            s.pose.orientation.z, s.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.move.call_async(SetEntityState.Request(state=s))
        self.pub.publish(String(data=json.dumps({"mode": self.mode, "x": self.x, "y": self.y,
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
