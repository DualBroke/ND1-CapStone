"""시뮬레이션 속 불과 온도 센서 (평가와 시연용). human.launch.py가 켠다. 계산은 fire_model.py.

시키기  /sim/fire :  ros2 topic pub --once /sim/fire std_msgs/msg/String "data: start stove"
  start stove|outlet [slow|medium|fast] 불 내기 · cook [kW] 요리하는 열(불 아님) · clear 처음으로
  valve off|on 소화기 밸브 고장 내기·고치기 · empty 소화기 비우기
로봇이 받는 값
  /home/temperature {방: 도}          방마다 천장에 단 온도 센서, 1초에 한 번
  /extinguisher/state {"open", "left": 남은 소화제 [초]}  로봇용 소화기의 전자 밸브가 무선으로 알리는 상태, 1초에 5번. 고장 나면 오지 않는다
  /head/thermal     {"hot": 도, "bearing": 로봇이 보는 쪽에서 왼쪽으로 몇 rad}     머리의 열화상 센서. 벽에 가리면 hot은 기온이다
로봇이 보내는 값
  /robot/spray      {"on": true}       소화기 밸브를 여는 무선 신호. 받침에서 들려 있어야 열리고, 거리와 방향이 맞아야 불이 줄어든다
정답(로봇은 쓰지 않는다)  /sim/fire_state {"on", "q", "site", "x", "y", "agent", "burned", ...}
"""
import json
import math
import time

import numpy as np
import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from . import fire_model as fm
from .human_model import ARM
from .map_check import MapCheck
from .sim_models import flame_sdf, puff_sdf
from .sim_tools import yaw_of

SIZES = (0.22, 0.45, 0.8)            # 불꽃 높이 세 가지 [m]
SMOKES, SPRAYS = 8, 12
NOZZLE = (0.65, 0.80)                # 겨눈 자세에서 노즐의 자리 (앞으로, 높이)
VIEW, SEE = math.radians(60), 9.0    # 열화상 센서의 좌우 시야, 거리


class FireSim(Node):
    def __init__(self):
        super().__init__("fire_sim", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.fire, self.map, self.rng = fm.Fire(), MapCheck(), np.random.default_rng()
        self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
        self.setter = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.pub_temp = self.create_publisher(String, "/home/temperature", 10)
        self.pub_heat = self.create_publisher(String, "/head/thermal", 10)
        self.pub_state = self.create_publisher(String, "/sim/fire_state", 10)
        self.pub_valve = self.create_publisher(String, "/extinguisher/state", 10)
        self.robot, self.spray, self.sprayed, self.last, self.n = None, False, 0.0, None, 0
        self.valve, self.lifted = True, False      # 밸브가 멀쩡한가, 로봇이 소화기를 들고 있는가(들려야 잠금이 풀린다)
        self.create_subscription(String, "/arm/state", lambda m: setattr(self, "lifted", json.loads(m.data).get("tray") == "extinguisher"),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.todo, self.shown = None, None
        self.smoke = [i / SMOKES for i in range(SMOKES)]
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 10)
        self.create_subscription(String, "/sim/fire", self.on_cmd, 10)
        self.create_subscription(String, "/robot/spray", self.on_spray, 10)
        self.create_timer(0.1, self.tick)

    def on_robot(self, m):
        p = m.pose.pose
        self.robot = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_spray(self, m):
        self.spray, self.sprayed = bool(json.loads(m.data)["on"]), time.time()

    def on_cmd(self, m):
        c, *a = m.data.split()
        self.get_logger().info(f"불: {m.data}")
        if c == "start" and a and a[0] in fm.SITES:
            self.fire.start(a[0], fm.ALPHA.get(a[1] if a[1:] else "medium", fm.ALPHA["medium"]))
        elif c == "cook":
            self.fire.cook(float(a[0]) if a else 3.0)
        elif c == "clear":
            self.fire.clear()
            self.valve = True
        elif c == "valve":
            self.valve = a[:1] != ["off"]
        elif c == "empty":
            self.fire.agent = 0.0

    # ---------- 화면 ----------
    def build(self, done=None):
        """불꽃과 연기를 하나씩 땅 밑에 만들어 둔다. 불이 나면 자리만 옮긴다"""
        if self.todo is None:
            self.todo = [(f"flame{s}{k}", flame_sdf(f"flame{s}{k}", k, h)) for s, h in enumerate(SIZES) for k in range(3)]
            self.todo += [(f"smoke{i}", puff_sdf(f"smoke{i}", 0.10 + 0.05 * i / 2, "0.25 0.25 0.27", 0.45 + 0.05 * i)) for i in range(SMOKES)]
            self.todo += [(f"spray{i}", puff_sdf(f"spray{i}", 0.035 + 0.14 * i / SPRAYS, "0.97 0.97 1.0", 0.25 + 0.05 * i)) for i in range(SPRAYS)]
        if self.todo:
            name, xml = self.todo.pop(0)
            r = SpawnEntity.Request(name=name, xml=xml, reference_frame="world")
            r.initial_pose.position.z = -8.0
            self.spawn.call_async(r).add_done_callback(self.build)
        else:
            self.shown = {}

    def put(self, name, x, y, z):
        if z < -7 and self.shown.get(name, -8.0) < -7:
            return
        self.shown[name] = z
        s = EntityState(name=name, reference_frame="world")
        s.pose.position.x, s.pose.position.y, s.pose.position.z = float(x), float(y), float(z)
        a = self.rng.uniform(0, 6.28) if name.startswith("flame") else 0.0
        s.pose.orientation.z, s.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        self.setter.call_async(SetEntityState.Request(state=s))

    def draw(self, dt):
        f = self.fire
        _, x, y, z = fm.SITES[f.site or "stove"]
        size = -1 if not f.on or f.q < 0.4 else 0 if f.q < 8 else 1 if f.q < 35 else 2
        turn = self.n % 3
        for s in range(3):
            for k in range(3):
                on = s == size and k == turn
                self.put(f"flame{s}{k}", x, y, z if on else -8.0)
        smoky = f.on and f.q > 2 or f.out_at is not None and f.t - f.out_at < 12
        for i in range(SMOKES):
            self.smoke[i] = (self.smoke[i] + dt * 0.45) % 1.0
            u = self.smoke[i]
            h = 1.0 + 0.8 * min(1.0, f.q / 40)
            self.put(f"smoke{i}", x - 0.5 * u * u + 0.08 * math.sin(9 * u + i), y - 0.9 * u * u + 0.08 * math.cos(7 * u + i), z + 0.25 + h * u if smoky else -8.0)
        for i in range(SPRAYS):
            if self.spraying() and self.robot:
                rx, ry, a = self.robot
                far = 0.15 + 1.5 * ((i / SPRAYS + self.n * 0.09) % 1.0)
                side = 0.10 * far * math.sin(5.1 * i + self.n)
                nx, ny = ARM[0] + NOZZLE[0] - 0.12 + far, side
                self.put(f"spray{i}", rx + nx * math.cos(a) - ny * math.sin(a), ry + nx * math.sin(a) + ny * math.cos(a), NOZZLE[1] + 0.06 * far * math.cos(3 * i + self.n) + 0.05 * far)
            else:
                self.put(f"spray{i}", 0, 0, -8.0)

    # ---------- 계산 ----------
    def spraying(self):
        return self.spray and time.time() - self.sprayed < 1.0 and self.fire.agent > 0 and self.valve and self.lifted

    def view(self):
        """로봇에서 불까지 (거리, 보는 쪽과의 각도, 벽에 가리지 않는가)"""
        if not self.robot or not self.fire.site:
            return None
        _, x, y, _ = fm.SITES[self.fire.site]
        rx, ry, a = self.robot
        d = math.dist((x, y), (rx, ry))
        off = math.remainder(math.atan2(y - ry, x - rx) - a, 2 * math.pi)
        return d, off, self.map.open_line((rx, ry), (x, y), 0.75)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.todo is None and self.robot and self.spawn.service_is_ready():
            self.build()
        dt, self.last = min(0.5, max(0.0, now - (self.last if self.last is not None else now))), now
        self.n += 1
        v = self.view()
        self.fire.step(dt, self.spraying() and bool(v and v[2]), v[0] - NOZZLE[0] if v else 9.0, v[1] if v else 3.0) if dt else None
        if self.shown is not None:
            self.draw(dt)
        f = self.fire
        if self.n % 2 == 0 and self.valve:
            self.pub_valve.publish(String(data=json.dumps({"open": self.spraying(), "left": round(max(0.0, f.agent), 1)})))
        if self.n % 2 == 0:
            hot, bearing = fm.T0, 0.0
            if v and v[2] and v[0] < SEE and abs(v[1]) < VIEW:
                if f.q + f.steady > 0.3:
                    hot = 60 + 640 * (1 - math.exp(-f.q / 12)) + 12 * f.steady if f.q else 60 + 12 * f.steady
                elif f.out_at is not None:
                    hot = 40 + 160 * math.exp(-(f.t - f.out_at) / 25)
                bearing = v[1] + self.rng.normal(0, 0.03)
            self.pub_heat.publish(String(data=json.dumps({"hot": round(hot + self.rng.normal(0, 1.0), 1), "bearing": round(bearing, 3)})))
        if self.n % 10 == 0:
            self.pub_temp.publish(String(data=json.dumps(f.read())))
        if self.n % 5 == 0:
            s = fm.SITES[f.site][1:3] if f.site else (None, None)
            self.pub_state.publish(String(data=json.dumps({
                "on": f.on, "q": round(f.q, 1), "cook": f.steady, "site": f.site, "x": s[0], "y": s[1], "agent": round(max(0.0, f.agent), 1), "burned": round(f.burned),
                "relit": f.relit, "spray": self.spraying(), "ready": self.shown is not None, "age": round(f.age, 1)})))


def main():
    rclpy.init()
    node = FireSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
