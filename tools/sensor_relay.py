"""센서 중계 노드: /scan -> /scan_check, /imu -> /imu_check, /odom -> /odom_check

안전 감시를 scan_topic:=/scan_check imu_topic:=/imu_check odom_topic:=/odom_check 로 켜면
이 노드가 중간에서 센서를 끊거나(센서 끊김 점검, 설계안 6.2) 늦출 수 있다(E6 시스템 지연).
Nav2와 AMCL은 원래 토픽을 그대로 쓰므로 영향이 없다. 안전 감시만 시험 대상이 된다.

  relay = Relay(); relay.cut("scan", 2.0); relay.delay["scan"] = 0.3
"""
import collections
import time

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

TOPICS = {"scan": LaserScan, "imu": Imu, "odom": Odometry}


class Relay(Node):
    def __init__(self):
        super().__init__("sensor_relay")
        self.cut_until = {k: 0.0 for k in TOPICS}
        self.delay = {k: 0.0 for k in TOPICS}
        self.queue = {k: collections.deque() for k in TOPICS}
        self.pub = {}
        for name, typ in TOPICS.items():
            qos = 20 if name == "odom" else qos_profile_sensor_data
            self.pub[name] = self.create_publisher(typ, f"/{name}_check", qos)
            self.create_subscription(typ, f"/{name}", lambda m, n=name: self.on_msg(n, m), qos)
        self.create_timer(0.002, self.flush)

    def cut(self, name, seconds):
        self.cut_until[name] = time.time() + seconds

    def on_msg(self, name, msg):
        now = time.time()
        if now < self.cut_until[name]:
            return
        if self.delay[name] > 0:
            self.queue[name].append((now + self.delay[name], msg))
        else:
            self.pub[name].publish(msg)

    def flush(self):
        now = time.time()
        for name, q in self.queue.items():
            while q and q[0][0] <= now:
                self.pub[name].publish(q.popleft()[1])
