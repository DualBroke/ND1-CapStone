"""Go2의 몸에 맞춘 센서 손질 두 가지

1) LiDAR에서 자기 몸에 맞은 점을 지운다: /scan_raw -> /scan

걸을 때 뒤쪽 빔이 흔들리는 자기 다리에 맞아(스캔마다 약 25점, 2026-12-31 측정) 길 찾기가 몸 안에 장애물이 있다고 여겼다.
몸 상자(앞뒤 0.40 m, 좌우 0.22 m) 안의 점을 '닿은 것 없음'(inf)으로 바꾼다.

2) 땅을 딛은 발을 관절 각도로 알아낸다: /joint_states -> /foot_contacts (걸은 거리를 재는 데 쓴다)
Gazebo의 접촉 신호를 쓰면 걷는 도중 신호가 굳어, 잘 걷는데도 걸은 거리가 멈추고 막힘으로 정지했다.
Go2는 대각선 두 발씩 번갈아 딛는다. 대각선 두 발의 평균 높이를 비교하면 몸이 기울어도 어느 쪽이 땅에 있는지 알 수 있다.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import qos_profile_sensor_data
from champ_msgs.msg import ContactsStamped
from sensor_msgs.msg import JointState, LaserScan

LASER_X = 0.225             # 몸 가운데에서 LiDAR까지 [m] (go2_description laser.xacro)
HALF = (0.40, 0.22)
HIP, THIGH = 0.0955, 0.213  # 엉덩이 옆 길이, 허벅지(정강이도 같음) [m]
LEGS = ("lf", "rf", "lh", "rh")
STAND = 0.002               # 대각선 두 쌍의 높이 차가 이보다 작으면 네 발로 서 있는 것 [m]
EVERY = 10                  # 관절 값은 1초에 1000번 온다. 10번에 한 번만 계산한다


def foot_z(side, hip, upper, lower):
    """몸 좌표에서 발의 높이 [m]. side: 왼쪽 1, 오른쪽 -1"""
    down = -THIGH * (math.cos(upper) + math.cos(upper + lower))
    return side * HIP * math.sin(hip) + down * math.cos(hip)


def contacts(q):
    """관절 각도 {이름: rad} -> 딛고 있는 발 [왼앞, 오른앞, 왼뒤, 오른뒤]"""
    z = [foot_z(1 if g[0] == "l" else -1, *(q[f"{g}_{j}_joint"] for j in ("hip", "upper_leg", "lower_leg"))) for g in LEGS]
    d = (z[0] + z[3] - z[1] - z[2]) / 2
    a, b = d < STAND, d > -STAND
    return [a, b, b, a]


class Go2Body(Node):
    def __init__(self):
        super().__init__("go2_body")
        self.pub = self.create_publisher(LaserScan, "/scan", 10)
        self.create_subscription(LaserScan, "/scan_raw", self.on_scan, qos_profile_sensor_data)
        self.pub_feet = self.create_publisher(ContactsStamped, "/foot_contacts", 10)
        self.count = 0
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10, raw=True)

    def on_scan(self, m):
        for i, r in enumerate(m.ranges):
            if r < 0.7:
                a = m.angle_min + i * m.angle_increment
                if abs(LASER_X + r * math.cos(a)) < HALF[0] and abs(r * math.sin(a)) < HALF[1]:
                    m.ranges[i] = math.inf
        self.pub.publish(m)

    def on_joints(self, raw):
        self.count += 1
        if self.count % EVERY:
            return
        m = deserialize_message(raw, JointState)
        out = ContactsStamped(contacts=contacts(dict(zip(m.name, m.position))))
        out.header.stamp = m.header.stamp
        self.pub_feet.publish(out)


def main():
    rclpy.init()
    node = Go2Body()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
