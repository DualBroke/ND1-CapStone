"""지도 자동 탐색 (frontier 탐색): 아는 빈 곳과 모르는 곳의 경계로 가기를 되풀이한다.

map.launch.py(slam_toolbox + Nav2)가 켜진 상태에서 실행한다.
  ros2 run home_robot explore_map --ros-args -p save_path:=/경로/house
더 갈 경계가 없거나 제한 시간이 지나면 지도를 save_path로 저장하고 끝난다.
"""
import math
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy import ndimage
from tf2_ros import Buffer, TransformListener


class Explorer(Node):
    def __init__(self):
        super().__init__("explore_map")
        self.declare_parameter("max_minutes", 20.0)   # 전체 제한 시간
        self.declare_parameter("min_frontier", 8)     # 경계 묶음의 최소 칸 수
        self.declare_parameter("clearance", 0.25)     # 목표점과 벽 사이 최소 거리 [m]
        self.declare_parameter("goal_timeout", 60.0)  # 목표 하나의 제한 시간 [s]
        self.declare_parameter("save_path", "")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.grid = None
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.failed = []                              # 실패한 목표 (다시 고르지 않는다)

    def p(self, name):
        return self.get_parameter(name).value

    def on_map(self, msg):
        self.grid = msg

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            return np.array([t.transform.translation.x, t.transform.translation.y])
        except Exception:
            return None

    def pick_goal(self, robot):
        """경계 묶음마다 로봇에서 0.8 m 이상 떨어진 가장 가까운 칸을 고르고,
        그 칸에서 모르는 쪽으로 0.4 m 더 들어간 곳을 목표로 한다.
        (경계가 길게 휘어 있으면 묶음 가운데가 로봇 바로 옆이 되어 탐색이 멈췄다)"""
        m = self.grid
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        free, unknown, occ = g == 0, g < 0, g >= 50
        frontier = free & ndimage.binary_dilation(unknown, np.ones((3, 3)))
        room = ndimage.distance_transform_edt(~occ) * res     # 가장 가까운 벽까지 거리
        labels, n = ndimage.label(frontier, np.ones((3, 3)))
        best = None
        for k in range(1, n + 1):
            rows, cols = np.nonzero(labels == k)
            if len(rows) < self.p("min_frontier"):
                continue
            ok = room[rows, cols] >= self.p("clearance")
            xy = np.stack([ox + (cols[ok] + 0.5) * res, oy + (rows[ok] + 0.5) * res], 1)
            d = np.hypot(*(xy - robot).T)
            far = d >= 0.8
            far &= np.array([all(np.hypot(*(p - f)) >= 0.6 for f in self.failed) for p in xy], bool) \
                if len(xy) else far
            if not far.any():
                continue
            i = np.flatnonzero(far)[np.argmin(d[far])]
            edge, dist = xy[i], d[i]
            goal = edge + (edge - robot) / dist * 0.4             # 모르는 쪽으로 조금 더
            score = dist - 0.01 * len(rows)                       # 가깝고 큰 묶음 먼저
            if best is None or score < best[0]:
                best = (score, goal, len(rows), edge)
        return best

    def go(self, goal, robot):
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(goal[0]), float(goal[1])
        yaw = math.atan2(goal[1] - robot[1], goal[0] - robot[0])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fut = self.nav.send_goal_async(msg)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return False
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=self.p("goal_timeout"))
        if not res.done():
            handle.cancel_goal_async()
            rclpy.spin_once(self, timeout_sec=1.0)
            return False
        return res.result().status == 4                          # SUCCEEDED

    def save(self):
        path = self.p("save_path")
        if not path:
            return
        self.get_logger().info(f"지도 저장: {path}")
        subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", path,
                        "--ros-args", "-p", "use_sim_time:=true"], check=False)

    def run(self):
        self.get_logger().info("Nav2와 지도를 기다린다")
        self.nav.wait_for_server()
        while rclpy.ok() and (self.grid is None or self.robot_xy() is None):
            rclpy.spin_once(self, timeout_sec=0.5)
        start, empty = time.time(), 0
        while rclpy.ok() and time.time() - start < self.p("max_minutes") * 60:
            rclpy.spin_once(self, timeout_sec=0.5)
            robot = self.robot_xy()
            best = self.pick_goal(robot) if robot is not None else None
            if best is None:
                empty += 1
                if empty >= 30:          # 15초 동안 갈 곳이 없으면 끝 (지도는 2~5초마다 갱신된다)
                    break
                continue
            empty = 0
            _, goal, size, edge = best
            self.get_logger().info(f"목표 ({goal[0]:.2f}, {goal[1]:.2f}) 경계 {size}칸")
            if not self.go(goal, robot):
                self.failed.append(edge)
                self.get_logger().warn("  도착 실패, 다음 경계로")
            t = time.time()
            while time.time() - t < 2.0:                         # 지도가 갱신될 시간
                rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info(f"탐색 끝: {time.time() - start:.0f}초, 실패 {len(self.failed)}번")
        self.save()


def main():
    rclpy.init()
    node = Explorer()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
