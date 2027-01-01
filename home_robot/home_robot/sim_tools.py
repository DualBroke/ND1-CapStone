"""평가·실험용 시뮬레이터 도구 (로봇의 판단에는 쓰지 않는다)

  tools = SimTools(node)       # node는 다른 스레드에서 spin 중이어야 한다
  tools.spawn("box1", sim_models.box_sdf("box1"), x, y)
  tools.reset_robot(-2.0, -0.5, 0.0)   # 로봇을 제자리로 옮기고 AMCL, 코스트맵을 다시 맞춘다
  tools.truth                  # 정답 위치 (x, y, yaw, v, w)  /ground_truth
"""
import math
import time

from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Twist
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry

from .paths import robot_name

ROBOT = robot_name()                                   # Gazebo 안의 로봇 이름 (burger, go2, human)
ROBOT_Z = 0.275 if ROBOT == "go2" else 0.01            # 옮길 때의 몸 높이 [m]


def wait(future, timeout=10.0):
    end = time.time() + timeout
    while not future.done() and time.time() < end:
        time.sleep(0.01)
    return future.result() if future.done() else None


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SimTools:
    def __init__(self, node):
        self.node = node
        self.truth = None
        self.cli_spawn = node.create_client(SpawnEntity, "/spawn_entity")
        self.cli_delete = node.create_client(DeleteEntity, "/delete_entity")
        self.cli_state = node.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.cli_clear = [node.create_client(ClearEntireCostmap, f"/{c}/clear_entirely_{c}")
                          for c in ("global_costmap", "local_costmap")]
        self.pub_init = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_cmd = node.create_publisher(Twist, "/cmd_vel", 10)
        node.create_subscription(Odometry, "/ground_truth", self._on_truth, 10)

    def _on_truth(self, m):
        p, t = m.pose.pose, m.twist.twist
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation),
                      math.hypot(t.linear.x, t.linear.y), t.angular.z)

    def spawn(self, name, xml, x, y, z=0.0, yaw=0.0):
        self.cli_spawn.wait_for_service(timeout_sec=10.0)
        req = SpawnEntity.Request(name=name, xml=xml, reference_frame="world")
        req.initial_pose.position.x, req.initial_pose.position.y = float(x), float(y)
        req.initial_pose.position.z = float(z)
        req.initial_pose.orientation.z, req.initial_pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        r = wait(self.cli_spawn.call_async(req), 20.0)
        return bool(r and r.success)

    def delete(self, name):
        self.cli_delete.wait_for_service(timeout_sec=10.0)
        r = wait(self.cli_delete.call_async(DeleteEntity.Request(name=name)), 10.0)
        return bool(r and r.success)

    def teleport(self, name, x, y, yaw=0.0, z=0.01):
        self.cli_state.wait_for_service(timeout_sec=10.0)
        s = EntityState(name=name, reference_frame="world")
        s.pose = Pose()
        s.pose.position.x, s.pose.position.y, s.pose.position.z = float(x), float(y), float(z)
        s.pose.orientation.z, s.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        r = wait(self.cli_state.call_async(SetEntityState.Request(state=s)), 10.0)
        return bool(r and r.success)

    def respawn_robot(self, xml, x, y, yaw=0.0, name="burger"):
        """로봇을 지우고 조건이 다른 모델로 다시 만든다 (Nav2는 켜 둔 채로)."""
        self.stop_robot(0.3)
        self.delete(name)
        self.truth = None
        ok = self.spawn(name, xml, x, y, 0.01, yaw)
        end = time.time() + 10
        while self.truth is None and time.time() < end:
            time.sleep(0.05)
        return ok and self.truth is not None

    def set_initial(self, x, y, yaw=0.0):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.02
        m.pose.covariance[35] = 0.02
        self.pub_init.publish(m)

    def clear_costmaps(self):
        for c in self.cli_clear:
            if c.wait_for_service(timeout_sec=2.0):
                wait(c.call_async(ClearEntireCostmap.Request()), 5.0)

    def stop_robot(self, seconds=0.5):
        end = time.time() + seconds
        while time.time() < end:
            self.pub_cmd.publish(Twist())
            time.sleep(0.05)

    def reset_robot(self, x=-2.0, y=-0.5, yaw=0.0, name=ROBOT):
        """시나리오 사이 초기화: 정지 -> 순간이동 -> AMCL 초기 위치 -> 코스트맵 비우기."""
        self.stop_robot(0.5)
        ok = self.teleport(name, x, y, yaw, ROBOT_Z)
        self.stop_robot(0.5)
        for _ in range(3):                      # AMCL이 받을 때까지 몇 번 보낸다
            self.set_initial(x, y, yaw)
            time.sleep(0.5)
        self.clear_costmaps()
        time.sleep(1.0)
        return ok
