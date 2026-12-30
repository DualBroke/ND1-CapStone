"""캡스톤 노드: safety_guard + reporter + agent  (sim.launch.py를 먼저 켠다)

  ros2 launch home_robot app.launch.py
  명령 입력은 다른 터미널에서:  ros2 run home_robot command_input
  안전 점검용: scan_topic:=/scan_check imu_topic:=/imu_check (tools/sensor_relay.py가 중계)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    me = get_package_share_directory("home_robot")
    sim = {"use_sim_time": True}
    topics = {k: LaunchConfiguration(k) for k in ("scan_topic", "imu_topic", "odom_topic")}
    return LaunchDescription([
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("imu_topic", default_value="/imu"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("agent", default_value="true", description="에이전트 노드도 켤지"),
        Node(package="home_robot", executable="safety_guard", output="screen",
             parameters=[os.path.join(me, "config", "safety.yaml"), sim, topics]),
        Node(package="home_robot", executable="reporter", output="screen", parameters=[sim]),
        Node(package="home_robot", executable="agent_node", output="screen", parameters=[sim],
             condition=IfCondition(LaunchConfiguration("agent"))),
    ])
