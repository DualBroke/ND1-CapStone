"""캡스톤 노드: safety_guard + agent  (sim.launch.py를 먼저 켠다)

  ros2 launch home_robot app.launch.py
  명령 입력은 다른 터미널에서:  ros2 run home_robot command_input
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    sim = {"use_sim_time": True}
    return LaunchDescription([
        Node(package="home_robot", executable="safety_guard", output="screen", parameters=[sim]),
        Node(package="home_robot", executable="agent_node", output="screen", parameters=[sim]),
    ])
