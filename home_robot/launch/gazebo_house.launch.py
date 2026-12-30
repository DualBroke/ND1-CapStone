"""Gazebo house 월드 + TurtleBot3 burger (다른 launch 파일이 불러 쓰는 공통 부분)

turtlebot3_house.launch.py와 같지만 화면(gzclient)을 켜고 끌 수 있다.
  gui:=false 이면 화면 없이 계산만 한다(빠르고 가볍다).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    os.environ.setdefault("TURTLEBOT3_MODEL", "burger")   # 아래 launch 파일들이 읽는다
    tb3 = get_package_share_directory("turtlebot3_gazebo")
    gz = get_package_share_directory("gazebo_ros")

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    return LaunchDescription([
        SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
        DeclareLaunchArgument("world", default_value=os.path.join(
            tb3, "worlds", "turtlebot3_house.world")),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo 화면"),
        DeclareLaunchArgument("x_pose", default_value="-2.0"),
        DeclareLaunchArgument("y_pose", default_value="-0.5"),

        include(os.path.join(gz, "launch", "gzserver.launch.py"),
                world=LaunchConfiguration("world")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz, "launch", "gzclient.launch.py")),
            condition=IfCondition(LaunchConfiguration("gui"))),
        include(os.path.join(tb3, "launch", "robot_state_publisher.launch.py"),
                use_sim_time="true"),
        # spawn_turtlebot3.launch.py는 30초만 기다리는데, 이 PC에서 house 월드의 gzserver는
        # 준비까지 약 31초 걸려 로봇 생성이 실패했다. 그래서 직접 생성하며 120초까지 기다린다.
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-entity", "burger", "-timeout", "120",
                        "-file", os.path.join(tb3, "models", "turtlebot3_burger", "model.sdf"),
                        "-x", LaunchConfiguration("x_pose"), "-y", LaunchConfiguration("y_pose"),
                        "-z", "0.01"]),
    ])
