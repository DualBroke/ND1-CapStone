"""시뮬레이션 실행: Gazebo house + Nav2(AMCL, 저장한 지도)

  ros2 launch home_robot sim.launch.py                  # 화면 없이
  ros2 launch home_robot sim.launch.py gui:=true rviz:=true
  ros2 launch home_robot sim.launch.py mu:=0.1          # 실험 조건 (gazebo_house.launch.py 참고)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SIM_ARGS = ["gui", "mu", "scan_sd", "gyro_sd", "gyro_bias", "x_pose", "y_pose"]


def generate_launch_description():
    me = get_package_share_directory("home_robot")
    nav2 = get_package_share_directory("nav2_bringup")

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo 화면"),
        DeclareLaunchArgument("rviz", default_value="false", description="RViz 화면"),
        DeclareLaunchArgument("map", default_value=os.path.join(me, "maps", "house.yaml")),
        *[DeclareLaunchArgument(a, default_value="") for a in ["mu", "scan_sd", "gyro_sd", "gyro_bias"]],
        DeclareLaunchArgument("x_pose", default_value="-2.0"),
        DeclareLaunchArgument("y_pose", default_value="-0.5"),
        include(os.path.join(me, "launch", "gazebo_house.launch.py"),
                **{a: LaunchConfiguration(a) for a in SIM_ARGS}),
        include(os.path.join(nav2, "launch", "bringup_launch.py"),
                map=LaunchConfiguration("map"), use_sim_time="true", autostart="true",
                params_file=os.environ.get("CAPSTONE_NAV2", os.path.join(me, "config", "nav2_burger.yaml"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "rviz_launch.py")),
            condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
