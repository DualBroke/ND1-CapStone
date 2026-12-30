"""house 지도 만들기: Gazebo + slam_toolbox + Nav2(경로 계획만) [+ 자동 탐색]

  ros2 launch home_robot map.launch.py gui:=true          # 화면 보며 직접(teleop) 운전
  bash tools/make_map.sh                                  # 자동 탐색 후 maps/house 로 저장
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    me = get_package_share_directory("home_robot")
    nav2 = get_package_share_directory("nav2_bringup")
    slam = get_package_share_directory("slam_toolbox")

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        include(os.path.join(me, "launch", "gazebo_house.launch.py"),
                gui=LaunchConfiguration("gui")),
        include(os.path.join(slam, "launch", "online_async_launch.py"),
                use_sim_time="true",
                slam_params_file=os.path.join(me, "config", "slam_house.yaml")),
        include(os.path.join(nav2, "launch", "navigation_launch.py"),
                use_sim_time="true", autostart="true",
                params_file=os.path.join(me, "config", "nav2_burger.yaml")),
    ])
