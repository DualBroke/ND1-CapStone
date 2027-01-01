"""시뮬레이션 실행: Gazebo house + Nav2(AMCL, 저장한 지도)

  ros2 launch home_robot sim.launch.py                  # 화면 없이
  ros2 launch home_robot sim.launch.py gui:=true rviz:=true
  ros2 launch home_robot sim.launch.py world:=home gui:=true      # 마당이 있는 집 (처음 한 번 bash tools/setup_home.sh)
  ros2 launch home_robot sim.launch.py mu:=0.1          # 실험 조건 (gazebo_house.launch.py 참고)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from home_robot import sim_models

SIM_ARGS = ["gui", "mu", "scan_sd", "gyro_sd", "gyro_bias", "x_pose", "y_pose", "arm"]


def generate_launch_description():
    me = get_package_share_directory("home_robot")
    nav2 = get_package_share_directory("nav2_bringup")

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    def house(context):
        world, plan = sim_models.use_world(LaunchConfiguration("world").perform(context))
        return [include(os.path.join(me, "launch", "gazebo_house.launch.py"), world=world,
                        **{a: LaunchConfiguration(a) for a in SIM_ARGS}),
                include(os.path.join(nav2, "launch", "bringup_launch.py"),
                        map=LaunchConfiguration("map").perform(context) or plan, use_sim_time="true", autostart="true",
                        params_file=os.environ.get("CAPSTONE_NAV2", os.path.join(me, "config", "nav2_burger.yaml")))]

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.environ.get("CAPSTONE_WORLD", "house"), description="집: house 또는 home(마당이 있는 집)"),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo 화면"),
        DeclareLaunchArgument("rviz", default_value="false", description="RViz 화면"),
        DeclareLaunchArgument("assist", default_value="false", description="침대와 사람 모형 (깨우기·안내 시연)"),
        DeclareLaunchArgument("arm", default_value="false", description="주방 작업대의 로봇 팔 (물건 배달). 준비: tools/setup_arm.sh"),
        DeclareLaunchArgument("arm_show", default_value=LaunchConfiguration("gui"), description="팔 모양 그리기"),
        DeclareLaunchArgument("map", default_value="", description="지도 (빈 값 = 고른 집의 지도)"),
        *[DeclareLaunchArgument(a, default_value="") for a in ["mu", "scan_sd", "gyro_sd", "gyro_bias"]],
        DeclareLaunchArgument("x_pose", default_value="-2.0"),
        DeclareLaunchArgument("y_pose", default_value="-0.5"),
        OpaqueFunction(function=house),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "rviz_launch.py")),
            condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="home_robot", executable="person_sim", output="screen",
             condition=IfCondition(LaunchConfiguration("assist"))),
        Node(package="home_robot", executable="arm_station", output="screen",
             parameters=[{"show": ParameterValue(LaunchConfiguration("arm_show"), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration("arm"))),
    ])
