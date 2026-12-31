"""Gazebo house 월드 + TurtleBot3 burger (다른 launch 파일이 불러 쓰는 공통 부분)

turtlebot3_house.launch.py와 같지만 다음이 다르다 (home_robot/sim_models.py).
  - gui:=false 이면 화면 없이 계산만 한다(빠르고 가볍다).
  - 로봇은 burger 사본: 오도메트리는 바퀴 엔코더, 정답 위치 /ground_truth (평가 전용)
  - 월드 사본에 /gazebo/set_entity_state (시나리오마다 로봇을 제자리로 옮긴다)
  - 실험 조건: mu:=0.1 scan_sd:=0.05 gyro_sd:=2e-3 gyro_bias:=0.005 (빈 값 = 원본 그대로)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from home_robot import sim_models

GAZEBO_SHARE = "/usr/share/gazebo-11"

def number(context, name):
    v = LaunchConfiguration(name).perform(context).strip()
    return float(v) if v else None


def spawn(context):
    sdf = sim_models.robot_sdf(mu=number(context, "mu"), scan_sd=number(context, "scan_sd"),
                               gyro_sd=number(context, "gyro_sd"),
                               gyro_bias=number(context, "gyro_bias"),
                               tray=LaunchConfiguration("arm").perform(context).lower() == "true")
    path = sim_models.write("burger.sdf", sdf)
    # spawn_turtlebot3.launch.py는 30초만 기다리는데, 이 PC에서 house 월드의 gzserver는
    # 준비까지 약 31초 걸려 로봇 생성이 실패했다. 그래서 직접 생성하며 120초까지 기다린다.
    return [Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
                 arguments=["-entity", "burger", "-timeout", "120", "-file", path,
                            "-x", LaunchConfiguration("x_pose"), "-y", LaunchConfiguration("y_pose"),
                            "-z", "0.01"])]


def generate_launch_description():
    os.environ.setdefault("TURTLEBOT3_MODEL", "burger")   # 아래 launch 파일들이 읽는다
    # gazebo_ros의 launch는 Gazebo 기본 자료 경로를 빼먹어 화면(gzclient)이 셰이더를 못 찾고 바로 꺼진다
    res = os.environ.get("GAZEBO_RESOURCE_PATH", "")
    if GAZEBO_SHARE not in res.split(os.pathsep):
        os.environ["GAZEBO_RESOURCE_PATH"] = os.pathsep.join(filter(None, [GAZEBO_SHARE, res]))
    os.environ.setdefault("GAZEBO_MODEL_DATABASE_URI", "")  # 인터넷에서 모델 목록을 받느라 멈추지 않게
    tb3 = get_package_share_directory("turtlebot3_gazebo")
    gz = get_package_share_directory("gazebo_ros")
    world = sim_models.write("house.world", sim_models.world_sdf())

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    return LaunchDescription([
        SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
        DeclareLaunchArgument("world", default_value=world),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo 화면"),
        DeclareLaunchArgument("x_pose", default_value="-2.0"),
        DeclareLaunchArgument("y_pose", default_value="-0.5"),
        DeclareLaunchArgument("arm", default_value="false", description="로봇 위에 쟁반"),
        DeclareLaunchArgument("mu", default_value="", description="바퀴 마찰 (빈 값 = 100000)"),
        DeclareLaunchArgument("scan_sd", default_value="", description="LiDAR 노이즈 [m]"),
        DeclareLaunchArgument("gyro_sd", default_value="", description="자이로 노이즈 [rad/s]"),
        DeclareLaunchArgument("gyro_bias", default_value="", description="자이로 편향 [rad/s]"),

        include(os.path.join(gz, "launch", "gzserver.launch.py"),
                world=LaunchConfiguration("world")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz, "launch", "gzclient.launch.py")),
            condition=IfCondition(LaunchConfiguration("gui"))),
        include(os.path.join(tb3, "launch", "robot_state_publisher.launch.py"),
                use_sim_time="true"),
        OpaqueFunction(function=spawn),
    ])
