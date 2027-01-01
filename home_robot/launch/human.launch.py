"""마당이 있는 집 + Nav2 + 사람형 로봇(팔, 머리 센서) + 사람 모형 + 온도 센서와 불.  에이전트는 app.launch.py 로 켠다.

  처음 한 번: bash tools/setup_home.sh, bash tools/setup_arm.sh
  ros2 launch home_robot human.launch.py gui:=true
  ros2 launch home_robot human.launch.py gui:=true camera:=true     # 상황판(monitor)에 로봇이 보는 화면도
"""
import json
import os

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from home_robot import arm_model, human_model, sim_models

GAZEBO_SHARE = "/usr/share/gazebo-11"
START = (-2.0, -1.5)       # 충전소
V, W = 0.30, 1.0           # 에이전트의 판단(pace.py)이 없을 때의 속도. 상황에 따라 safety_guard가 0.12~0.65 m/s로 바꾼다


def nav2_params():
    """burger 설정에서 몸 크기, 속도, 시작 자리를 바꾸고, 머리 센서가 본 것도 길을 막는 물건으로 넣는다."""
    d = yaml.safe_load(open(os.path.join(share("home_robot"), "config/nav2_burger.yaml"), encoding="utf-8"))
    d["amcl"]["ros__parameters"]["initial_pose"] = {"x": START[0], "y": START[1], "z": 0.0, "yaw": 0.0}
    # 사람 키만큼의 높이를 비워야 할 길로 본다. 로봇(1.55 m)은 지나가도 뒤따르는 사람은 부딪히는 물건이 있다
    tall = yaml.safe_load(open(os.path.join(share("home_robot"), "config/house.yaml"), encoding="utf-8"))["person"]["height"] + 0.12
    scan = {"topic": "/scan", "max_obstacle_height": 2.0, "clearing": True, "marking": True, "data_type": "LaserScan", "raytrace_max_range": 3.0,
            "raytrace_min_range": 0.0, "obstacle_max_range": 2.5, "obstacle_min_range": 0.0}
    head = {**scan, "topic": "/head_points", "data_type": "PointCloud2", "min_obstacle_height": 0.10, "max_obstacle_height": tall}
    layer = {"plugin": "nav2_costmap_2d::ObstacleLayer", "enabled": True}
    for c in ("local_costmap", "global_costmap"):
        p = d[c][c]["ros__parameters"]
        p["robot_radius"] = human_model.RADIUS + 0.02
        for k in ("voxel_layer", "obstacle_layer"):
            p.pop(k, None)
        # 층을 나눈다. 한 층에 두면 LiDAR가 밑으로 지나가며 머리 높이의 물건을 지운다
        p["scan_layer"] = {**layer, "observation_sources": "scan", "scan": scan}
        p["head_layer"] = {**layer, "observation_sources": "head", "head": head, "max_obstacle_height": 2.0}
        p["plugins"] = (["static_layer"] if c[0] == "g" else []) + ["scan_layer", "head_layer", "inflation_layer"]
    d["controller_server"]["ros__parameters"]["FollowPath"].update(desired_linear_vel=V, lookahead_dist=0.35, min_lookahead_dist=0.30, max_lookahead_dist=0.55, use_velocity_scaled_lookahead_dist=True, lookahead_time=1.0,      # 길게 보면 복도 모퉁이를 잘라 돌고, 빠를 때 짧게 보면 흔들린다
                                                                   rotate_to_heading_angular_vel=1.3, max_angular_accel=3.0)
    d["velocity_smoother"]["ros__parameters"].update(max_velocity=[V, 0.0, W], min_velocity=[-V, 0.0, -W], max_accel=[1.2, 0.0, 3.0], max_decel=[-1.8, 0.0, -3.5])
    return sim_models.write("nav2_human.yaml", yaml.safe_dump(json.loads(json.dumps(d))))      # 같은 값을 가리키는 표기(&, *)를 ROS가 읽지 못한다


def generate_launch_description():
    os.environ["TURTLEBOT3_MODEL"] = "burger"
    res = os.environ.get("GAZEBO_RESOURCE_PATH", "")
    if GAZEBO_SHARE not in res.split(os.pathsep):
        os.environ["GAZEBO_RESOURCE_PATH"] = os.pathsep.join(filter(None, [GAZEBO_SHARE, res]))
    os.environ.setdefault("GAZEBO_MODEL_DATABASE_URI", "")

    def include(pkg, path, cond=None, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(pkg), "launch", path)), launch_arguments=args.items(), condition=cond)

    def house(context):
        get = lambda k: LaunchConfiguration(k).perform(context)      # noqa: E731
        world, plan = sim_models.use_world(get("world"), "human")
        arm = arm_model.ready()
        if not arm:
            print("[주의] 로봇 팔 준비가 안 돼 팔 없이 켠다: bash tools/setup_arm.sh")
        there = yaml.safe_load(open(os.path.join(share("home_robot"), "config/house.yaml"), encoding="utf-8"))["furniture"]      # 작업대, 소화기 받침, 침대
        sim_models.sharpen_map(plan, (there[:2] if arm else []) + (there[2:] if get("assist") == "true" else []))
        body = sim_models.write("human.sdf", human_model.human_sdf(arm_model.MODEL if arm else None, camera=get("camera") == "true"))
        clock = sim_models.write("gazebo.yaml", "gazebo:\n  ros__parameters:\n    publish_rate: 100.0\n")
        x, y, z = human_model.HEAD
        return [
            include("gazebo_ros", "gzserver.launch.py", world=world, params_file=clock,
                    extra_gazebo_args="--ros-args --log-level arm_joints:=warn --ros-args --log-level gazebo.gazebo_ros_state:=fatal"),
            include("nav2_bringup", "bringup_launch.py", map=plan, use_sim_time="true", autostart="true", params_file=os.environ.get("CAPSTONE_NAV2") or nav2_params()),
            include("turtlebot3_gazebo", "robot_state_publisher.launch.py", use_sim_time="true"),        # LiDAR와 바퀴의 자리가 burger와 같은 이름을 쓴다
            Node(package="tf2_ros", executable="static_transform_publisher",
                 arguments=["--x", str(x), "--y", str(y), "--z", str(z - 0.01), "--frame-id", "base_link", "--child-frame-id", "head_link"]),
            Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
                 arguments=["-entity", "human", "-timeout", "120", "-file", body, "-x", str(START[0]), "-y", str(START[1]), "-z", "0.01"]),
        ] + ([Node(package="home_robot", executable="arm_body", output="screen")] if arm else [])

    def when(name):
        return IfCondition(LaunchConfiguration(name))

    return LaunchDescription([
        SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo 화면"),
        DeclareLaunchArgument("world", default_value=os.environ.get("CAPSTONE_WORLD", "home"), description="집: home 또는 house"),
        DeclareLaunchArgument("camera", default_value="false", description="로봇이 보는 화면 /head/face/image_raw"),
        DeclareLaunchArgument("assist", default_value="true", description="침대와 사람 모형"),
        DeclareLaunchArgument("fire", default_value="true", description="온도 센서와 불 (불은 /sim/fire 로 시킬 때만 난다)"),
        OpaqueFunction(function=house),
        include("gazebo_ros", "gzclient.launch.py", when("gui")),
        Node(package="home_robot", executable="person_sim", output="screen", condition=when("assist")),
        Node(package="home_robot", executable="fire_sim", output="screen", condition=when("fire")),
    ])
