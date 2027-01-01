"""집 월드 + Nav2 + Unitree Go2 (걷기 제어는 공개 패키지 unitree-go2-ros2의 CHAMP). 준비: ~/go2_ws 에서 env.sh 를 source 한 뒤 실행한다.

  ros2 launch home_robot go2.launch.py            # 화면 없이
  ros2 launch home_robot go2.launch.py gui:=true assist:=true      # 침대와 사람 모형
  ros2 launch home_robot go2.launch.py world:=home gui:=true       # 마당이 있는 집 (처음 한 번 bash tools/setup_home.sh)
  에이전트는 app.launch.py robot:=go2 로 켠다.
Go2 패키지의 launch와 다른 점
  - 월드는 우리 집(house), LiDAR는 270도 대신 360도(안내할 때 뒤의 사람을 봐야 한다), 정답 위치는 /ground_truth 30 Hz
"""
import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from home_robot import sim_models

GAZEBO_SHARE = "/usr/share/gazebo-11"
START = (-2.0, -2.0)       # burger의 자리(-2.0, -0.5)는 벽에서 0.3 m라 Go2에는 좁다
V, W = 0.25, 0.5           # 빠르기 [m/s, rad/s]. 걷기 제어의 한계는 0.3, 0.5


def urdf():
    """Go2 모델 사본: LiDAR는 360도 10 Hz로, 정답 위치는 우리가 쓰는 이름과 주기로 바꾼다."""
    text = subprocess.run(["xacro", os.path.join(share("go2_description"), "xacro/robot.xacro"), "lidar:=laser"],
                          capture_output=True, text=True, check=True).stdout
    for a, b in [("<min_angle>-2.356194</min_angle>", "<min_angle>-3.14159</min_angle>"),
                 ("<max_angle>2.356194</max_angle>", "<max_angle>3.14159</max_angle>"),
                 ("<samples>1081</samples>", "<samples>720</samples>"), ("<update_rate>40</update_rate>", "<update_rate>10</update_rate>"),
                 ("~/out:=scan<", "~/out:=scan_raw<"), ("odom:=odom/ground_truth", "odom:=ground_truth"), ("<update_rate>10.0</update_rate>", "<update_rate>30.0</update_rate>"),
                 ("<gaussian_noise>0.01</gaussian_noise>", "<gaussian_noise>0.0</gaussian_noise>")]:
        if a not in text:
            raise RuntimeError(f"Go2 모델이 바뀌어 고칠 곳을 찾지 못했다: {a}")
        text = text.replace(a, b)
    return sim_models.write("go2.urdf", text)


def gait(cfg):
    """걸음 설정 사본: 걸은 거리에 곱하는 값만 바꾼다. 원래 값 1.08로는 실제보다 12~20% 길게 나온다."""
    d = yaml.safe_load(open(cfg + "/gait/gait.yaml", encoding="utf-8"))
    d["/**"]["ros__parameters"]["gait"]["odom_scaler"] = 0.96
    return sim_models.write("go2_gait.yaml", yaml.safe_dump(d))


def nav2_params():
    """burger용 Nav2 설정에서 몸 크기, 속도, 시작 자리, 위치 추정의 믿음만 바꾼다."""
    d = yaml.safe_load(open(os.path.join(share("home_robot"), "config/nav2_burger.yaml"), encoding="utf-8"))
    d["amcl"]["ros__parameters"]["initial_pose"] = {"x": START[0], "y": START[1], "z": 0.0, "yaw": 0.0}
    # 걸음으로 잰 거리는 바퀴보다 부정확하다(5초 구간마다 실제의 0.94~1.15배). burger처럼 2%만 의심하면 위치가 0.3~0.8 m 어긋나 현관에서 막혔다.
    d["amcl"]["ros__parameters"].update({f"alpha{i}": 0.2 for i in range(1, 6)})
    d["controller_server"]["ros__parameters"]["general_goal_checker"]["yaw_goal_tolerance"] = 0.4     # 작은 각도는 걸음으로 맞추지 못해 제자리에서 꿈틀거린다
    for c in ("local_costmap", "global_costmap"):
        p = d[c][c]["ros__parameters"]
        del p["robot_radius"]
        p["footprint"] = "[[0.35, 0.17], [0.35, -0.17], [-0.35, -0.17], [-0.35, 0.17]]"
    d["controller_server"]["ros__parameters"]["FollowPath"].update(desired_linear_vel=V, rotate_to_heading_angular_vel=W)
    d["behavior_server"]["ros__parameters"].update(max_rotational_vel=W, min_rotational_vel=0.2)
    d["velocity_smoother"]["ros__parameters"].update(max_velocity=[V, 0.0, W], min_velocity=[-V, 0.0, -W])
    return sim_models.write("nav2_go2.yaml", yaml.safe_dump(d))


def generate_launch_description():
    os.environ.setdefault("TURTLEBOT3_MODEL", "burger")
    res = os.environ.get("GAZEBO_RESOURCE_PATH", "")
    if GAZEBO_SHARE not in res.split(os.pathsep):
        os.environ["GAZEBO_RESOURCE_PATH"] = os.pathsep.join(filter(None, [GAZEBO_SHARE, res]))
    os.environ.setdefault("GAZEBO_MODEL_DATABASE_URI", "")
    cfg, sim = os.path.join(share("go2_config"), "config"), {"use_sim_time": "true"}

    def include(pkg, path, cond=None, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(pkg), "launch", path)),
                                        launch_arguments=args.items(), condition=cond)

    def house(context):
        world, plan = sim_models.use_world(LaunchConfiguration("world").perform(context), "go2")
        return [include("gazebo_ros", "gzserver.launch.py", world=world,
                        params_file=os.path.join(share("champ_gazebo"), "config/gazebo.yaml")),     # /clock 200 Hz. 기본 10 Hz로는 걸음이 끊겨 제자리에서 비틀거린다
                include("nav2_bringup", "bringup_launch.py", map=plan, autostart="true", params_file=nav2_params(), **sim)]

    # 다리 제어기 두 개를 차례로 켠다. 응답이 유실되면 '이미 올라가 있다'며 실패하고, 관절 값이 없으면 걸은 거리가 0으로 남으므로 켜질 때까지 확인한다
    legs = ExecuteProcess(output="screen", cmd=["bash", "-c", """
for c in joint_group_effort_controller joint_states_controller; do
  for i in 1 2 3 4 5 6 7 8; do
    ros2 control load_controller --set-state active $c && break
    ros2 control list_controllers | grep $c | grep -v inactive | grep -q active && break
    ros2 control set_controller_state $c inactive; ros2 control set_controller_state $c active && break
    sleep 1
  done
done
ros2 control list_controllers"""])
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("assist", default_value="false", description="침대와 사람 모형"),
        DeclareLaunchArgument("world", default_value=os.environ.get("CAPSTONE_WORLD", "house"), description="집: house 또는 home(마당이 있는 집)"),
        AppendEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.dirname(share("go2_description"))),
        OpaqueFunction(function=house),
        include("gazebo_ros", "gzclient.launch.py", IfCondition(LaunchConfiguration("gui"))),
        include("champ_bringup", "bringup.launch.py", description_path=urdf(), joints_map_path=cfg + "/joints/joints.yaml",
                links_map_path=cfg + "/links/links.yaml", gait_config_path=gait(cfg), robot_name="go2", gazebo="true",
                rviz="false", joint_controller_topic="joint_group_effort_controller/joint_trajectory", hardware_connected="false",
                publish_foot_contacts="false", close_loop_odom="true", **sim),
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-entity", "go2", "-topic", "/robot_description", "-timeout", "120", "-x", str(START[0]),
                        "-y", str(START[1]), "-z", "0.275"]),
        Node(package="home_robot", executable="go2_body", output="screen"),
        Node(package="home_robot", executable="person_sim", output="screen", condition=IfCondition(LaunchConfiguration("assist"))),
        legs,
    ])
