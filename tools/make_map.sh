#!/usr/bin/env bash
# house 지도 자동 생성: map.launch.py(화면 없음)를 켜고 explore_map으로 돌아다닌 뒤 maps/house 로 저장
#   bash tools/make_map.sh            (약 10~20분)
#   bash tools/make_map.sh gui:=true  (Gazebo 화면을 보며)
HERE="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
mkdir -p "$HERE/home_robot/maps" "$HERE/logs"

setsid ros2 launch home_robot map.launch.py "$@" > "$HERE/logs/make_map_launch.log" 2>&1 &
LAUNCH=$!
trap 'kill -INT -$LAUNCH 2>/dev/null; sleep 3; kill -9 -$LAUNCH 2>/dev/null' EXIT
echo "시뮬레이션 시작 (기록: logs/make_map_launch.log)"
ros2 run home_robot explore_map --ros-args -p use_sim_time:=true \
  -p save_path:="$HERE/home_robot/maps/house"
ls -l "$HERE/home_robot/maps"
