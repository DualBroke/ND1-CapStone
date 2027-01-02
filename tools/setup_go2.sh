#!/usr/bin/env bash
# 로봇개 Unitree Go2 준비 (선택, sudo 없이, 약 200 MB).  bash tools/setup_go2.sh
#   작업공간 ~/go2_ws 를 따로 만든다. ~/capstone_ws 와 ROS2 설치는 건드리지 않는다
#   1) 모델과 걷기 제어(CHAMP): github.com/architjain19/unitree-go2-ros2 를 시험한 시점(5f69a9f)으로 고정
#   2) 모자란 ROS2 패키지는 .deb 를 내려받아 작업공간 안에만 푼다
set -e -o pipefail
W="${GO2_WS:-$HOME/go2_ws}"
R=opt/ros/humble
source /opt/ros/humble/setup.bash
MISS=""
for p in gazebo_ros2_control effort_controllers joint_trajectory_controller controller_manager xacro nav2_bringup gazebo_ros; do
  [ -d "/$R/share/$p" ] || MISS="$MISS ros-humble-${p//_/-}"
done
[ -z "$MISS" ] || { echo "먼저 설치하세요: sudo apt install -y$MISS"; exit 1; }

echo "[1/4] 소스 -> $W/src"
S="$W/src/unitree-go2-ros2"
mkdir -p "$W/src" "$W/debs"
if [ ! -d "$S/.git" ]; then
  git init -q "$S"
  git -C "$S" remote add origin https://github.com/architjain19/unitree-go2-ros2.git
fi
git -C "$S" cat-file -e 5f69a9f7e0c64a32252cf1c7e546d78eed3c046f 2>/dev/null || git -C "$S" fetch -q --depth 1 origin 5f69a9f7e0c64a32252cf1c7e546d78eed3c046f
[ -d "$S/champ" ] || git -C "$S" checkout -q 5f69a9f7e0c64a32252cf1c7e546d78eed3c046f

echo "[2/4] 모자란 ROS2 패키지 -> $W/local"
cd "$W/debs"
ls ros-humble-robot-localization_*.deb >/dev/null 2>&1 || apt-get download ros-humble-robot-localization ros-humble-geographic-msgs \
  ros-humble-velodyne-description ros-humble-velodyne-gazebo-plugins libgeographic19
for d in *.deb; do dpkg -x "$d" "$W/local"; done
L="$W/local"
{ grep -rlI "/$R" "$L/$R/share" --include=*.sh --include=*.dsv --include=*.pc || true; } | { xargs -r grep -L "$L" || true; } | xargs -r sed -i "s#/$R#$L/$R#g"

cat > "$W/env.sh" <<X
# Go2를 켤 터미널에서만 source 한다. 그다음 ~/capstone_ws/install/setup.bash
source /$R/setup.bash; source ~/turtlebot3_ws/install/setup.bash
export AMENT_PREFIX_PATH=$L/$R:\$AMENT_PREFIX_PATH CMAKE_PREFIX_PATH=$L/$R:\$CMAKE_PREFIX_PATH
export LD_LIBRARY_PATH=$L/$R/lib:$L/usr/lib/x86_64-linux-gnu:\$LD_LIBRARY_PATH PYTHONPATH=$L/$R/local/lib/python3.10/dist-packages:\$PYTHONPATH
export GAZEBO_PLUGIN_PATH=$L/$R/lib:\$GAZEBO_PLUGIN_PATH
[ -f $W/install/local_setup.bash ] && source $W/install/local_setup.bash
X

echo "[3/4] 빌드 (기록: $W/build.log)"
cd "$W"
source env.sh || true
MAKEFLAGS=-j4 colcon build --base-paths src --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release > build.log 2>&1 \
  || { grep -aE "Failed|error:|CMake Error" build.log | head; exit 1; }
grep -a "packages finished" build.log

echo "[4/4] 확인"
source env.sh
for p in go2_description go2_config champ_bringup champ_gazebo robot_localization; do echo "  $p: $(ros2 pkg prefix "$p")"; done
echo "완료. 켜는 방법은 home_robot/launch/go2.launch.py 맨 위"
