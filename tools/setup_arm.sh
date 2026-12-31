#!/usr/bin/env bash
# 주방 로봇 팔 준비 (선택, sudo 없이, 약 100 MB).  bash tools/setup_arm.sh
#   1) 물리 계산 프로그램 MuJoCo 를 ~/.local/home_robot_arm 에 따로 설치 (ROS2의 파이썬 패키지는 그대로 둔다)
#   2) Franka Panda 모델(mujoco_menagerie, Apache-2.0)을 ~/.cache/panda_model 에 내려받기. 이후에는 인터넷이 필요 없다
set -e -o pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
T="$HOME/.local/home_robot_arm"
M="$HOME/.cache/panda_model"
URL=https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/71f066ad0be9cd271f7ed58c030243ef157af9f4/franka_emika_panda

echo "[1/3] MuJoCo -> $T"
[ -d "$T/mujoco" ] || pip3 install -q --no-deps --target "$T" mujoco==3.2.7 absl-py==2.1.0 etils==1.7.0 glfw==2.8.0 PyOpenGL==3.1.9 \
  importlib_resources==6.5.2 zipp==3.21.0 typing_extensions==4.12.2 fsspec==2025.2.0

echo "[2/3] Panda 모델 -> $M"
if [ ! -f "$M/.done" ]; then
  mkdir -p "$M/assets" && cd "$M"
  curl -fsSLO "$URL/panda.xml"
  curl -fsSLO "$URL/LICENSE"
  cd assets
  grep -oE 'file="[^"]+"' ../panda.xml | cut -d'"' -f2 | sort -u | sed "s|.*|url = $URL/assets/&\noutput = &|" | curl -fsSL --parallel --parallel-max 8 -K -
  touch "$M/.done"
fi

echo "[3/3] 시험: 로봇이 조금씩 다르게 섰을 때 30번 싣기"
cd "$HERE/home_robot" && python3 -m home_robot.arm_model
echo "완료. 시뮬레이션에 팔 켜기: ros2 launch home_robot sim.launch.py gui:=true arm:=true"
