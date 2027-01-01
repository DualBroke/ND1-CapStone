#!/usr/bin/env bash
# 마당이 있는 집(world:=home) 준비 (선택, sudo 없이, 약 180 MB).  bash tools/setup_home.sh
#   가구 모델: github.com/aws-robotics/aws-robomaker-small-house-world (MIT-0), 시험한 시점(ff9631c)으로 고정
#   집의 구조, 무늬, 지도는 저장소에 들어 있다 (tools/make_home.py가 만든 것)
set -e
D="$HOME/.cache/aws_small_house"
C=ff9631ca6d1db9c1ba656498151464b5ab74aafe
if [ ! -f "$D/models/aws_robomaker_residential_Sofa_01/model.sdf" ]; then
  mkdir -p "$D"
  [ -d "$D/.git" ] || git init -q "$D"
  git -C "$D" remote get-url origin >/dev/null 2>&1 || git -C "$D" remote add origin https://github.com/aws-robotics/aws-robomaker-small-house-world.git
  git -C "$D" fetch -q --depth 1 origin $C
  git -C "$D" checkout -q -f $C
fi
echo "가구 모델 $(ls "$D/models" | wc -l)개 준비됨: $D"
echo "실행: ros2 launch home_robot sim.launch.py world:=home gui:=true"
