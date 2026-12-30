#!/usr/bin/env bash
# 1단계 점검을 한 번에: 시뮬레이션 + 캡스톤 노드를 화면 없이 켜고 S1, S2를 확인한 뒤 모두 끈다.
#   bash tools/run_stage1.sh
HERE="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
mkdir -p "$HERE/logs"

bash "$HERE/tools/ollama_start.sh"
echo "LLM 예열 (모델을 GPU에 올린다)"
curl -s http://127.0.0.1:11434/api/generate -d '{"model":"qwen3.5:4b","prompt":"hi","stream":false,"think":false,"keep_alive":"30m","options":{"num_ctx":8192,"num_predict":1}}' >/dev/null

setsid ros2 launch home_robot sim.launch.py > "$HERE/logs/sim_launch.log" 2>&1 &
SIM=$!
APP=""
cleanup() {
  [ -n "$APP" ] && kill -INT -$APP 2>/dev/null
  kill -INT -$SIM 2>/dev/null; sleep 5
  [ -n "$APP" ] && kill -9 -$APP 2>/dev/null
  kill -9 -$SIM 2>/dev/null
}
trap cleanup EXIT

echo "Nav2 준비를 기다린다 (Gazebo 약 30초 + Nav2)"
for i in $(seq 1 180); do
  if ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$" && \
     timeout 3 ros2 topic echo --once /amcl_pose >/dev/null 2>&1; then
    echo "  준비됨 (${i}번째 확인)"; break
  fi
  sleep 2
done
setsid ros2 launch home_robot app.launch.py > "$HERE/logs/app_launch.log" 2>&1 &
APP=$!
sleep 5
python3 "$HERE/tools/stage1_check.py"
RESULT=$?
echo "점검 종료 코드: $RESULT  (기록: logs/sim_launch.log, logs/app_launch.log, logs/run.jsonl)"
exit $RESULT
