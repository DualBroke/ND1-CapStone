#!/usr/bin/env bash
# 시뮬레이션 켜고 끄기 공통 함수. 다른 스크립트에서 source 해서 쓴다.
#   source tools/sim_session.sh
#   sim_start mu:=0.1        # Gazebo + Nav2 (화면 없이), 준비될 때까지 기다림
#   app_start                # safety_guard + reporter + agent
#   ...                      # 점검. 스크립트가 끝나면 trap으로 자기가 켠 것만 끈다
#
# 동시에 여러 벌 돌리기: SESSION=1, 2, 3 ... 을 다르게 준다.
#   ROS 도메인(30+SESSION), Gazebo 포트(11345+SESSION), 기록 폴더(logs/s번호)가 나뉘어 서로 섞이지 않는다.
#   SESSION을 안 주면 0번: 도메인 30, 포트 11345, logs/
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/capstone_ws/install/setup.bash
SESSION=${SESSION:-0}
if [ "$SESSION" = 0 ]; then
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
  LOGS="$HERE/logs"
else
  export ROS_DOMAIN_ID=$((30 + SESSION))
  LOGS="$HERE/logs/s$SESSION"
fi
GZ_PORT=$((11345 + SESSION))
export GAZEBO_MASTER_URI="http://127.0.0.1:$GZ_PORT"
export HOME_ROBOT_SIM_CACHE="$HOME/.cache/home_robot_sim/s$SESSION"
export CAPSTONE_LOG_DIR="$LOGS"
export PYTHONUNBUFFERED=1
export CAPSTONE_MUTE=${CAPSTONE_MUTE:-1}      # 자동 시험은 스피커로 소리를 내지 않는다
mkdir -p "$LOGS"
SIM=""; APP=""

# 자기가 켠 프로세스 그룹만 끈다 (이름으로 끄면 다른 실습의 Gazebo까지 꺼진다)
stop_group() {
  [ -z "$1" ] && return
  kill -INT -"$1" 2>/dev/null
  for i in $(seq 1 25); do kill -0 -"$1" 2>/dev/null || return; sleep 0.2; done
  kill -9 -"$1" 2>/dev/null
}
app_stop() { stop_group "$APP"; APP=""; }
sim_stop() { app_stop; stop_group "$SIM"; SIM=""; }
trap sim_stop EXIT

llm_start() {
  bash "$HERE/tools/ollama_start.sh"
  curl -s http://127.0.0.1:11434/api/generate -d "{\"model\":\"${CAPSTONE_MODEL:-qwen3.5:4b}\",\"prompt\":\"hi\",\"stream\":false,\"think\":false,\"keep_alive\":\"60m\",\"options\":{\"num_ctx\":8192,\"num_predict\":1}}" >/dev/null
}

sim_start() {
  if (exec 3<>/dev/tcp/127.0.0.1/$GZ_PORT) 2>/dev/null; then
    echo "포트 $GZ_PORT 에 이미 Gazebo가 켜져 있다. 그것을 끄거나 SESSION을 다르게 준다."; return 1
  fi
  setsid ros2 launch home_robot "${SIM_LAUNCH:-sim.launch.py}" "$@" > "$LOGS/sim_launch.log" 2>&1 &
  SIM=$!
  for i in $(seq 1 120); do
    if grep -q "Managed nodes are active" "$LOGS/sim_launch.log" 2>/dev/null && \
       [ "$(grep -c "Managed nodes are active" "$LOGS/sim_launch.log")" -ge 2 ] && \
       timeout 4 ros2 topic echo --once /amcl_pose >/dev/null 2>&1; then
      echo "[세션 $SESSION] 시뮬레이션 준비됨  조건: ${*:-기본}"; return 0
    fi
    if grep -aq "component_container.*process has died" "$LOGS/sim_launch.log"; then break; fi
    sleep 1
  done
  echo "[세션 $SESSION] 준비 실패: $LOGS/sim_launch.log 확인"; return 1
}

app_start() {
  setsid ros2 launch home_robot app.launch.py "$@" > "$LOGS/app_launch.log" 2>&1 &
  APP=$!
  for i in $(seq 1 60); do
    grep -q "안전 감시 시작" "$LOGS/app_launch.log" 2>/dev/null && break; sleep 0.25
  done
  sleep 2
}
