#!/usr/bin/env bash
# Go2 점검: 시뮬레이션 3벌을 동시에.  bash tools/run_go2.sh [move|kitchen|bedroom ...]   결과: logs/s번호/go2.txt
# 준비: ~/go2_ws 에 unitree-go2-ros2 가 빌드되어 있어야 한다 (docs/Runbook.md)
cd "$(dirname "$0")/.."
[ $# = 0 ] && set -- move kitchen bedroom
S=20; OUT=()
bash tools/ollama_start.sh
for name in "$@"; do
  S=$((S + 1)); mkdir -p logs/s$S; OUT+=(logs/s$S/go2.txt)
  SESSION=$S SIM_LAUNCH=go2.launch.py bash -c 'source ~/go2_ws/env.sh; source tools/sim_session.sh; echo "[]" > "$LOGS/alarms.json"
    sim_start assist:=true || exit 1; app_start robot:=go2; python3 tools/go2_check.py '"$name" > logs/s$S/go2.txt 2>&1 &
  sleep 1
done
wait
grep -ahE ": (성공|실패)$|준비 실패|Traceback|Error" "${OUT[@]}"
