#!/usr/bin/env bash
# 실험 E1~E4, E6: 조건마다 시뮬레이션 한 벌. 동시에 JOBS벌(기본 5).
#   bash tools/run_experiments.sh [E1 E2 ...]      REPS=10 조건별 반복, BASE=20 세션 번호 시작(두 번 동시에 켤 때 다르게)
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
JOBS=${JOBS:-5}; REPS=${REPS:-10}; T0=$(date +%s); S=${BASE:-20}
mkdir -p logs/experiments/runs
while IFS='|' read -r NAME SIMARGS APPARGS; do
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do sleep 0.5; done
  S=$((S + 1))
  SESSION=$S bash -c "source tools/sim_session.sh; sim_start $SIMARGS && app_start agent:=false $APPARGS && \
    python3 tools/experiments.py run $NAME $REPS" > logs/experiments/runs/$NAME.txt 2>&1 < /dev/null &
  sleep 1.5
done < <(python3 tools/experiments.py list "$@")
wait
echo "걸린 시간 $(( $(date +%s) - T0 ))초"
wc -l logs/experiments/runs/*.jsonl
