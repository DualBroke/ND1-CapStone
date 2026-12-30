#!/usr/bin/env bash
# 30개 시나리오 평가: 시뮬레이션 5벌에 6문제씩 나눠 푼다.   bash tools/run_eval.sh 100
cd "$(dirname "$0")/.."
SEED=${1:-100}; K=${JOBS:-5}; B=${BASE:-0};   # BASE: 세션 번호 시작 (점검과 동시에 돌릴 때 10)
T0=$(date +%s)
source tools/sim_session.sh; trap - EXIT; llm_start
for i in $(seq 0 $((K - 1))); do
  S=$((B + i + 1))
  mkdir -p logs/s$S; rm -f logs/s$S/eval_$SEED.jsonl
  SESSION=$S bash -c "source tools/sim_session.sh; sim_start && app_start && python3 tools/eval_scenarios.py run $SEED $i/$K" \
    > logs/s$S/eval_$SEED.txt 2>&1 &
  sleep 1
done
wait
echo "걸린 시간 $(( $(date +%s) - T0 ))초"
python3 tools/eval_scenarios.py report $SEED
