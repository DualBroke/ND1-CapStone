#!/usr/bin/env bash
# 사람형 로봇의 처음 보는 상황 30개 평가.   bash tools/run_human_eval.sh 201        고른 문제만: ONLY="3 7" bash tools/run_human_eval.sh 201
# 시뮬레이션 4벌이 남은 문제를 하나씩 가져간다. 앞 문제의 기억이 남지 않게 에이전트는 문제마다 새로 켠다.
# 결과: logs/human_eval/시드_시각/rows.jsonl, 화면 기록: logs/s51~s54/eval.txt
cd "$(dirname "$0")/.."
export SEED=${1:-201} SIM_LAUNCH=human.launch.py
export LIST=${ONLY:-12 13 14 15 16 17 20 21 22 18 19 23 24 0 1 2 3 4 5 6 7 8 9 10 11 25 26 27 28 29}
export HUMAN_EVAL_OUT="$PWD/logs/human_eval/${SEED}_$(date +%m%d_%H%M%S)"; mkdir -p "$HUMAN_EVAL_OUT"
T0=$(date +%s)
source tools/sim_session.sh; trap - EXIT; llm_start
for i in $(seq 1 "${JOBS:-4}"); do
  S=$((${FIRST:-50} + i)); mkdir -p logs/s$S
  SESSION=$S bash -c 'source tools/sim_session.sh; rm -f "${LOGS:?}/rehearsal.jsonl"; sim_start || exit 1
    for q in $LIST; do
      mkdir "$HUMAN_EVAL_OUT/$q" 2>/dev/null || continue            # 다른 벌이 가져간 문제
      echo "== $q"; echo "[]" > "$LOGS/alarms.json"
      timeout 60 python3 tools/human_eval.py place "$SEED" "$q"; app_start robot:=human
      timeout 900 python3 tools/human_eval.py run "$SEED" "$q"
      cp "$LOGS/app_launch.log" "$HUMAN_EVAL_OUT/$q/app.log"; app_stop; sleep 1
    done
    cp "$LOGS/rehearsal.jsonl" "$HUMAN_EVAL_OUT/rehearsal_s$SESSION.jsonl"' > logs/s$S/eval.txt 2>&1 &
  sleep 2
done
wait
echo "걸린 시간 $(( $(date +%s) - T0 ))초"
python3 tools/human_eval.py report "$SEED"
