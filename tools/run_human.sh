#!/usr/bin/env bash
# 사람형 로봇 기능 점검: 시뮬레이션 여러 벌(4벌씩)을 동시에 켜서 나눠 돌린다.  결과: logs/s번호/human.txt
#   bash tools/run_human.sh             # 전부        bash tools/run_human.sh "f1 h1" "b1"   # 고른 것만 (인자 하나 = 한 벌)
cd "$(dirname "$0")/.."
[ $# = 0 ] && set -- "f1 h1" "h2 q1" "w1" "b1" "b2" "b3" "c1" "t1" "p1" "s1" "s2 s3" "m1" "d1 d2" "d3" "d4"
S=${FIRST:-40}; T0=$(date +%s); OUT=(); export SIM_LAUNCH=human.launch.py
bash tools/ollama_start.sh
for names in "$@"; do
  while [ "$(jobs -rp | wc -l)" -ge "${JOBS:-4}" ]; do sleep 0.5; done
  S=$((S + 1)); mkdir -p logs/s$S; OUT+=(logs/s$S/human.txt)
  SESSION=$S bash -c 'source tools/sim_session.sh; echo "[]" > "$LOGS/alarms.json"; rm -f "$LOGS/rehearsal.jsonl"
    sim_start || exit 1; app_start robot:=human; python3 tools/human_check.py '"$names" > logs/s$S/human.txt 2>&1 &
  sleep 1
done
wait
echo "걸린 시간 $(( $(date +%s) - T0 ))초"
grep -ahE ": (성공|실패)$|준비 실패|Traceback|Error" "${OUT[@]}"
