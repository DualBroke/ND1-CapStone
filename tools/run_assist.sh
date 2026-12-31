#!/usr/bin/env bash
# 생활 도움 기능 점검: 시뮬레이션 여러 벌(5벌씩)을 동시에 켜서 나눠 돌린다.  결과: logs/s번호/assist.txt
#   bash tools/run_assist.sh            # 전부        bash tools/run_assist.sh "w1 l1" "g1"   # 고른 것만 (인자 하나 = 한 벌)
#   ROBOT=go2 JOBS=3 bash tools/run_assist.sh "w1 l1" "f1"    # Go2로. 기록은 logs/s31부터. 안내는 run_go2.sh, 배달은 burger만
cd "$(dirname "$0")/.."
[ $# = 0 ] && set -- "w1 l1" "w2 f1" "w3" "g1 g2" "g3" "d1" "d2" "d3"
S=10; [ "$ROBOT" = go2 ] && S=30 && export SIM_LAUNCH=go2.launch.py; T0=$(date +%s); OUT=()
bash tools/ollama_start.sh
for names in "$@"; do
  while [ "$(jobs -rp | wc -l)" -ge "${JOBS:-5}" ]; do sleep 0.5; done
  S=$((S + 1)); ARM=false; [[ $names == *d* ]] && ARM=true
  mkdir -p logs/s$S; OUT+=(logs/s$S/assist.txt)
  SESSION=$S bash -c '[ "$ROBOT" = go2 ] && source ~/go2_ws/env.sh; source tools/sim_session.sh; echo "[]" > "$LOGS/alarms.json"
    sim_start assist:=true arm:='$ARM' || exit 1; app_start ${ROBOT:+robot:=$ROBOT}; python3 tools/assist_check.py '"$names" > logs/s$S/assist.txt 2>&1 &
  sleep 1
done
wait
echo "걸린 시간 $(( $(date +%s) - T0 ))초"
grep -ahE ": (성공|실패)$|준비 실패|Traceback|Error" "${OUT[@]}"     # "^  .*"를 쓰면 한글이 든 줄이 빠진다
