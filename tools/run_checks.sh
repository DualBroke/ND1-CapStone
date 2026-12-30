#!/usr/bin/env bash
# 1~3단계 점검 전부: 시뮬레이션 여러 벌을 동시에 켜서 나눠 돌린다 (한 벌 = CPU 약 1.5코어, 메모리 1 GB).
#   bash tools/run_checks.sh          # 전부 (묶음 6개를 5벌씩 동시에. JOBS=3으로 줄일 수 있음)
#   bash tools/run_checks.sh move     # 한 묶음만: move patrol block safety1 safety2 hazard
# 결과: logs/s번호/check.txt, 마지막에 요약
cd "$(dirname "$0")/.."
RELAY="agent:=false scan_topic:=/scan_check imu_topic:=/imu_check odom_topic:=/odom_check"
job() {   # job 이름: 세션 번호를 정하고 그 안에서 점검을 돌린다
  case $1 in
    move)    S=1; APPARGS="";       CMDS=("stage1_check.py" "stage2_check.py s8 s7");;
    patrol)  S=2; APPARGS="";       CMDS=("stage2_check.py s6 s6c");;
    block)   S=3; APPARGS="";       CMDS=("stage2_check.py s5");;
    hazard)  S=4; APPARGS="";       CMDS=("stage3_check.py");;
    safety1) S=5; APPARGS="$RELAY"; CMDS=("safety_check.py 1 2 3 5");;
    safety2) S=6; APPARGS="$RELAY"; CMDS=("safety_check.py 4 6");;
    *) echo "모르는 묶음: $1"; return 2;;
  esac
  mkdir -p logs/s$S
  SESSION=$S bash -c '
    source tools/sim_session.sh
    sim_start || exit 1
    app_start '"$APPARGS"'
    R=0
    for c in "$@"; do python3 tools/$c || R=1; done
    exit $R' _ "${CMDS[@]}" > logs/s$S/check.txt 2>&1
}
source tools/sim_session.sh; trap - EXIT; llm_start
JOBS=${JOBS:-5}; T0=$(date +%s)
for name in ${@:-move patrol block hazard safety1 safety2}; do
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do sleep 0.5; done
  job $name &
  sleep 1
done
wait
echo "걸린 시간 $(( $(date +%s) - T0 ))초"
grep -ahE ": (성공|실패)$|^  S[12] (성공|실패)$" logs/s[1-6]/check.txt    # "^  .*:"로 쓰면 한글 "힘"이 든 줄이 빠진다
