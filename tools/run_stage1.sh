#!/usr/bin/env bash
# 1단계 점검을 한 번에: 시뮬레이션 + 캡스톤 노드를 화면 없이 켜고 S1, S2를 확인한 뒤 모두 끈다.
#   bash tools/run_stage1.sh
source "$(dirname "$0")/sim_session.sh"
llm_start
sim_start || exit 1
app_start
python3 "$HERE/tools/stage1_check.py"
RESULT=$?
echo "점검 종료 코드: $RESULT  (기록: logs/sim_launch.log, logs/app_launch.log, logs/run.jsonl)"
exit $RESULT
