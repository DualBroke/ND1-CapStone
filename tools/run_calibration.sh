#!/usr/bin/env bash
# 예비 실험 원자료 모으기: 평소 주행 3가지 + 충돌을 세션 4개에서 동시에. 안전 감시는 켜지 않는다.
cd "$(dirname "$0")/.."
i=10
for part in "drive all" "drive living_room" "drive kitchen" "crash"; do
  i=$((i + 1))
  SESSION=$i bash -c 'source tools/sim_session.sh; sim_start && python3 tools/calibrate.py record '"$part" \
    2>&1 | grep -vE "^\[(INFO|WARN)\]" &
  sleep 1
done
wait
source /opt/ros/humble/setup.bash
python3 tools/calibrate.py analyze
