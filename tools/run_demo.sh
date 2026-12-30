#!/usr/bin/env bash
# 데모 영상 녹화.  bash tools/run_demo.sh [test]   (test: 카메라 화면 한 장만 logs/s8/demo_test.png)
cd "$(dirname "$0")/.."
export SESSION=${SESSION:-8} DISPLAY=${DISPLAY:-:0}
source /usr/share/gazebo/setup.sh          # 카메라 렌더링에 필요한 경로 (sim_session보다 먼저)
export GAZEBO_MODEL_DATABASE_URI=         # 인터넷에서 모델 목록을 받느라 30초 멈추는 것을 막는다
source tools/sim_session.sh
llm_start
sim_start || exit 1
app_start
python3 tools/record_demo.py "$@"
