#!/usr/bin/env bash
# 사람형 로봇 시연을 찍는다. 3인칭 화면(film.py)과 상황판을 함께 켜고 점검(human_check.py)을 장면으로 쓴다.
#   bash tools/run_film.sh 벌번호 포트 장면...      예: bash tools/run_film.sh 61 8095 f1 h1
# 상황판은 같은 때에 Windows에서 찍는다:  python tools/record_stage.py logs/s61/stage.mp4 600 1 http://localhost:8095/
# 다 되면 python tools/cut_film.py 로 자르고 잇는다.   결과: logs/s번호/film.mp4, human.txt
cd "$(dirname "$0")/.."
export SESSION=$1 PORT=$2 SIM_LAUNCH=human.launch.py DISPLAY=${DISPLAY:-:0} GAZEBO_MODEL_DATABASE_URI=
source /usr/share/gazebo/setup.sh; source tools/sim_session.sh
shift 2
echo "[]" > "$LOGS/alarms.json"; rm -f "$LOGS"/{rehearsal.jsonl,film.*,human.txt}
bash tools/ollama_start.sh
sim_start camera:=true || exit 1
app_start robot:=human
python3 -m home_robot.stage --port "$PORT" > "$LOGS/stage.log" 2>&1 & STAGE=$!
python3 tools/film.py "$LOGS/film.mp4" 900 > "$LOGS/film.txt" 2>&1 & FILM=$!
sleep 6
python3 tools/human_check.py "$@" > "$LOGS/human.txt" 2>&1
sleep 4; kill -INT $FILM; wait $FILM; kill $STAGE
tail -n 6 "$LOGS/human.txt"; cat "$LOGS/film.txt"
