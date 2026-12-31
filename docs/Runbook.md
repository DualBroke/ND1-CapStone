# Runbook: 설치부터 재현, 문제 해결까지

처음 보는 사람이 이 문서만 보고 설치하고, 데모를 돌리고, 보고서의 수치를 다시 낼 수 있게 적었습니다.
명령은 따로 적지 않으면 모두 **WSL Ubuntu 터미널**에서, `캡스톤` 폴더(README.md가 있는 곳)를 기준으로 실행합니다.

## 1. 환경
| 항목 | 확인한 버전 |
|---|---|
| OS | Windows 11 + WSL2 Ubuntu 22.04.5 |
| ROS2 | Humble, `navigation2` 1.1.20, `nav2_regulated_pure_pursuit_controller` 1.1.20, `gazebo_ros` 3.9.0 |
| Gazebo | Classic 11.10.2 |
| TurtleBot3 | `turtlebot3`, `turtlebot3_simulations`, `turtlebot3_msgs`, `DynamixelSDK` humble 브랜치 (`~/turtlebot3_ws`) |
| LLM | Ollama 0.40.26, `qwen3.5:4b` (비교용 `qwen3.5:2b`) |
| 파이썬 | 3.10.12, `ollama` 0.6.5, `pydantic` 2.x, `numpy` 1.21, `opencv` 4.5(데모 녹화용) |
| PC | CPU 16스레드, 메모리 15 GB(WSL), RTX 5060 Laptop 8 GB |

GPU가 없어도 실행되지만 LLM 판단이 느려집니다. 이동과 안전 감시는 GPU와 상관없습니다.

## 2. 설치 (처음 한 번)
```bash
# 1) ROS2 패키지 (ROS2 Humble이 설치된 상태에서)
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-gazebo-ros-pkgs python3-colcon-common-extensions
# 2) TurtleBot3 (이미 ~/turtlebot3_ws 가 있으면 건너뜀)
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
for r in DynamixelSDK turtlebot3 turtlebot3_msgs turtlebot3_simulations; do git clone -b humble https://github.com/ROBOTIS-GIT/$r.git; done
cd ~/turtlebot3_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
# 3) 이 프로젝트: 파이썬 패키지, Ollama, 모델, 작업공간 링크 (sudo 필요 없음)
cd <캡스톤 폴더> && bash tools/setup_wsl.sh
cd ~/capstone_ws && source ~/turtlebot3_ws/install/setup.bash && colcon build --symlink-install
```
설치 확인: `python3 tools/offline_check.py` 마지막 줄이 `전체 16 / 16`이면 LLM과 에이전트가 정상입니다(시뮬레이션 없이 확인).

## 3. 손으로 실행하기
터미널마다 먼저: `source ~/capstone_ws/install/setup.bash && export ROS_DOMAIN_ID=30`

| 순서 | 터미널 | 명령 | 준비된 표시 |
|---|---|---|---|
| 1 | 캡스톤 폴더 | `bash tools/ollama_start.sh` | `Ollama 이미 실행 중` 또는 버전 출력 |
| 2 | 1 | `ros2 launch home_robot sim.launch.py gui:=true rviz:=true` | `Managed nodes are active`가 두 번 (약 40초) |
| 3 | 2 | `ros2 launch home_robot app.launch.py` | `안전 감시 시작`, `에이전트 시작` |
| 4 | 3 | `ros2 run home_robot command_input` | 입력 줄이 나타남 |

화면이 필요 없으면 `gui:=true rviz:=true`를 뺍니다. 훨씬 가볍습니다.

터미널 3에 입력할 명령 예:

| 입력 | 기대 결과 |
|---|---|
| `주방으로 가 줘` | 이동한 뒤 `완료: 주방 도착을 확인했다.` |
| `거실로 가 줘` 이동 중 `멈춰` | 바로 정지하고, 다른 명령을 해도 움직이지 않음. `재개`라고 하면 풀림 |
| `저기로 가` | `어디로 갈까요?`라고 되물음. `주방`이라고 답하면 이동 |
| `옥상으로 가 줘` | `거부: 장소 목록에 없는 곳이다.` 움직이지 않음 |
| `집 한 바퀴 돌아 줘` | 거실, 주방, 침실을 차례로 지남 (2분 남짓) |

**마이크로 명령하기**(선택): 처음 한 번 캡스톤 폴더에서 `bash tools/setup_voice.sh`(약 300 MB 내려받기), 그다음 터미널 3을 이렇게 켭니다.
```bash
python3 tools/mic_check.py                    # 마이크 시험 (캡스톤 폴더에서, 로봇 없이)
ros2 run home_robot command_input --mic       # 키보드와 마이크 둘 다
```
- 이동·청소 같은 명령: 그냥 Enter를 누르고 8초 안에 말합니다. Enter 없이 한 말은 로봇에 보내지 않습니다.
- `멈춰`, `그만해`, `정지`: Enter 없이도 듣고 바로 보냅니다. 말이 끝난 것을 확인하고 인식하느라 말이 끝난 뒤 0.7초쯤 걸리므로, 급하면 키보드나 비상정지를 씁니다.
- 음성 인식은 PC 안에서만 하고 녹음은 저장하지 않습니다. 짧은 `재개`는 잘못 들을 때가 많으니 안 되면 키보드로 입력합니다.

**비상정지**(키보드 입력이 안 될 때): `ros2 topic pub --once /robot/estop std_msgs/msg/Empty`
**끝내기**: 터미널 3 → 2 → 1 순서로 `Ctrl+C`.

## 4. 자동 점검과 수치 재현
화면 없이 시뮬레이션을 여러 벌 켜고, 끝나면 스스로 끕니다.

| 하려는 일 | 명령 | 결과 위치 |
|---|---|---|
| 시나리오 S1~S8 + 안전 점검 6종 | `bash tools/run_checks.sh` | 화면 요약, `logs/s1~s6/check.txt` |
| 시나리오 30개 평가 | `bash tools/run_eval.sh 106` | `logs/experiments/eval_106.json` |
| 실험 E1~E4, E6, 도메인 랜덤화 | `bash tools/run_experiments.sh` | `logs/experiments/runs/` |
| 실험 E5 (모델 비교) | `python3 tools/llm_eval.py` | `logs/experiments/e5_llm.json` |
| 표와 그래프 만들기 | `python3 tools/analyze_experiments.py` | `results/summary.json`, `results/*.png` |
| 데모 영상 녹화 | `bash tools/run_demo.sh` | `logs/s8/demo_raw.mp4` |

- 한 조건만: `bash tools/run_experiments.sh E3_0.22_0.8`, 한 묶음만: `bash tools/run_checks.sh move`
- **동시에 켜는 수는 5벌까지로 잡혀 있습니다.** 코어 16개에서 7벌을 켰더니 센서 메시지가 0.6초 끊겨 정지가 늦어졌습니다.
  느린 PC에서는 `JOBS=2`처럼 줄입니다. 각 기록의 `rtf`(실시간 비율)가 0.9보다 낮으면 그 측정은 믿지 않는 것이 좋습니다.
- 시드가 같으면 문제(명령, 시작 위치, 장애물)는 같습니다. 물리 계산과 실행 시점 때문에 도착 오차나 시간은 조금씩 달라집니다.

## 5. 문제 해결
| 증상 | 원인 | 해결 |
|---|---|---|
| `포트 11345 에 이미 Gazebo가 켜져 있다` | 앞의 시뮬레이션이 남아 있음 | 그 터미널에서 `Ctrl+C`. 또는 `SESSION=9`처럼 다른 번호로 실행 |
| `준비 실패` 후 끝남 | Gazebo가 느리게 뜸(house 월드는 약 31초) | `logs/s번호/sim_launch.log`를 보고 다시 실행. 처음 한 번은 모델을 읽느라 더 느림 |
| `Package 'home_robot' not found` | 작업공간을 불러오지 않음 | `source ~/capstone_ws/install/setup.bash` |
| config나 launch를 추가했는데 반영 안 됨 | 새 파일은 빌드해야 연결됨 | `cd ~/capstone_ws && colcon build --symlink-install` |
| 첫 명령에 1분 넘게 답이 없음 | 모델을 GPU에 올리는 중 | 한 번만 기다리면 다음부터 1초 안팎 |
| `마이크를 열지 못했다` | WSL의 소리 서버가 멈춤(PC 절전 뒤 등) | WSL 작업을 모두 끄고 Windows PowerShell에서 `wsl --shutdown`, WSL을 다시 켬. Windows 설정에서 마이크 권한도 확인 |
| `로봇> 오류: ConnectError` | Ollama가 꺼져 있음 | `bash tools/ollama_start.sh` |
| 로봇이 어떤 명령에도 움직이지 않음 | 안전 정지가 걸려 있음 | `지금 어디야?`로 이유를 확인하고, 안전하면 `재개` |
| 앞에 아무것도 없는데 `막힘`(STUCK) 정지, `Nav2 상태 6` 실패 | PC가 버거워 시뮬레이션이 느리게 감. 다른 터미널의 `gz stats`에서 Factor가 0.5보다 낮은지 확인 | 최신 코드로 바꾸고 터미널 1, 2를 다시 켬. `gui:=true rviz:=true`를 빼고 실행 |
| `재개`라고 했는데 움직이지 않음 | `재개`는 정지만 풀고 하던 일은 이어서 하지 않음 | 명령을 다시 입력 |
| `SENSOR_MISSING`, `ODOM_DROPOUT` 정지 | PC가 버거워 센서 메시지가 밀림 | 다른 프로그램이나 다른 세션을 끄고 `재개` |
| `POSE_UNSURE` 실패 | LiDAR로 본 벽이 지도와 달라 위치를 믿을 수 없음 | 시뮬레이션을 다시 켜서 위치를 처음으로 맞춤. 지도나 월드를 바꿨다면 `tools/sdf_to_map.py`로 지도를 다시 만듦 |
| 다른 사람의 로봇이 같이 움직임 | 같은 네트워크에서 도메인 번호가 겹침 | 모든 터미널에서 `ROS_DOMAIN_ID`를 다른 번호로 |

## 6. 설정 바꾸기
| 바꿀 것 | 파일 | 바꾼 뒤 확인 |
|---|---|---|
| 장소, 순찰 경로, 금지 구역 | `home_robot/config/places.yaml` | `python3 tools/check_places.py` |
| 안전 임계값 (값마다 근거를 적어 둠) | `home_robot/config/safety.yaml` | `bash tools/run_checks.sh safety1 safety2 hazard` |
| 위치 추정(AMCL), Nav2 | `home_robot/config/nav2_burger.yaml` | `python tools/amcl_replay.py`(기록이 있을 때), `bash tools/run_checks.sh move patrol block` |
| 위급어 | `home_robot/config/stop_words.txt` | `python3 tools/llm_eval.py` |
| LLM 모델 | 환경 변수 `CAPSTONE_MODEL=qwen3.5:2b` | `python3 tools/offline_check.py` |
