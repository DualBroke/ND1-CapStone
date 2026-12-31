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
- 잘못 들은 말은 아는 명령과 비교해 고쳐서 보냅니다(`[들은 말] 주방우로 가 저  -> 주방으로 가 줘`). 애매하면 `'주방으로 가 줘'가 맞나요?`라고 묻습니다. 맞으면 15초 안에 Enter를 누르거나 "응"이라고 하고, 아니면 바로 다시 말합니다.
- `멈춰`, `그만해`, `정지`: Enter 없이도 듣고 바로 보냅니다. 말이 끝난 것을 확인하고 인식하느라 말이 끝난 뒤 0.7초쯤 걸리므로, 급하면 키보드나 비상정지를 씁니다.
- 음성 인식은 PC 안에서만 하고 녹음은 저장하지 않습니다. 짧은 `재개`는 잘못 들을 때가 많으니 안 되면 키보드로 입력합니다.

**생활 도움 기능**(깨우기·안내·배달): 터미널 1을 이렇게 켭니다. 배달은 처음 한 번 캡스톤 폴더에서 `bash tools/setup_arm.sh`(약 90 MB)를 실행해 둡니다.
```bash
ros2 launch home_robot sim.launch.py gui:=true assist:=true arm:=true    # assist: 침대와 사람 모형, arm: 주방 작업대의 로봇 팔
```
| 입력 | 기대 결과 |
|---|---|
| `1분 뒤에 깨워 줘` | 침실로 가서 말로 깨움. 사람이 일어서면(아래) 인사하고 일정을 말함. 안 일어나면 6번까지 점점 크게 깨움 |
| `주방까지 안내해 줘` | 앞장서 가며 도는 곳과 앞의 물건을 말로 알림. 사람이 뒤처지면 멈춰서 기다림 |
| `나 따라와` → `됐어` | 사람을 1 m쯤 뒤에서 따라다님. 사람이 가까이에 보여야 시작함 |
| `주변에 뭐가 있어?` | 사람과 물건을 "한 시 방향 1.1미터"처럼 말함 |
| `컵 가져다줘` → `받았어` | 작업대로 가서 팔이 컵을 쟁반에 싣고, 부른 자리로 가져옴. `약통`, `리모컨`도 됨. `침실로 약통 갖다줘`처럼 받을 곳을 말할 수도 있음 |
| `오늘 일정 알려 줘` | `home_robot/config/schedule.yaml`의 일정을 말함 |

사람 모형은 네 번째 터미널에서 움직입니다. 처음에는 침대에 누워 있습니다.
```bash
ros2 run home_robot person_keys     # 방향키로 움직이기. Package나 실행 파일이 없다고 나오면 cd ~/capstone_ws && colcon build --symlink-install
```
- 방향키를 누르고 있는 동안 걷고, 떼면 멈춥니다. 벽·가구와 로봇 앞에서는 스스로 멈춥니다. 나머지 키(속도, 눕기, 따라 걷기)는 켜면 나옵니다.
- Gazebo를 처음 켠 화면을 기준으로 위아래와 좌우가 맞습니다. 화면을 돌려 보고 있으면 `r`로 방향키를 90도씩 돌립니다.

정해진 자리에 세우거나 정해진 길로 걷게 할 때는 명령으로 보냅니다.
```bash
p() { ros2 topic pub --once /sim/person std_msgs/msg/String "data: '$1'"; }
p stand             # 침대 옆에 일어섬 (lie: 다시 눕기)
p "at -2.8 -0.5"    # 그 자리에 세움. 시작 자리의 로봇 뒤 0.8 m
p follow            # 로봇을 따라 걷기 (wait: 그 자리에 멈춤)
```
목소리는 Windows의 한국어 음성으로 나옵니다. 소리를 끄려면 터미널 2를 `CAPSTONE_MUTE=1 ros2 launch home_robot app.launch.py`로 켭니다.

**로봇개 Go2로 실행하기**(선택): 처음 한 번 캡스톤 폴더에서 `bash tools/setup_go2.sh`(약 200 MB, 빌드 2분 안팎)를 실행합니다. 그다음 터미널 1과 2만 이렇게 켭니다.
```bash
# 터미널 1. env.sh를 먼저 불러온다
source ~/go2_ws/env.sh && source ~/capstone_ws/install/setup.bash && export ROS_DOMAIN_ID=30
ros2 launch home_robot go2.launch.py gui:=true assist:=true
# 터미널 2
ros2 launch home_robot app.launch.py robot:=go2
```
- 시작 자리는 (-2.0, -2.0)입니다. 사람은 `p "at -2.9 -2.0"`으로 로봇 뒤에 세웁니다.
- 이동, 멈추기, 안내, 깨우기, 따라가기, 주변 설명을 확인했습니다. 따라가기는 사람이 천천히 걸어야 합니다. 팔이 물건을 싣는 배달은 burger에서만 됩니다(`arm:=true` 없음).
- 다리로 걸으면 몸이 늘 흔들리고 바퀴도 없어서 **미끄러짐 감지와 충격 감지를 껐습니다.** 근접, 막힘, 센서 끊김, "멈춰", 비상정지는 그대로 켜져 있습니다.

**실시간 그래프로 지켜보기**: 다른 터미널에서 켜고, Windows 브라우저에서 `http://localhost:8090`을 엽니다. burger와 Go2 모두 됩니다.
```bash
ros2 run home_robot monitor        # 실행 파일이 없다고 나오면 cd ~/capstone_ws && colcon build --symlink-install
```
| 그래프 | 알 수 있는 것 |
|---|---|
| 속도 | 명령한 속도, 로봇이 잰 속도, 실제 속도. 로봇이 잰 값만 크면 헛돌고 있는 것 |
| 앞 장애물까지 거리 | 0.5 m 안이면 감속, 0.3 m 안이면 정지 |
| 위치 추정 오차 | 로봇이 생각하는 자리(AMCL)와 실제 자리의 거리 |
| 사람과의 거리 | 안내·따라가기에서 얼마나 벌어지는지 (`assist:=true`일 때) |
| 미끄러짐 | 바퀴와 자이로로 잰 회전 속도의 차이와 3σ 기준 (Go2에서는 꺼져 있어 나오지 않음) |

- 그래프 위의 ■ ▲ ●는 정지, 감속, 풀림이 일어난 때입니다. 그래프에 마우스를 올리면 그때의 값과 지도 위의 자리가 나옵니다.
- `CSV 저장`은 최근 1시간의 값(1초에 10번)을 엑셀에서 열 수 있는 파일로 내려받습니다. monitor를 끄면 기억한 값은 사라집니다.
- '실제' 값은 시뮬레이터의 정답(`/ground_truth`)입니다. 시뮬레이션 빠르기가 0.9배보다 낮을 때 잰 값은 믿지 않는 것이 좋습니다.

**비상정지**(키보드 입력이 안 될 때): `ros2 topic pub --once /robot/estop std_msgs/msg/Empty`
**끝내기**: 터미널 3 → 2 → 1 순서로 `Ctrl+C`.

## 4. 자동 점검과 수치 재현
화면 없이 시뮬레이션을 여러 벌 켜고, 끝나면 스스로 끕니다.

| 하려는 일 | 명령 | 결과 위치 |
|---|---|---|
| 시나리오 S1~S8 + 안전 점검 6종 | `bash tools/run_checks.sh` | 화면 요약, `logs/s1~s6/check.txt` |
| 생활 도움 11가지(깨우기, 안내, 따라가기, 배달) | `bash tools/run_assist.sh` | 화면 요약, `logs/s11~s18/assist.txt` |
| Go2 이동·멈춤·안내 4가지 | `bash tools/run_go2.sh` | 화면 요약, `logs/s21~s23/go2.txt` |
| Go2 깨우기·따라가기·주변 설명 4가지 | `ROBOT=go2 JOBS=3 bash tools/run_assist.sh "w1 l1" "f1" "w3"` | 화면 요약, `logs/s31~s33/assist.txt` |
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
| 말을 자꾸 잘못 알아들음 | 소리가 작거나 찌그러지거나 주변이 시끄러움 | `python3 tools/mic_check.py`에서 말하고 `소리:` 줄을 봄. 마이크에서 20~30 cm 거리에서 쉬지 않고 한 문장으로 말함. `찌그러짐`이면 Windows 설정의 마이크 입력 볼륨을 70~80으로 낮춤. 그래도 안 되면 헤드셋 마이크를 씀 |
| `로봇> 오류: ConnectError` | Ollama가 꺼져 있음 | `bash tools/ollama_start.sh` |
| 로봇이 어떤 명령에도 움직이지 않음 | 안전 정지가 걸려 있음 | `지금 어디야?`로 이유를 확인하고, 안전하면 `재개` |
| 앞에 아무것도 없는데 `막힘`(STUCK) 정지, `Nav2 상태 6` 실패 | PC가 버거워 시뮬레이션이 느리게 감. 다른 터미널의 `gz stats`에서 Factor가 0.5보다 낮은지 확인 | 최신 코드로 바꾸고 터미널 1, 2를 다시 켬. `gui:=true rviz:=true`를 빼고 실행 |
| `재개`라고 했는데 움직이지 않음 | `재개`는 정지만 풀고 하던 일은 이어서 하지 않음 | 명령을 다시 입력 |
| `SENSOR_MISSING`, `ODOM_DROPOUT` 정지 | PC가 버거워 센서 메시지가 밀림 | 다른 프로그램이나 다른 세션을 끄고 `재개` |
| 로봇이 이따금 1~3초 멈칫하고 안전 점검이 번갈아 실패함 | Windows 시계가 표준 시각과 1초 넘게 달라, 우분투의 시각 맞추기(인터넷 기준)와 WSL의 시각 맞추기(Windows 기준)가 서로 시계를 당김. `python3 tools/clock_check.py`로 확인 | `sudo systemctl disable --now systemd-timesyncd`로 WSL이 Windows 시각만 따르게 하고, Windows PowerShell에서 `wsl --shutdown` 뒤 WSL을 다시 켬. 되돌리기는 `sudo systemctl enable --now systemd-timesyncd` |
| `POSE_UNSURE` 실패 | LiDAR로 본 벽이 지도와 달라 위치를 믿을 수 없음 | 시뮬레이션을 다시 켜서 위치를 처음으로 맞춤. 지도나 월드를 바꿨다면 `tools/sdf_to_map.py`로 지도를 다시 만듦 |
| `거부: 주방 작업대의 로봇 팔이 켜져 있지 않아` | `arm:=true` 없이 켰거나 팔 준비를 하지 않음 | `bash tools/setup_arm.sh`를 한 번 실행하고, 터미널 1을 `arm:=true`로 다시 켬 |
| `안내할 사람이 보이지 않는다` | 로봇 가까이에 사람 모형이 없음 | `assist:=true`로 켰는지 확인하고 사람을 로봇 옆에 세움(3장) |
| 다른 사람의 로봇이 같이 움직임 | 같은 네트워크에서 도메인 번호가 겹침 | 모든 터미널에서 `ROS_DOMAIN_ID`를 다른 번호로 |

## 6. 설정 바꾸기
| 바꿀 것 | 파일 | 바꾼 뒤 확인 |
|---|---|---|
| 장소, 순찰 경로, 금지 구역 | `home_robot/config/places.yaml` | `python3 tools/check_places.py` |
| 안전 임계값 (값마다 근거를 적어 둠) | `home_robot/config/safety.yaml` | `bash tools/run_checks.sh safety1 safety2 hazard` |
| 위치 추정(AMCL), Nav2 | `home_robot/config/nav2_burger.yaml` | `python tools/amcl_replay.py`(기록이 있을 때), `bash tools/run_checks.sh move patrol block` |
| 일정 | `home_robot/config/schedule_my.yaml` (schedule.yaml을 복사. Git에 올라가지 않음) | `오늘 일정 알려 줘` |
| 위급어 | `home_robot/config/stop_words.txt` | `python3 tools/llm_eval.py` |
| LLM 모델 | 환경 변수 `CAPSTONE_MODEL=qwen3.5:2b` | `python3 tools/offline_check.py` |
