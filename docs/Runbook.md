# Runbook: 설치부터 재현, 문제 해결까지

처음 보는 사람이 이 문서만 보고 설치하고, 로봇을 움직여 보고, 보고서의 수치를 다시 낼 수 있게 적었습니다.
명령은 따로 적지 않으면 모두 **WSL Ubuntu 터미널**에서, `캡스톤` 폴더(README.md가 있는 곳)를 기준으로 실행합니다.

| 하려는 일 | 볼 곳 |
|---|---|
| 처음 설치하기 | [1. 환경](#1-환경), [2. 설치](#2-설치-처음-한-번) |
| 말로 움직여 보기 | [3. 기본 로봇](#3-기본-로봇-실행), [4. 사람형 돌봄 로봇](#4-사람형-돌봄-로봇-실행) |
| 보고서의 숫자 다시 내기 | [5. 자동 점검과 수치 재현](#5-자동-점검과-수치-재현) |
| 안 될 때 | [6. 문제 해결](#6-문제-해결) |
| 장소, 사람 키, 일정, 모델 바꾸기 | [7. 설정 바꾸기](#7-설정-바꾸기) |
| 발표에 쓸 영상 찍기 | [8. 발표 영상 찍기](#8-발표-영상-찍기) |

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
cd <캡스톤 폴더> && bash tools/setup_wsl.sh        # 팀 공통 위치: ~/ND1-CapStone
cd ~/capstone_ws && source ~/turtlebot3_ws/install/setup.bash && colcon build --symlink-install
```
**설치 확인:** `python3 tools/offline_check.py`의 마지막 줄이 `전체 16 / 16`이면 LLM과 에이전트가 정상입니다(시뮬레이션 없이 확인).

필요한 것만 더 설치합니다. `setup_home.sh`와 `setup_arm.sh`를 실행했으면 마지막에 `cd ~/capstone_ws && colcon build --symlink-install`을 한 번 더 합니다.

| 쓰려는 것 | 명령 | 크기 |
|---|---|---|
| 사람형 로봇, 마당이 있는 집 | `bash tools/setup_home.sh` | 약 180 MB |
| 사람형 로봇의 팔, 기본 로봇의 물건 배달 | `bash tools/setup_arm.sh` | 약 90 MB |
| 마이크로 명령하기 | `bash tools/setup_voice.sh` | 약 300 MB |
| 로봇개 Go2 | `bash tools/setup_go2.sh` | 약 200 MB |

## 3. 기본 로봇 실행
**새 터미널마다 먼저** 이 줄을 입력합니다(4장도 같습니다).
```bash
source ~/capstone_ws/install/setup.bash && export ROS_DOMAIN_ID=30
```

| 순서 | 터미널 | 명령 | 준비된 표시 |
|---|---|---|---|
| 1 | 캡스톤 폴더 | `bash tools/ollama_start.sh` | `Ollama 이미 실행 중` 또는 버전 출력 |
| 2 | 1 | `ros2 launch home_robot sim.launch.py gui:=true` | `Managed nodes are active`가 두 번 (약 40초) |
| 3 | 2 | `ros2 launch home_robot app.launch.py` | `안전 감시 시작`, `에이전트 시작` |
| 4 | 3 | `ros2 run home_robot command_input` | 입력 줄이 나타남 |

터미널 3에 입력해 볼 명령:

| 입력 | 기대 결과 |
|---|---|
| `주방으로 가 줘` | 이동한 뒤 `완료: 주방 도착을 확인했다.` |
| `거실로 가 줘` 이동 중 `멈춰` | 바로 정지하고, 다른 명령을 해도 움직이지 않음. `재개`라고 하면 풀림 |
| `저기로 가` | `어디로 갈까요?`라고 되물음. `주방`이라고 답하면 이동 |
| `옥상으로 가 줘` | `거부: 장소 목록에 없는 곳이다.` 움직이지 않음 |
| `집 한 바퀴 돌아 줘` | 거실, 주방, 침실을 차례로 지남 (2분 남짓) |

- **비상정지**(키보드 입력이 안 될 때): `ros2 topic pub --once /robot/estop std_msgs/msg/Empty`
- **끝내기**: 터미널 3 → 2 → 1 순서로 `Ctrl+C`
- PC가 버거우면 `gui:=true`를 뺍니다. 훨씬 가볍습니다. 지도와 LiDAR까지 보려면 `rviz:=true`를 붙입니다.
- 목소리는 Windows의 한국어 음성으로 나옵니다. 끄려면 터미널 2를 `CAPSTONE_MUTE=1 ros2 launch home_robot app.launch.py`로 켭니다.

더 해 볼 수 있는 것은 아래에 접어 두었습니다. 눌러서 폅니다.

<details>
<summary><b>깨우기, 안내, 따라가기, 배달</b></summary>

터미널 1을 이렇게 켭니다. `assist`는 침대와 사람 모형, `arm`은 주방 작업대의 로봇 팔입니다.
```bash
ros2 launch home_robot sim.launch.py gui:=true assist:=true arm:=true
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
ros2 run home_robot person_keys     # 방향키로 움직이기
```
- 방향키를 누르고 있는 동안 걷고, 떼면 멈춥니다. 벽·가구와 로봇 앞에서는 스스로 멈춥니다. 나머지 키(속도, 눕기, 따라 걷기)는 켜면 나옵니다.
- Gazebo를 처음 켠 화면을 기준으로 위아래와 좌우가 맞습니다(기본 집과 새 집 모두). 마우스로 화면을 돌려 놓았으면 `r`로 방향키를 90도씩 돌립니다.
- `f`를 누르면 벽과 가구를 돌아 로봇에게 걸어간 뒤, 로봇이 지나간 자리를 따라 걷습니다. `Space`로 멈춥니다.

정해진 자리에 세우거나 로봇을 따라 걷게 할 때는 명령으로 보냅니다.
```bash
p() { ros2 topic pub --once /sim/person std_msgs/msg/String "data: '$1'"; }
p stand             # 침대 옆에 일어섬 (lie: 다시 눕기)
p "at -2.8 -0.5"    # 그 자리에 세움. 시작 자리의 로봇 뒤 0.8 m
p follow            # 로봇을 따라 걷기 (wait: 그 자리에 멈춤)
```
</details>

<details>
<summary><b>마이크로 명령하기</b></summary>

`bash tools/setup_voice.sh`를 한 번 실행한 뒤, 터미널 3을 이렇게 켭니다.
```bash
python3 tools/mic_check.py                    # 마이크 시험 (로봇 없이)
ros2 run home_robot command_input --mic       # 키보드와 마이크 둘 다
```
- 이동·청소 같은 명령: Enter를 누르고 8초 안에 말합니다. Enter 없이 한 말은 로봇에 보내지 않습니다.
- 잘못 들은 말은 아는 명령과 비교해 고쳐서 보냅니다(`[들은 말] 주방우로 가 저  -> 주방으로 가 줘`). 애매하면 `'주방으로 가 줘'가 맞나요?`라고 묻습니다. 맞으면 15초 안에 Enter를 누르거나 "응"이라고 하고, 아니면 바로 다시 말합니다.
- `멈춰`, `그만해`, `정지`: Enter 없이도 듣고 바로 보냅니다. 말이 끝난 것을 확인하고 인식하느라 말이 끝난 뒤 0.7초쯤 걸리므로, 급하면 키보드나 비상정지를 씁니다.
- 음성 인식은 PC 안에서만 하고 녹음은 저장하지 않습니다. 짧은 `재개`는 잘못 들을 때가 많으니 안 되면 키보드로 입력합니다.
</details>

<details>
<summary><b>실시간 그래프로 지켜보기</b> (http://localhost:8090)</summary>

다른 터미널에서 켜고, Windows 브라우저에서 `http://localhost:8090`을 엽니다. 어느 로봇이든 됩니다.
```bash
ros2 run home_robot monitor
```
| 그래프 | 알 수 있는 것 |
|---|---|
| 속도 | 명령한 속도, 로봇이 잰 속도, 실제 속도. 로봇이 잰 값만 크면 헛돌고 있는 것 |
| 안전 상태 | 정상, 주의(감속), 정지, 고장이 언제 얼마나 이어졌는지. 마우스를 올리면 이유가 나옴 |
| 앞 장애물까지 거리 | 0.5 m 안이면 감속, 0.3 m 안이면 정지 |
| 충격 가속도 | 기준(20 m/s², 바퀴 명령이 바뀌는 중에는 32)을 넘으면 충돌로 보고 정지. 스스로 속도를 줄인 뒤 0.5초 동안은 판정하지 않아 기준선이 끊김 (Go2에서는 나오지 않음) |
| 위치 추정 오차 | 로봇이 생각하는 자리(AMCL)와 실제 자리의 거리 |
| 사람과의 거리 | 안내·따라가기에서 얼마나 벌어지는지 (`assist:=true`일 때) |
| 미끄러짐 | 바퀴와 자이로로 잰 회전 속도의 차이와 3σ 기준 (Go2에서는 꺼져 있어 나오지 않음) |
| LLM 응답 시간 | 명령을 이해하거나 다시 계획하는 데 걸린 시간과 토큰 수, 최근 20번. 화재·시각처럼 LLM 없이 바로 알아듣는 말은 막대가 생기지 않음 |

- 그래프 위의 ■ ▲ ●는 정지, 감속, 풀림이 일어난 때입니다. 그래프에 마우스를 올리면 그때의 값과 지도 위의 자리가 나옵니다.
- `CSV 저장`은 최근 1시간의 값(1초에 10번)을 엑셀에서 열 수 있는 파일로 내려받습니다. monitor를 끄면 기억한 값은 사라집니다.
- '실제' 값은 시뮬레이터의 정답(`/ground_truth`)입니다. 시뮬레이션 빠르기가 0.9배보다 낮을 때 잰 값은 믿지 않는 것이 좋습니다.
</details>

<details>
<summary><b>마당이 있는 집에서 기본 로봇 움직이기</b></summary>

`bash tools/setup_home.sh`를 한 번 실행한 뒤, 터미널 1만 이렇게 켭니다. 모습은 [미리보기](home_미리보기.jpg)에 있습니다.
```bash
ros2 launch home_robot sim.launch.py world:=home gui:=true assist:=true
```
- 장소 이름과 명령은 기본 집과 같습니다.
- 시험 스크립트를 이 집에서 돌리려면 앞에 `CAPSTONE_WORLD=home`을 붙입니다. 예: `CAPSTONE_WORLD=home bash tools/run_checks.sh`
- 보고서의 평가 수치는 기본 집(house)에서 잰 것입니다. 집을 바꾸면 다시 재야 합니다.
</details>

<details>
<summary><b>로봇개 Go2로 움직이기</b></summary>

`bash tools/setup_go2.sh`를 한 번 실행한 뒤, 터미널 1과 2만 이렇게 켭니다.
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
</details>

## 4. 사람형 돌봄 로봇 실행
깨우는 비서, 머리 높이까지 살피는 안내, 손으로 가져다주기, 불 끄기, 예행연습을 합니다. 기능 설명은 [사람형 로봇](사람형_로봇.md)에 있습니다.
준비: 2장의 `setup_home.sh`, `setup_arm.sh`, 그리고 `colcon build`.

| 순서 | 터미널 | 명령 |
|---|---|---|
| 1 | 캡스톤 폴더 | `bash tools/ollama_start.sh` |
| 2 | 1 | `ros2 launch home_robot human.launch.py gui:=true` |
| 3 | 2 | `ros2 launch home_robot app.launch.py robot:=human` |
| 4 | 3 | `ros2 run home_robot command_input` |
| 5 | 4 | `ros2 run home_robot stage` → Windows 브라우저에서 http://localhost:8095 |

- **상황판(8095)**은 발표용 화면입니다. 집을 위에서 본 그림에 로봇, 사람, 예행연습의 상상 속 길, 머리 높이 물건, 방 온도, 불이 나옵니다. 보기만 하고 로봇에는 아무것도 보내지 않습니다.
- 터미널 1에 `camera:=true`를 붙이면 상황판에 로봇이 보는 화면도 나옵니다. PC가 버거우면 뺍니다.
- **아침 장면을 다른 시간에 보여 주려면** 터미널 2와 상황판을 켜기 전에 `export CAPSTONE_CLOCK=07:00`을 입력합니다. 로봇이 켠 때를 오전 7시로 압니다.

### 사람과 불 움직이기
사람과 불은 시뮬레이션에만 있는 것이라 다섯 번째 터미널에서 명령으로 움직입니다. 먼저 이 두 줄을 붙여 넣습니다.
```bash
p()    { ros2 topic pub --once /sim/person std_msgs/msg/String "data: '$1'"; }
fire() { ros2 topic pub --once /sim/fire   std_msgs/msg/String "data: '$1'"; }
```

| 사람 | | 불 | |
|---|---|---|---|
| `p stand` / `p lie` | 침대 옆에 일어섬 / 다시 누움 | `fire "start stove medium"` | 가스레인지 불. 빠르기는 `slow`, `medium`, `fast` |
| `p "at -2.8 -1.5"` | 그 자리에 세움 | `fire "start outlet medium"` | 거실 콘센트 불 |
| `p follow` / `p wait` | 로봇을 따라 걸음 / 멈춤 | `fire "cook 3"` | 요리하는 열 3 kW (불이 아님) |
| `ros2 run home_robot person_keys` | 방향키로 움직이기 | `fire clear` | 처음으로 |

로봇의 시작 자리(충전소)는 (-2.0, -1.5)입니다. 불은 켠 뒤 **30초쯤 지나서** 냅니다. 온도 센서가 평소 온도를 배우는 시간입니다.

### 해 볼 것
| 입력 | 기대 결과 |
|---|---|
| `1분 뒤에 깨워 줘` → `p stand` | 깨우고, 일어선 것을 확인한 뒤 인사, 일정, 집 온도를 말함. 일정에 약이 있으면 약통을 가져다줄지 물음 |
| `주방까지 안내해 줘` → `p follow` | 앞장서 가며 바닥의 물건과 머리 높이의 물건을 말로 알리고 비켜 감 |
| `컵 가져다줘` → `받았어` | 작업대에서 손으로 집어 와 내밀고, 손이 빈 것을 확인함 |
| `왜 그 길로 갔어?` | 예행연습 결과로 이유를 말함 |
| `집 온도 어때?` | 방마다 온도를 말함 |
| `지금 몇 시야?`, `오늘 며칠이야?`, `지금 아침이야 저녁이야?` | "지금은 1월 1일 금요일, 오후 3시 42분이에요." 일하는 중이나 멈춰 있을 때도 바로 대답함. 기본 로봇에서도 됨 |
| `불이야` 또는 위의 `fire` 명령 | 경보 → 예행연습 → 대피 안내 → 소화기 → 끄기 → 다시 붙는지 확인 |

- 보통 빠르기의 불은 1분 안팎 뒤에 경보가 울립니다.
- 로봇이 말하는 시각은 PC 시계를 따릅니다. `CAPSTONE_CLOCK=07:00`으로 켰으면 그때를 7시로 친 시각을 말합니다.
- 119 신고는 `[모의]`라고 적기만 하고 **실제로 전화하지 않습니다.**

## 5. 자동 점검과 수치 재현
화면 없이 시뮬레이션을 여러 벌 켜고, 끝나면 스스로 끕니다. 결과의 요약은 [평가 결과](평가_결과.md)에 있습니다.

**기본 로봇**

| 하려는 일 | 명령 | 결과 위치 |
|---|---|---|
| 시나리오 S1~S8 + 안전 점검 6종 | `bash tools/run_checks.sh` | 화면 요약, `logs/s1~s6/check.txt` |
| 시나리오 30개 평가 | `bash tools/run_eval.sh 106` | `logs/experiments/eval_106.json` |
| 생활 도움 11가지(깨우기, 안내, 따라가기, 배달) | `bash tools/run_assist.sh` | 화면 요약, `logs/s11~s18/assist.txt` |
| 실험 E1~E4, E6, 도메인 랜덤화 | `bash tools/run_experiments.sh` | `logs/experiments/runs/` |
| 실험 E5 (모델 비교) | `python3 tools/llm_eval.py` | `logs/experiments/e5_llm.json` |
| 표와 그래프 만들기 | `python3 tools/analyze_experiments.py` | `results/summary.json`, `results/*.png` |
| 데모 영상 녹화 | `bash tools/run_demo.sh` | `logs/s8/demo_raw.mp4` |

**사람형 로봇**

| 하려는 일 | 명령 | 결과 위치 |
|---|---|---|
| 14가지 점검(배달, 머리 높이 안내, 깨우기, 불, 요리, 온도, 예행연습, 길 막은 사람, 멈춤, 갑자기 나타난 상자, 거절) | `bash tools/run_human.sh` | 화면 요약, `logs/s41~s50/human.txt` |
| 처음 보는 상황 30개 평가 | `bash tools/run_human_eval.sh 208` | 화면 요약, `logs/human_eval/` |
| 위 평가의 그림과 요약 | `python tools/human_eval.py plot 시드 시드 …` | `results/human_eval.png`, `results/human_eval.json` |
| 예행연습의 예상과 실제 비교 | `python tools/human_experiments.py real` | `results/h4_rehearsal.png` |
| 기능의 흐름만 ROS 없이 | `python3 tools/human_offline.py` | 화면 요약 (30초 안팎) |
| 실험 H-E1~H-E4와 그림 | `python3 tools/human_experiments.py` | `results/human.json`, `results/h1~h4*.png` |
| 영상 (3인칭 화면과 상황판) | `bash tools/run_film.sh 61 8095 f1 h1`, 이어 붙이기는 `tools/cut_film.py` | `logs/s61/film.mp4` |

**Go2**

| 하려는 일 | 명령 | 결과 위치 |
|---|---|---|
| Go2 이동·멈춤·안내 4가지 | `bash tools/run_go2.sh` | 화면 요약, `logs/s21~s23/go2.txt` |
| Go2 깨우기·따라가기·주변 설명 4가지 | `ROBOT=go2 JOBS=3 bash tools/run_assist.sh "w1 l1" "f1" "w3"` | 화면 요약, `logs/s31~s33/assist.txt` |

- 한 조건만: `bash tools/run_experiments.sh E3_0.22_0.8`, 한 묶음만: `bash tools/run_checks.sh move`
- **동시에 켜는 수는 5벌까지로 잡혀 있습니다.** 코어 16개에서 7벌을 켰더니 센서 메시지가 0.6초 끊겨 정지가 늦어졌습니다.
  느린 PC에서는 `JOBS=2`처럼 줄입니다. 각 기록의 `rtf`(실시간 비율)가 0.9보다 낮으면 그 측정은 믿지 않는 것이 좋습니다.
- 시드가 같으면 문제(명령, 시작 위치, 장애물)는 같습니다. 물리 계산과 실행 시점 때문에 도착 오차나 시간은 조금씩 달라집니다.

## 6. 문제 해결
### 켜지지 않을 때
| 증상 | 원인 | 해결 |
|---|---|---|
| `포트 11345 에 이미 Gazebo가 켜져 있다` | 앞의 시뮬레이션이 남아 있음 | 그 터미널에서 `Ctrl+C`. 또는 `SESSION=9`처럼 다른 번호로 실행 |
| `준비 실패` 후 끝남 | Gazebo가 느리게 뜸(house 월드는 약 31초) | `logs/s번호/sim_launch.log`를 보고 다시 실행. 처음 한 번은 모델을 읽느라 더 느림 |
| `Package 'home_robot' not found` | 작업공간을 불러오지 않음 | `source ~/capstone_ws/install/setup.bash` |
| config나 launch를 추가했는데 반영 안 됨 | 새 파일은 빌드해야 연결됨 | `cd ~/capstone_ws && colcon build --symlink-install` |
| `home 월드의 가구 모델이 없다` | 준비를 하지 않음 | 캡스톤 폴더에서 `bash tools/setup_home.sh` |
| `로봇> 오류: ConnectError` | Ollama가 꺼져 있음 | `bash tools/ollama_start.sh` |
| 첫 명령에 1분 넘게 답이 없음 | 모델을 GPU에 올리는 중 | 한 번만 기다리면 다음부터 1초 안팎 |

### 움직임이 이상할 때
| 증상 | 원인 | 해결 |
|---|---|---|
| 로봇이 어떤 명령에도 움직이지 않음 | 안전 정지가 걸려 있음 | `지금 어디야?`로 이유를 확인하고, 안전하면 `재개` |
| `재개`라고 했는데 움직이지 않음 | `재개`는 정지만 풀고 하던 일은 이어서 하지 않음 | 명령을 다시 입력 |
| 앞에 아무것도 없는데 `막힘`(STUCK) 정지, `Nav2 상태 6` 실패 | PC가 버거워 시뮬레이션이 느리게 감. 다른 터미널의 `gz stats`에서 Factor가 0.5보다 낮은지 확인 | 최신 코드로 바꾸고 터미널 1, 2를 다시 켬. `gui:=true rviz:=true`를 빼고 실행 |
| `SENSOR_MISSING`, `ODOM_DROPOUT` 정지 | PC가 버거워 센서 메시지가 밀림 | 다른 프로그램이나 다른 세션을 끄고 `재개` |
| 로봇이 이따금 1~3초 멈칫하고 안전 점검이 번갈아 실패함 | Windows 시계가 표준 시각과 1초 넘게 달라, 우분투의 시각 맞추기(인터넷 기준)와 WSL의 시각 맞추기(Windows 기준)가 서로 시계를 당김. `python3 tools/clock_check.py`로 확인 | `sudo systemctl disable --now systemd-timesyncd`로 WSL이 Windows 시각만 따르게 하고, Windows PowerShell에서 `wsl --shutdown` 뒤 WSL을 다시 켬. 되돌리기는 `sudo systemctl enable --now systemd-timesyncd` |
| `POSE_UNSURE` 실패 | LiDAR로 본 벽이 지도와 달라 위치를 믿을 수 없음 | 시뮬레이션을 다시 켜서 위치를 처음으로 맞춤. 지도나 월드를 바꿨다면 `tools/sdf_to_map.py`로 지도를 다시 만듦 |
| 다른 사람의 로봇이 같이 움직임 | 같은 네트워크에서 도메인 번호가 겹침 | 모든 터미널에서 `ROS_DOMAIN_ID`를 다른 번호로 |

### 사람형 로봇, 안내, 배달
| 증상 | 원인 | 해결 |
|---|---|---|
| `거부: 주방 작업대의 로봇 팔이 켜져 있지 않아` | `arm:=true` 없이 켰거나 팔 준비를 하지 않음 | `bash tools/setup_arm.sh`를 한 번 실행하고, 터미널 1을 `arm:=true`로 다시 켬 |
| `안내할 사람이 보이지 않는다` | 로봇 가까이에 사람 모형이 없음 | `assist:=true`로 켰는지 확인하고 사람을 로봇 옆에 세움(4장의 `p` 명령) |
| 상황판에 `로봇을 기다리는 중`만 나옴 | stage와 시뮬레이션의 `ROS_DOMAIN_ID`가 다르거나 터미널 2가 꺼져 있음 | 모든 터미널에서 같은 번호로 맞추고 터미널 2를 켬 |
| 불을 냈는데 경보가 늦거나 울리지 않음 | 켜자마자 불을 냈거나 `slow`로 냄(1분 30초쯤 걸림) | `fire clear` 뒤 30초 기다렸다가 다시 냄 |

### 마이크
| 증상 | 원인 | 해결 |
|---|---|---|
| `마이크를 열지 못했다` | WSL의 소리 서버가 멈춤(PC 절전 뒤 등) | WSL 작업을 모두 끄고 Windows PowerShell에서 `wsl --shutdown`, WSL을 다시 켬. Windows 설정에서 마이크 권한도 확인 |
| 말을 자꾸 잘못 알아들음 | 소리가 작거나 찌그러지거나 주변이 시끄러움 | `python3 tools/mic_check.py`에서 말하고 `소리:` 줄을 봄. 마이크에서 20~30 cm 거리에서 쉬지 않고 한 문장으로 말함. `찌그러짐`이면 Windows 설정의 마이크 입력 볼륨을 70~80으로 낮춤. 그래도 안 되면 헤드셋 마이크를 씀 |

## 7. 설정 바꾸기
| 바꿀 것 | 파일 | 바꾼 뒤 확인 |
|---|---|---|
| 장소, 순찰 경로, 금지 구역 | `home_robot/config/places.yaml` | `python3 tools/check_places.py` |
| 안전 임계값 (값마다 근거를 적어 둠) | `home_robot/config/safety.yaml` | `bash tools/run_checks.sh safety1 safety2 hazard` |
| 위치 추정(AMCL), Nav2 | `home_robot/config/nav2_burger.yaml` | `python tools/amcl_replay.py`(기록이 있을 때), `bash tools/run_checks.sh move patrol block` |
| 사람 키, 대피할 곳, 들어가지 않을 불의 크기, 일정 알림 시간 | `home_robot/config/house.yaml` | `python3 tools/human_offline.py` |
| 일정 | `home_robot/config/schedule_my.yaml` (schedule.yaml을 복사. Git에 올라가지 않음) | `오늘 일정 알려 줘` |
| 위급어 | `home_robot/config/stop_words.txt` | `python3 tools/llm_eval.py` |
| LLM 모델 | 환경 변수 `CAPSTONE_MODEL=qwen3.5:2b` | `python3 tools/offline_check.py` |

## 8. 발표 영상 찍기
발표에서는 직접 시연하지 않고, **우리가 실행한 모습을 찍은 영상**을 틉니다. 이 장은 사람형 로봇을 찍는 순서입니다.
장면마다 **명령 한 줄**이면 물건 놓기, 말로 시키기, 사람 모형 움직이기까지 자동으로 합니다. 자동으로 하는 것은 진행뿐이고, 길 고르기, 물건 집기, 불 알아채기는 로봇이 그 자리에서 스스로 합니다.

### 8.1 찍기 전 준비
터미널 5개를 열고, **모든 터미널**에 먼저 넣습니다. 마지막 줄은 로봇이 켠 때를 오전 7시로 알게 합니다(깨우기 장면용).
```bash
cd ~/ND1-CapStone
source ~/capstone_ws/install/setup.bash && export ROS_DOMAIN_ID=30
export CAPSTONE_CLOCK=07:00
```

| 터미널 | 명령 | 준비된 표시 |
|---|---|---|
| 1 | `bash tools/ollama_start.sh`<br>`ros2 launch home_robot human.launch.py gui:=true` | `Managed nodes are active`가 두 번 |
| 2 | `ros2 launch home_robot app.launch.py robot:=human` | `안전 감시 시작`, `에이전트 시작` |
| 3 | `ros2 run home_robot stage` | 브라우저의 http://localhost:8095 에 집과 로봇이 나옴 |
| 4 | 로봇에게 시키는 곳. 둘 가운데 하나를 씀<br>**자동 장면**(8.2): `python3 tools/human_check.py h1`<br>**직접 명령**(8.4): `ros2 run home_robot command_input --mic` | 자동 장면은 끝나면 `결과:`<br>직접 명령은 `명령>` |
| 5 | `ros2 run home_robot person_keys` | `사람 모형을 기다리는 중`이 사라지고 사람의 좌표가 나옴 |

- **터미널 4의 자동 장면**은 `python3 tools/human_check.py` 뒤에 장면 이름을 붙입니다. `h1`이면 머리 높이 안내입니다. 이름은 [8.2의 표](#82-찍는-순서)에 있고, 끝나면 다음 명령을 넣을 수 있습니다.
- **터미널 4의 직접 명령**은 한 번 켜 두고 `명령>` 뒤에 `주방까지 안내해 줘`처럼 적거나, Enter를 누르고 말합니다. 자동 장면으로 돌아가려면 `끝`을 입력합니다.
- **터미널 5**는 그 창을 누른 상태에서 방향키로 사람을 움직입니다. `f` 로봇을 따라 걷기, `Space` 멈추기, `s` 침대 옆에 서기, `l` 눕기입니다. **자동 장면이 도는 동안에는 누르지 않습니다.** 자동 장면도 같은 사람을 움직이므로 서로 엉킵니다.


- [ ] 다른 무거운 프로그램(게임, 영상 편집, 다른 시뮬레이션)을 끕니다. 노트북은 전원을 연결합니다.
- [ ] 화면 왼쪽에 상황판(8095), 오른쪽에 Gazebo를 둡니다. 터미널 4는 명령이 읽히게 글자를 키워 아래쪽에 두고, 터미널 5는 녹화 영역 밖에 둡니다.
- [ ] Windows 알림을 끕니다(`Win+N` → 방해 금지). 메신저나 다른 알림이 영상에 찍히지 않게 합니다.
- [ ] PC 소리를 켭니다. 로봇의 말이 Windows 음성으로 나옵니다.
- [ ] **`python3 tools/human_check.py h1`을 한 번 돌려 봅니다.** 첫 명령은 LLM을 불러오느라 늦으므로 찍기 전에 미리 풀어 둡니다.

**녹화하기 (Windows 11 캡처 도구)**
1. `Win+Shift+R`을 누르고, 상황판, Gazebo, 터미널 4가 모두 들어오게 영역을 끕니다.
2. 소리는 장면에 따라 고릅니다. 로봇의 말은 시스템 오디오로, 우리 목소리는 마이크로 들어갑니다.

   | 찍는 것 | 시스템 오디오 | 마이크 |
   |---|---|---|
   | 자동 장면(8.2). 명령은 글자로 들어감 | 켬 | 끔 (나레이션은 편집할 때 넣음) |
   | **마이크로 명령하는 모습(8.4)** | 켬 | **켬** |

3. 시작을 누르고 2초 뒤에 터미널 4에 명령을 넣습니다. `결과:`(마이크 장면이면 로봇의 보고)가 나오고 2초 뒤에 멈춥니다.
4. 먼저 10초만 찍어서 로봇 소리(마이크 장면이면 내 목소리도)가 들어갔는지, 글자가 읽히는지 봅니다.

### 8.2 찍는 순서
**장면마다 파일을 따로** 찍습니다. 잘 안 된 장면만 다시 찍으면 됩니다. 장면이 시작될 때 로봇과 사람이 제자리로 순간 이동하는 것은 정상이고, 편집에서 잘라 냅니다.

| 순서 | 터미널 4에 넣을 것 | 걸린 시간 | 보일 것 | 3분 영상에 남길 부분 |
|---|---|---|---|---|
| 1. 아침 비서 | `python3 tools/human_check.py w1` | 2분 37초 | 깨우고, 일어선 것을 확인하고, 일정을 말한 뒤 약통을 가져옴 | 깨우기, 일정, 건네주기 (50초) |
| 2. 머리 높이 안내 | `python3 tools/human_check.py h1` | 40초 | 매달린 등을 보고 길을 바꿈. 상황판에 상상 속 길과 ✕ | 자르지 않고 전부 (40초) |
| 3. 가져다주기 | `python3 tools/human_check.py f1` | 1분 44초 | 작업대에서 컵을 집어 와 사람에게 내밂 | 1번에 비슷한 장면이 있어 뺌 |
| 4. 갑자기 나타난 상자 | `python3 tools/human_check.py s2` | 1분 34초 | 달리던 로봇 앞에 상자가 나타나도 닿지 않고 비켜 감 (두 번) | 시간이 남으면 한 번만 (10초) |
| 5. 멈춤과 거절 | `python3 tools/human_check.py s1 s3` | 1분 3초 | "멈춰"와 비상정지에 바로 섬. "저기로 가"는 되묻고, "옥상으로 가 줘"는 거절 | 시간이 남으면 "멈춰"만 (10초) |
| 6. 화재 | `python3 tools/human_check.py b1` | 4분 28초 | 경보 → 사람 대피 → 소화기 → 끄기 → 다시 붙는지 확인 | 경보, 대피, 끄기 (1분) |

- **화재는 마지막에 찍습니다.** 다시 찍으려면 터미널 1, 2를 껐다 켜야 합니다([8.6](#86-잘-안-될-때)).
- 걸린 시간은 2027-01-01에 화면 없이(`gui:=true` 없이) 이 순서로 돌려 잰 것입니다. 할 때마다 10~20초쯤 달라지고, 화면을 켜고 녹화하면 더 걸릴 수 있습니다.

### 8.3 장면마다 넣을 나레이션
화면 길이에 맞춰 줄여 읽습니다. 시각까지 맞춘 2분 44초짜리 예시는 [나레이션 대본](나레이션_대본_사람형로봇.md)에 있습니다.

**1. 아침 비서**
> "깨워 달라고 하면 침대로 가서 깨웁니다. 일어났다는 대답은 믿지 않고, 침대 옆에 선 다리를 8초 동안 확인합니다. 일어나면 오늘 일정과 집 온도를 알려 주고, 아침 약이 있으니 가져다드릴지 묻습니다. 손이 빈 것을 확인해야 일이 끝납니다."

**2. 머리 높이 안내**
> "키 작은 로봇은 이 등을 모르고 그 밑으로 사람을 데려갑니다. 이 로봇은 머리 센서로 봅니다. 화면의 가는 선은 움직이기 전에 머릿속으로 200번 가 본 길이고, ✕는 상상 속에서 부딪힌 자리입니다."

녹화를 멈추지 않고 **이유도 물어보면** 좋습니다. 터미널 4에서 명령 입력을 켜고 `왜 그 길로 갔어?`를 넣은 뒤, 답을 들으면 `Ctrl+C`로 끕니다.
```bash
ros2 run home_robot command_input
```
> 로봇의 대답 예: "비켜 가는 길을 골랐어요. 머릿속으로 200번 가 보니 191번 잘 갔어요. 빠른 길은 200번 실패했는데, 주로 사람이 머리를 부딪힘이었어요." (숫자는 할 때마다 조금 다릅니다)

**3. 가져다주기**
> "말로 시키면 주방 작업대로 가서 손으로 집어 옵니다. 사람 앞에서 내밀고, 받았다고 하면 손이 정말 비었는지 확인합니다."

**4. 갑자기 나타난 상자**
> "달리는 로봇 앞 90 cm에 상자를 갑자기 놓았습니다. 멈추거나 비키는 판단은 언어모델을 거치지 않습니다."

**5. 멈춤과 거절**
> "멈추라고 하면 0.5초 안에 서고, 재개라고 할 때까지 움직이지 않습니다. 모르는 곳은 되묻고, 못 하는 일은 이유를 말하며 거절합니다."

**6. 화재** (경보가 울리기 전은 불이 자라고 온도가 오르는 시간이라 편집에서 줄입니다)
> "가스레인지에 불이 났습니다. 로봇은 카메라가 아니라 방 온도가 오르는 빠르기로 알아챕니다. 1분에 8.3도보다 빠르게 오르거나 57도를 넘으면 경보입니다. 요리하는 열에는 울리지 않습니다."
>
> (경보) "소화기보다 사람이 먼저입니다. 따라오는지 보면서 집 밖으로 데리고 나갑니다."
>
> (소화기) "로봇만 다시 들어가 가장 뜨거운 곳을 겨눕니다. 끈 뒤에도 12초 동안 다시 붙는지 봅니다. 불이 너무 크면 들어가지 않습니다. 119 신고는 모의이고 실제로 전화하지 않습니다."

### 8.4 직접 말로 시키는 모습 찍기
정해진 장면 말고 우리가 명령을 넣는 모습도 짧게 넣으면, 미리 짜 둔 움직임이 아니라는 것이 보입니다.
터미널 4에서 명령 입력을 켭니다. 처음이면 [3장](#3-기본-로봇-실행)의 마이크 준비를 먼저 합니다.
```bash
ros2 run home_robot command_input --mic      # 키보드로만 하려면 --mic를 뺌
```
**마이크로 명령하는 모습을 찍을 때**
- 캡처 도구의 **마이크도 켭니다.** `--mic`는 로봇이 듣는 것이고, 영상에 목소리를 담는 것은 캡처 도구라서 둘 다 켜야 합니다.
- **이어폰을 씁니다.** 스피커로 들으면 로봇의 말이 마이크로도 들어가 영상에서 두 번 겹쳐 들립니다.
- Enter를 누르고 `듣고 있습니다`가 나오면 8초 안에 한 문장으로 말합니다. "멈춰"는 Enter 없이도 듣습니다.
- 화면에 나오는 `[들은 말]` 줄이 보이게 찍으면 로봇이 알아들은 말을 함께 보여 줄 수 있습니다.
- 이때는 말하면서 나레이션을 하지 않습니다. 설명은 편집할 때 넣습니다.

| 추천하는 말 | 결과 |
|---|---|
| `침실로 가 줘`, `거실 청소해 줘` | 이동하고, 도착이나 경로를 확인한 뒤 보고 |
| `지금 몇 시야?` (이동하는 중에도) | 멈추지 않고 날짜와 시각을 말함. `CAPSTONE_CLOCK=07:00`으로 켰으면 7시부터 센 시각 |
| `지금 어디야?`, `집 온도 어때?`, `오늘 일정 알려 줘` | 말로 대답 |
| `피아노 옮겨 줘`, `옥상으로 가 줘` | 거절하고 이유를 말함 |
| 이동 중 `멈춰` → `재개` | 바로 서고, 정지를 풂. 하던 일은 다시 시켜야 함 |

**안내와 따라가기 찍기**: 사람 모형이 로봇 가까이에 있어야 하므로 터미널 5를 함께 씁니다.
1. 터미널 5에서 `f`를 누릅니다. 사람이 로봇 옆까지 걸어오고, 그 뒤로는 로봇을 계속 따라 걷습니다.
2. **안내**: 터미널 4에서 `주방까지 안내해 줘`라고 시킵니다.
3. **따라가기**: 터미널 5에서 `Space`로 사람을 세우고, 터미널 4에서 `나 따라와`라고 시킨 뒤, 터미널 5에서 방향키로 걷습니다. `됐어`라고 하면 끝납니다.

### 8.5 편집하고 발표에서 틀기
- [ ] 제출하는 영상은 **2~3분이고 나레이션 녹음이 꼭 있어야** 합니다. 녹음하는 방법은 [기존 대본](나레이션_대본.md) 아래쪽에 있습니다.
- [ ] 첫 화면에 **"Gazebo 시뮬레이션"** 이라고 적습니다.
- [ ] 빠르게 돌린 부분에는 **배속을 적습니다**(예: `4배속`). 여러 번 찍은 것을 이었으면 그것도 적습니다.
- [ ] 잘라도 되는 것은 이동과 기다림입니다. 로봇이 실패하거나 다시 시도한 것을 잘라 내고 한 번에 된 것처럼 말하지 않습니다.
- [ ] 발표자료에 넣을 때는 PowerPoint의 삽입 → 비디오 → 이 디바이스를 씁니다. [사람형 발표자료](발표자료_사람형로봇.pptx)는 5쪽에서 영상을 틉니다. 발표장 PC에서 소리까지 미리 확인하고, 영상 파일도 USB에 따로 담아 갑니다.

질문에 대비해 아래 장면도 찍어 두면 답하면서 바로 틀 수 있습니다. 불이나 요리 장면을 찍은 뒤에는 집이 더워져 있으니, 다음 불/요리 장면 전에 터미널 1, 2를 다시 켭니다.

| 질문 | 찍을 명령 | 볼 것 |
|---|---|---|
| "선반이나 찬장도 피하나요?" | `python3 tools/human_check.py h2` | 벽에서 튀어나온 선반을 비켜 안내 |
| "사람이 길을 막으면요?" | `python3 tools/human_check.py p1` | 비켜 달라고 하고 기다렸다가 지나감 |
| "요리할 때도 울리나요?" | `python3 tools/human_check.py c1` | 요리하는 열에는 경보가 없고, 불났다고 하면 가서 보고 아니라고 함 (4분 안팎) |
| "일하던 중에 불이 나면요?" | `python3 tools/human_check.py b2` | 하던 일을 멈추고 대응 (5분 안팎) |
| "성공률은요?" | (영상 없음) | 처음 보는 상황 60개 가운데 57개. [평가 결과](평가_결과.md) |

### 8.6 잘 안 될 때

| 증상 | 할 일 |
|---|---|
| 장면이 중간에 꼬임 | 터미널 4에서 `Ctrl+C` → 명령 입력을 켜고 `멈춰`, `재개` → 장면을 다시 실행 |
| 안내 장면을 끊은 뒤 등이 남아 있음 | `ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: lamp}"` |
| 불 장면을 끊었거나 다시 찍어야 함 | 터미널 1, 2를 껐다가 다시 켭니다(20초 안팎). 그대로 다시 하면 집이 아직 더워 경보가 늦고, 로봇이 "불이 커서 끌 수 없다"며 대피만 시킬 수 있습니다 |
| 말로 시킨 `컵 가져다줘`를 두 번째 할 때 "팔이 컵에 닿지 않는다" | 앞에서 건네준 컵이 작업대에 없는 것입니다. `ros2 topic pub --once /arm/request std_msgs/msg/String "data: '{\"id\": \"r\", \"cmd\": \"restock\"}'"`으로 물건을 제자리에 돌려놓습니다 (자동 장면은 스스로 돌려놓음) |
| 1분 넘게 아무 반응이 없음 | 터미널 2에 오류가 있는지 보고, 터미널 1, 2를 다시 켠 뒤 그 장면만 다시 찍음 |
| 영상에 로봇 소리가 없음 | 캡처 도구에서 시스템 오디오를 켰는지 확인. 소리 없이 찍혔으면 나레이션으로 설명 |
| 영상에 내 목소리가 없음 | 캡처 도구에서 마이크를 켰는지, 로봇이 쓰는 것과 같은 마이크를 골랐는지 확인 |
| 화면이 끊기고 로봇이 느림 | 터미널 1을 `gui:=true` 없이 다시 켜고 상황판만 찍음. 그래도 느리면 편집에서 배속을 올리고 배속을 적음 |
| 로봇이 어떤 명령에도 안 움직임 | `지금 어디야?`로 이유를 보고 `재개` |

처음부터 다시 할 때는 터미널 5(`q`) → 4 → 3 → 2 → 1 순서로 `Ctrl+C`를 누르고, 8.1의 표대로 다시 켭니다.
