# Runbook: 설치부터 재현, 문제 해결까지

처음 보는 사람이 이 문서만 보고 설치하고, 로봇을 움직여 보고, 보고서의 수치를 다시 낼 수 있게 적었습니다.
명령은 따로 적지 않으면 모두 **WSL Ubuntu 터미널**에서, `캡스톤` 폴더(README.md가 있는 곳)를 기준으로 실행합니다.

| 하려는 일 | 볼 곳 |
|---|---|
| **바로 실행하기** (설치를 마친 PC) | **[3. 실행 명령](#3-실행-명령)** |
| 로봇에게 무슨 말을 할지, 화면과 키 보는 법 | [4. 로봇에게 할 말과 사용법](#4-로봇에게-할-말과-사용법) |
| 처음 설치하기 | [1. 환경](#1-환경), [2. 설치](#2-설치-처음-한-번) |
| 보고서의 숫자 다시 내기 | [5. 자동 점검과 수치 재현](#5-자동-점검과-수치-재현) |
| 안 될 때 | [6. 문제 해결](#6-문제-해결) |
| 장소, 사람 키, 일정, 모델 바꾸기 | [7. 설정 바꾸기](#7-설정-바꾸기) |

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

## 3. 실행 명령
**터미널에 칠 명령만** 모았습니다. 로봇에게 할 말과 자세한 사용법은 [4장](#4-로봇에게-할-말과-사용법)에 있습니다.
**[3.1](#31-새-터미널마다-먼저) → [3.2](#32-사람형-돌봄-로봇) 차례로 하면 로봇이 켜집니다.** 나머지는 필요할 때 봅니다.

| 하려는 것 | 볼 곳 |
|---|---|
| **사람형 돌봄 로봇 켜기** (명령 입력, 상황판, 실시간 그래프까지) | [3.1](#31-새-터미널마다-먼저), [3.2](#32-사람형-돌봄-로봇) |
| 사람과 불을 정해진 대로 움직이기 | [3.3](#33-사람과-불을-명령으로-움직이기) |
| 멈추기, 끝내기, 소리 끄기 | [3.4](#34-멈추기-끝내기-옵션) |
| (참고) 기본 로봇 켜기 | [3.5](#35-참고-기본-로봇-켜기) |

### 3.1 새 터미널마다 먼저
터미널을 새로 열 때마다 이 두 줄을 먼저 넣습니다. 빠뜨리면 `Package 'home_robot' not found`가 나오거나 명령이 로봇에 닿지 않습니다.
```bash
cd <캡스톤 폴더>          # tools 폴더가 있는 곳. 팀 공통: cd ~/ND1-CapStone
source ~/capstone_ws/install/setup.bash && export ROS_DOMAIN_ID=30
```
- 시뮬레이션은 한 번에 하나만 켭니다. 다른 로봇으로 바꾸려면 [끝내기](#34-멈추기-끝내기-옵션)를 먼저 합니다.
- 터미널 1에서 **준비된 표시가 나온 뒤에** 터미널 2를 켭니다.

### 3.2 사람형 돌봄 로봇
처음 한 번: `bash tools/setup_home.sh`, `bash tools/setup_arm.sh`, `bash tools/setup_voice.sh`(마이크), `cd ~/capstone_ws && colcon build --symlink-install`

| 터미널 | 명령 | 준비된 표시 |
|---|---|---|
| 1 | `bash tools/ollama_start.sh` | `Ollama 이미 실행 중` 또는 버전 출력 |
| 1 | `ros2 launch home_robot human.launch.py gui:=true` | `Managed nodes are active`가 두 번 |
| 2 | `ros2 launch home_robot app.launch.py robot:=human` | `안전 감시 시작`, `에이전트 시작` |
| 3 | `ros2 run home_robot command_input --mic` | `마이크 준비됨`, `명령>` → 글자로 쓰거나 말로 명령. [할 말](#4-로봇에게-할-말과-사용법) |
| 4 | `ros2 run home_robot stage` | 브라우저의 http://localhost:8095 에 집과 로봇이 나옴 |
| 5 | `ros2 run home_robot person_keys` | 사람의 좌표가 나옴 → [방향키로 사람 움직이기](#44-방향키로-사람-움직이기) |
| 6 | `ros2 run home_robot monitor` | 브라우저의 http://localhost:8090 에 실시간 그래프가 나옴 → [그래프 읽는 법](#45-실시간-그래프-읽기) |

- 1~3은 꼭 켜고, 4~6은 필요한 것만 켭니다.
- **명령은 터미널 3 한 곳에서** 합니다. 글자로 쓰고 Enter를 누르거나, 빈 줄에서 Enter를 누르고 말합니다([마이크로 말하기](#43-마이크로-말하기)). 마이크가 없거나 준비되지 않았으면 안내가 나오고 키보드로 계속 쓸 수 있습니다. 마이크만 시험하기: `python3 tools/mic_check.py`(로봇 없이 됨)
- 집의 모습은 [미리보기](home_미리보기.jpg)에 있습니다.
- 불을 내는 명령은 [3.3](#33-사람과-불을-명령으로-움직이기)에 있습니다.
- 로봇이 보는 화면도 상황판에 나오게 하려면 터미널 1의 `ros2 launch` 명령 끝에 `camera:=true`를 붙입니다. PC가 버거우면 뺍니다.
- **아침 장면을 다른 시간에 보여 주려면** 터미널 2와 4를 켜기 전에 두 곳 모두 `export CAPSTONE_CLOCK=07:00`을 입력합니다. 로봇이 켠 때를 오전 7시로 압니다.

### 3.3 사람과 불을 명령으로 움직이기
정해진 자리에 세우거나 불을 낼 때 씁니다. 새 터미널에 이 두 줄을 먼저 붙여 넣습니다.
```bash
p()    { ros2 topic pub --once /sim/person std_msgs/msg/String "data: '$1'"; }
fire() { ros2 topic pub --once /sim/fire   std_msgs/msg/String "data: '$1'"; }
```

| 사람 (모든 로봇) | |
|---|---|
| `p stand` / `p lie` | 침대 옆에 일어섬 / 다시 누움 |
| `p follow` / `p wait` | 로봇을 따라 걸음 / 그 자리에 멈춤 |
| `p fall` | 그 자리에 말없이 쓰러짐. `p wait`로 일어남 |
| `p "at -2.8 -1.5"` | 그 자리에 세움. **사람형 로봇**의 시작 자리(충전소, (-2.0, -1.5))에서 0.8 m 뒤 |
| `p "at -2.8 -0.5"` | 그 자리에 세움. **기본 로봇**의 시작 자리 (-2.0, -0.5)에서 0.8 m 뒤 |

| 불 (사람형 로봇만) | |
|---|---|
| `fire "start stove medium"` | 가스레인지 불. 빠르기는 `slow`, `medium`, `fast` |
| `fire "start outlet medium"` | 거실 콘센트 불 |
| `fire "cook 3"` | 요리하는 열 3 kW (불이 아님) |
| `fire "valve off"` / `fire "valve on"` | 소화기 밸브를 고장 냄 / 고침. 고장이면 로봇은 불에 다가가지 않고 사람만 대피시킴 |
| `fire empty` | 소화기를 비움 |
| `fire clear` | 처음으로 |

불은 시뮬레이션을 켠 뒤 **30초쯤 지나서** 냅니다. 온도 센서가 평소 온도를 배우는 시간입니다.

### 3.4 멈추기, 끝내기, 옵션

| 하려는 것 | 명령 |
|---|---|
| 로봇 멈추기 | 터미널 3에 `멈춰`, 다시 움직이려면 `재개` |
| **비상정지** (키보드 입력이 안 될 때) | `ros2 topic pub --once /robot/estop std_msgs/msg/Empty` |
| 끝내기 | 번호가 큰 터미널부터 1까지 차례로 `Ctrl+C` |
| 목소리 끄기 | 터미널 2의 명령 앞에 `CAPSTONE_MUTE=1`을 붙임. 예: `CAPSTONE_MUTE=1 ros2 launch home_robot app.launch.py robot:=human` |
| PC가 버거울 때 | 터미널 1의 명령에서 `gui:=true`를 뺌. 훨씬 가벼움 |

### 3.5 (참고) 기본 로봇 켜기
[평가 결과 2장](평가_결과.md#2-기본-로봇-burger)의 기본 로봇(TurtleBot3 burger)을 볼 때만 씁니다. 사람형 로봇을 켜 두었으면 [끝내기](#34-멈추기-끝내기-옵션)를 먼저 하고, 터미널마다 [3.1](#31-새-터미널마다-먼저)의 두 줄을 넣습니다.

| 터미널 | 명령 | 준비된 표시 |
|---|---|---|
| 1 | `bash tools/ollama_start.sh` | `Ollama 이미 실행 중` 또는 버전 출력 |
| 1 | `ros2 launch home_robot sim.launch.py gui:=true assist:=true` | `Managed nodes are active`가 두 번 (약 40초) |
| 2 | `ros2 launch home_robot app.launch.py` | `안전 감시 시작`, `에이전트 시작` |
| 3 | `ros2 run home_robot command_input --mic` | `명령>` → [4.1](#41-이동과-멈춤)과 [4.2](#42-돌보기)에서 **둘 다**라고 적힌 말 |

터미널 1의 `ros2 launch` 명령에 붙이거나 빼는 옵션입니다.

| 옵션 | 하는 일 | 처음 한 번 |
|---|---|---|
| `assist:=true` | 침대와 사람 모형. 깨우기, 안내, 따라가기에 필요. 이동만 볼 때는 뺌 | |
| `arm:=true` | 주방 작업대의 로봇 팔. 물건 배달에 필요 | `bash tools/setup_arm.sh` |
| `world:=home` | 마당이 있는 집. 빼면 기본 집(house) | `bash tools/setup_home.sh` |
| `rviz:=true` | 지도와 LiDAR까지 보기 | |

- 방향키로 사람 움직이기(`assist:=true`일 때)와 실시간 그래프는 [3.2](#32-사람형-돌봄-로봇)의 터미널 5, 6과 같은 명령입니다. 상황판은 사람형 전용입니다.
- 처음 한 번의 명령을 실행했으면 `cd ~/capstone_ws && colcon build --symlink-install`도 합니다.
- 평가 결과의 기본 로봇 수치는 기본 집(house)에서 잰 것입니다. [5장](#5-자동-점검과-수치-재현)의 점검 명령은 시뮬레이션을 스스로 켜므로 이 표와 상관없이 씁니다. 마당이 있는 집에서 점검하려면 앞에 `CAPSTONE_WORLD=home`을 붙입니다.

## 4. 로봇에게 할 말과 사용법
여기 적은 말은 **`명령>`이 나온 터미널 3**에 글자로 쓰거나 말로 합니다. 다른 터미널에 치면 안 됩니다. `p`, `fire`로 시작하는 것만 터미널 명령이고, [3.3](#33-사람과-불을-명령으로-움직이기)에서 준비합니다.

### 4.1 이동과 멈춤

| 입력 | 기대 결과 |
|---|---|
| `주방으로 가 줘` | 이동한 뒤 `완료: 주방 도착을 확인했어요.` |
| `거실로 가 줘` 이동 중 `멈춰` | 바로 정지하고, 다른 명령을 해도 움직이지 않음. `재개`라고 하면 풀림 |
| `저기로 가` | `어디로 갈까요?`라고 되물음. `주방`이라고 답하면 이동 |
| `옥상으로 가 줘` | `거부: 장소 목록에 없는 곳이다.` 움직이지 않음 |
| `집 한 바퀴 돌아 줘` | 거실, 주방, 침실을 차례로 지남 (2분 남짓) |
| `지금 몇 시야?`, `오늘 며칠이야?`, `지금 아침이야 저녁이야?` | "지금은 1월 1일 금요일, 오후 3시 42분이에요." 일하는 중이나 멈춰 있을 때도 바로 대답함 |

이 표의 말은 두 로봇이 모두 알아듣습니다. 일을 시키면 로봇이 "네, 리모컨 가져다드릴게요."처럼 먼저 대답하고 움직입니다. 로봇의 말은 Windows의 한국어 음성으로도 나옵니다.

### 4.2 돌보기
사람은 처음에 침대에 누워 있습니다. 기능 설명은 [사람형 로봇](사람형_로봇.md)에 있습니다.

| 입력 | 기대 결과 | 로봇 |
|---|---|---|
| `3분 뒤에 깨워 줘` → `p stand` | 지금 있는 곳에서 침실까지 걸리는 시간을 셈해, 알람 10초쯤 전에 침대 옆에 닿게 출발함. 시각이 되면 말로 깨우고, 사람이 일어선 것을 확인한 뒤 인사와 일정을 말함. 안 일어나면 6번까지 점점 크게 깨움. 사람형은 집 온도도 말하고, 일정에 약이 있으면 가져다줄지 물음 | 둘 다 |
| `나 이제 잘게, 7시에 깨워 줘` | 알람을 맞추고 "안녕히 주무세요."라고 한 번 말한 뒤 충전소로 가서 기다림. 깨울 때가 되면 침실까지 걸리는 시간을 셈해 미리 출발함. 시각 없이 `이제 잘게`라고만 하면 맞춰 둔 알람을 알려 줌. 충전소에 다녀올 틈이 없을 만큼 알람이 가까우면 그 자리에서 기다림 | 둘 다 |
| `주방까지 안내해 줘` → `p follow` | 앞장서 가며 도는 곳과 앞의 물건을 말로 알림. 사람이 뒤처지면 멈춰서 기다림. 사람형은 머리 높이의 물건도 알리고 비켜 감 | 둘 다 |
| `나 따라와` → `됐어` | 사람을 1 m쯤 뒤에서 따라다님. 사람이 가까이에 보여야 시작함 | 둘 다 |
| `주변에 뭐가 있어?` | 사람과 물건을 "한 시 방향 1.1미터"처럼 말함 | 둘 다 |
| `오늘 일정 알려 줘` | `home_robot/config/schedule.yaml`의 일정을 말함 | 둘 다 |
| `컵 가져다줘` → `받았어` | 작업대에서 손으로 집어 와 내밀고, 손이 빈 것을 확인함. `리모컨`도 됨. 기본 로봇은 작업대의 팔이 쟁반에 실어 줌(`arm:=true`) | 둘 다 |
| `침실로 약통 갖다줘` | 부른 자리가 아니라 말한 곳으로 가져감. 사람형은 물컵도 함께 가져와 `받았어`를 두 번 기다림 | 둘 다 |
| `약 가져다줘` → `받았어` → `받았어` | 뚜껑 있는 약통은 팔 옆 받침에 싣고, 물컵은 손에 똑바로 들고 한 번에 가져옴. 물컵을 먼저, 그다음 약통을 내밂. 4시간 안에 또 달라고 하면 먼저 되물음 | 사람형 |
| `p fall` (말없이 쓰러짐) | 바닥에 누운 몸을 알아채고 곁으로 가서 세 번 물음. 대답이 없으면 119 신고(모의)를 화면에 띄우고 곁에서 기다림. `괜찮아`라고 하면 그만둠. `p wait`로 일으킴 | 사람형 |
| `넘어졌어 도와줘` | 하던 일을 멈추고 곁으로 가서 괜찮은지 물음. 대답이 없거나 다쳤다고 하면 위와 같이 신고(모의) | 사람형 |
| `할머니 잘 계신지 보고 와 줘` | 방마다 돌며 확인. 침대에 누워 있으면 깨우지 않고 나옴 | 사람형 |
| `왜 그 길로 갔어?` | 예행연습 결과로 이유를 말함 | 사람형 |
| `집 온도 어때?` | 방마다 온도를 말함 | 사람형 |
| `불이야` 또는 `fire "start stove medium"` | 경보 → 119 신고(모의) → 예행연습 → 대피 안내 → 소화기 → 끄기 → 다시 붙는지 확인 → 소화기를 제자리에 둠 → 사람에게 가서 상황 설명 | 사람형 |
| `화장실로 가 줘` | 문 안의 젖은 바닥에서 0.12 m/s로 늦춤. 안내일 때는 미끄럽다고 알리고 문 앞에서 기다림 | 사람형 |

- 보통 빠르기의 불은 1분 안팎 뒤에 경보가 울립니다.
- 119 신고와 보호자 알림은 `[모의]`라고 화면에 적기만 하고 **실제로 전화하지 않습니다.** 신고할 때는 시연용이라고 말로도 알립니다.
- 다른 일을 하는 중에 한 부탁은 적어 두었다가 그 일을 마친 뒤에 합니다.
- 낮(9~21시)에 1시간 동안 아무도 못 보면 시키지 않아도 집을 돌며 안부를 확인합니다. 끄거나 바꾸기: [7장](#7-설정-바꾸기)의 `checkin`.
- 쓰러진 사람은 식탁과 의자에서 떨어진 바닥에서 시험합니다. 가구 밑에 가려지거나 웅크린 몸은 놓칠 수 있습니다.
- 로봇이 말하는 시각은 PC 시계를 따릅니다. `CAPSTONE_CLOCK=07:00`으로 켰으면 그때를 7시로 친 시각을 말합니다.
- **상황판(8095)**은 로봇의 판단을 한눈에 보는 화면입니다. 집을 위에서 본 그림에 로봇, 사람, 예행연습의 상상 속 길, 머리 높이 물건, 방 온도, 불이 나옵니다. 보기만 하고 로봇에는 아무것도 보내지 않습니다.

### 4.3 마이크로 말하기
터미널 3의 명령 입력은 키보드와 마이크를 둘 다 받습니다. 처음 한 번 `bash tools/setup_voice.sh`를 실행해 둡니다.
- 이동·청소 같은 명령: Enter를 누르고 8초 안에 말합니다. Enter 없이 한 말은 로봇에 보내지 않습니다.
- 잘못 들은 말은 아는 명령과 비교해 고쳐서 보냅니다(`[들은 말] 주방우로 가 저  -> 주방으로 가 줘`). 애매하면 `'주방으로 가 줘'가 맞나요?`라고 묻습니다. 맞으면 15초 안에 Enter를 누르거나 "응"이라고 하고, 아니면 바로 다시 말합니다.
- `멈춰`, `그만해`, `정지`: Enter 없이도 듣고 바로 보냅니다. 말이 끝난 것을 확인하고 인식하느라 말이 끝난 뒤 0.7초쯤 걸리므로, 급하면 키보드나 비상정지를 씁니다.
- 음성 인식은 PC 안에서만 하고 녹음은 저장하지 않습니다. 짧은 `재개`는 잘못 들을 때가 많으니 안 되면 키보드로 입력합니다.

### 4.4 방향키로 사람 움직이기
`person_keys`를 켠 터미널 창을 누른 상태에서 키를 누릅니다.

| 키 | 동작 |
|---|---|
| `↑` `↓` `←` `→` | 누르고 있는 동안 걷고, 떼면 멈춤. 벽·가구와 로봇 앞에서는 스스로 멈춤 |
| `Space` | 멈추기 |
| `f` | 벽과 가구를 돌아 로봇에게 걸어간 뒤, 로봇이 지나간 자리를 따라 걸음 |
| `s` / `l` | 침대 옆에 서기 / 눕기 |
| `x` | 그 자리에 쓰러지기 (사람형 로봇이 알아챔). 방향키나 `Space`를 누르면 일어남 |
| `+` / `-` | 빠르게 / 느리게 |
| `r` | 방향키를 90도 돌리기 |
| `q` | 끝내기 |

Gazebo를 처음 켠 화면을 기준으로 위아래와 좌우가 맞습니다(기본 집과 새 집 모두). 마우스로 화면을 돌려 놓았으면 `r`로 맞춥니다.

### 4.5 실시간 그래프 읽기
`monitor`를 켜고 Windows 브라우저에서 http://localhost:8090 을 엽니다.

| 그래프 | 알 수 있는 것 |
|---|---|
| 속도 | 명령한 속도, 로봇이 잰 속도, 실제 속도. 로봇이 잰 값만 크면 헛돌고 있는 것. 사람형 로봇은 **지금 낼 수 있는 속도**가 점선으로, 그렇게 정한 까닭이 글로 나오고, 젖은 바닥에 있는 동안은 빗금 띠가 깔림 |
| 안전 상태 | 정상, 주의(감속), 정지, 고장이 언제 얼마나 이어졌는지. 마우스를 올리면 이유가 나옴 |
| 앞 장애물까지 거리 | 사람형 로봇은 0.6 m 안이면 감속, 0.36 m 안이면 정지. 기본 로봇은 0.5 m, 0.3 m이고, 화면의 선은 기본 로봇 기준으로 그려짐 |
| 충격 가속도 | 기준(20 m/s², 바퀴 명령이 바뀌는 중에는 32)을 넘으면 충돌로 보고 정지. 스스로 속도를 줄인 뒤 0.5초 동안은 판정하지 않아 기준선이 끊김 |
| 위치 추정 오차 | 로봇이 생각하는 자리(AMCL)와 실제 자리의 거리 |
| 사람과의 거리 | 안내·따라가기에서 얼마나 벌어지는지 (`assist:=true`일 때) |
| 미끄러짐 | 바퀴와 자이로로 잰 회전 속도의 차이와 3σ 기준 |
| LLM 응답 시간 | 명령을 이해하거나 다시 계획하는 데 걸린 시간과 토큰 수, 최근 20번. 화재·시각처럼 LLM 없이 바로 알아듣는 말은 막대가 생기지 않음 |

![화장실에서 나오는 동안의 속도 그래프](그림/그래프_화장실.jpg)

- 그래프 위의 ■ ▲ ●는 정지, 감속, 풀림이 일어난 때입니다. 그래프에 마우스를 올리면 그때의 값과 지도 위의 자리가 나옵니다.
- `CSV 저장`은 최근 1시간의 값(1초에 10번)을 엑셀에서 열 수 있는 파일로 내려받습니다. monitor를 끄면 기억한 값은 사라집니다.
- '실제' 값은 시뮬레이터의 정답(`/ground_truth`)입니다. 시뮬레이션 빠르기가 0.9배보다 낮을 때 잰 값은 믿지 않는 것이 좋습니다.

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

**사람형 로봇**

| 하려는 일 | 명령 | 결과 위치 |
|---|---|---|
| 19가지 점검(배달, 머리 높이 안내, 깨우기, 불, 소화기 고장, 요리, 온도, 예행연습, 길 막은 사람, 멈춤, 갑자기 나타난 상자, 거절, 약과 물, 쓰러짐) | `bash tools/run_human.sh` | 화면 요약, `logs/s41~s55/human.txt` |
| 젖은 바닥 2가지(화장실에 다녀오기, 화장실까지 안내) | `bash tools/run_human.sh "k1 k2"` | 화면 요약, `logs/s41/human.txt` |
| 따라가기, 말한 곳으로 배달, 주변 설명과 일정 | `bash tools/run_human.sh "f2" "f3" "l1"` | 화면 요약, `logs/s41~s43/human.txt` |
| 처음 보는 상황 30개 평가 | `bash tools/run_human_eval.sh 208` | 화면 요약, `logs/human_eval/` |
| 위 평가의 그림과 요약 | `python tools/human_eval.py plot 시드 시드 …` | `results/human_eval.png`, `results/human_eval.json` |
| 예행연습의 예상과 실제 비교 | `python tools/human_experiments.py real` | `results/h4_rehearsal.png` |
| 기능의 흐름만 ROS 없이 | `python3 tools/human_offline.py` | 화면 요약 (30초 안팎) |
| 실험 H-E1~H-E4와 그림 | `python3 tools/human_experiments.py` | `results/human.json`, `results/h1~h4*.png` |
| 영상 (3인칭 화면과 상황판) | `bash tools/run_film.sh 61 8095 f1 h1`, 이어 붙이기는 `tools/cut_film.py` | `logs/s61/film.mp4` |

- 사람형 로봇을 [3.2](#32-사람형-돌봄-로봇)로 켜 둔 채 장면 하나만 화면으로 보기: `python3 tools/human_check.py h1`. 장면 이름은 그 파일의 첫머리에 있습니다(`w1` 깨우기, `h1` 머리 높이 안내, `f1` 가져다주기, `d1` 쓰러짐, `b1` 화재).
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
| `안내할 사람이 보이지 않는다` | 로봇 가까이에 사람 모형이 없음 | `assist:=true`로 켰는지 확인하고 사람을 로봇 옆에 세움([3.3](#33-사람과-불을-명령으로-움직이기)의 `p` 명령) |
| 상황판에 `로봇을 기다리는 중`만 나옴 | stage와 시뮬레이션의 `ROS_DOMAIN_ID`가 다르거나 터미널 2가 꺼져 있음 | 모든 터미널에서 같은 번호로 맞추고 터미널 2를 켬 |
| 사람이 쓰러졌는데 알아채지 못함 | 로봇과 다른 방이거나 3 m보다 멀리 있음, 식탁·의자 밑에 가려짐, 방금 `괜찮아`라고 한 자리(5분 동안 다시 묻지 않음) | 로봇이 있는 방의 트인 바닥에서 쓰러뜨림 |
| 아무도 안 쓰러졌는데 다가와 괜찮은지 물음 | 사람만 한 길고 낮은 물건이나 깔아 둔 요를 사람으로 봄 | `괜찮아`라고 대답함. 늘 있는 자리면 `house.yaml`의 `fall: lie_ok`에 적음 |
| 약을 가져다줄지 묻지 않음 | 약 먹을 시각이 아니거나, 4시간 안에 드린 기록이 있음 | 터미널 2를 `CAPSTONE_CLOCK=07:00`으로 켜고, 다시 보려면 `rm logs/care.json` |
| 불이 났는데 대피가 1분 가까이 늦어짐 | PC가 버거워 센서 값이 밀림. 로봇은 늦게 온 값을 믿지 않고 멈췄다가 감. 화면 녹화와 3인칭 카메라를 함께 켰을 때 한 번 있었음 | 다른 프로그램을 끄고, `gz stats`의 Factor가 0.9를 넘는지 본 뒤 다시 냄 |
| 불을 한 번 낸 뒤 다시 내니 경보가 늦거나, 불이 크다며 대피만 시킴 | 집이 아직 더움 | 터미널 1, 2를 껐다가 다시 켬 |
| 두 번째 `컵 가져다줘`에 팔이 컵에 닿지 않는다고 함 | 앞에서 건네준 컵이 작업대에 없음 | `ros2 topic pub --once /arm/request std_msgs/msg/String "data: '{\"id\": \"r\", \"cmd\": \"restock\"}'"`으로 물건을 제자리에 돌려놓음 |
| `소화기의 밸브가 답하지 않아요`라며 불을 끄지 않음 | `fire "valve off"`로 고장 냄 | `fire "valve on"` |
| `tools/human_experiments.py`로 그린 그림의 한글이 네모로 나옴 | WSL에 한글 글꼴이 없음 | `sudo apt install fonts-nanum` 뒤 다시 그리거나, Windows의 `python`으로 실행 |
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
| 사람 키, 대피할 곳, 들어가지 않을 불의 크기, 일정 알림 시간, 약 간격, 쓰러짐 감지(`fall`), 안부 확인(`checkin`), 119에 알릴 주소와 사람(`emergency`, 지금은 지어낸 값) | `home_robot/config/house.yaml` | `python3 tools/human_offline.py` |
| 일정 | `home_robot/config/schedule_my.yaml` (schedule.yaml을 복사. Git에 올라가지 않음) | `오늘 일정 알려 줘` |
| 위급어 | `home_robot/config/stop_words.txt` | `python3 tools/llm_eval.py` |
| LLM 모델 | 환경 변수 `CAPSTONE_MODEL=qwen3.5:2b` | `python3 tools/offline_check.py` |
