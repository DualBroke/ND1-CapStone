# ND1 캡스톤: 말로 시키고, 위험하면 스스로 멈추는 가정용 서비스 로봇

설계안: [../캡스톤_가정용_서비스로봇_설계안.md](../캡스톤_가정용_서비스로봇_설계안.md)

TurtleBot3 burger(Gazebo house 월드)가 한국어 명령을 LLM(Ollama qwen3.5:4b)으로 해석해 Nav2로 이동하고,
위급어("멈춰")나 이상 상황에서는 LLM과 상관없이 안전 노드가 바로 멈춘다.

## 진행 상황
| 단계 | 내용 | 상태 |
|---|---|---|
| 0. 준비 | WSL Ollama, 작업공간, house 지도(월드 SDF에서 생성), places.yaml | 완료 |
| 1. 최소 동작 | understand → go_to → check_at + 위급 정지 (S1, S2) | 코드 작성, 가짜 로봇 시험 9/9 |
| 2. 에이전트 완성 | patrol, 되묻기·거절 보강, 시나리오 | 예정 |
| 3. 안전 감시 | 근접·막힘·센서 끊김·미끄러짐(칼만)·충격 | 예정 |
| 4. 평가·실험 | 시나리오 30개, E1~E6 | 예정 |

## 폴더
```
캡스톤/
├── home_robot/                 ROS2 패키지 (ament_python). WSL ~/capstone_ws/src/home_robot 이 여기를 가리킨다
│   ├── home_robot/
│   │   ├── agent.py            LLM 호출, call(), run_agent(), run.jsonl 기록 (실습 agent.py 기반)
│   │   ├── order.py            ① 지시 이해 understand(): 말 -> JSON, 실행/되묻기/거절 판정
│   │   ├── skills.py           ②④⑤ 스킬: where_am_i, go_to, check_at, dock, ask
│   │   ├── planner.py          ③⑥ 계획·실행·복구 work()
│   │   ├── agent_node.py       ROS2 노드: 명령 받기, Nav2 액션, 안전 상태 확인
│   │   ├── safety_guard.py     ROS2 노드: 위급어 / estop -> Nav2 전체 취소 + 0 속도 + 정지 유지
│   │   ├── command_input.py    터미널 입력 -> /robot/command
│   │   ├── stopwords.py        위급어·재개어 판정
│   │   ├── explore_map.py      지도 자동 탐색 (frontier)
│   │   ├── fake_robot.py       ROS 없이 시험하는 가짜 로봇
│   │   └── paths.py            설정·기록 위치
│   ├── config/                 places.yaml, nav2_burger.yaml, stop_words.txt
│   ├── launch/                 sim / app / map / gazebo_house
│   └── maps/                   house.pgm, house.yaml, house_preview.png(장소 표시 그림)
├── tools/
│   ├── setup_wsl.sh            환경 준비 (처음 한 번)
│   ├── ollama_start.sh         WSL Ollama 켜기
│   ├── sdf_to_map.py           월드 SDF -> 정답 지도 (지금 쓰는 지도)
│   ├── map_preview.py          지도 + 격자 + 장소 그림
│   ├── make_map.sh             SLAM 자동 탐색 지도 (참고용, house에서는 불완전)
│   ├── offline_check.py        ROS 없이 가짜 로봇으로 시험
│   ├── stage1_check.py         S1, S2 자동 점검
│   └── run_stage1.sh           시뮬레이션 켜고 S1, S2 점검 후 끄기
└── logs/                       run.jsonl (실행 기록)
```

## house 지도
- `maps/house`는 Gazebo 월드의 충돌 도형을 LiDAR 높이(0.08~0.30 m)로 잘라 만든 **정답 지도**이다 (`tools/sdf_to_map.py`).
- SLAM 자동 탐색(`make_map.sh`)도 만들어 두었지만 house에서는 불완전했다. 로봇 시작 위치가 두 건물 사이의
  **남쪽이 열린 마당**이라 LiDAR(최대 3.5 m)가 닿는 것이 없어 넓은 영역이 '모름'으로 남았다.
- 지도 좌표 = Gazebo 월드 좌표라서 AMCL 초기 위치를 시작점(-2.0, -0.5)으로 바로 쓸 수 있다.
- 마당이 열려 있어 지도 바깥 여백을 가상 울타리로 막았다.

## 처음 한 번 (WSL Ubuntu 22.04)
```bash
cd /mnt/e/Coding/SchoolEdu/ND1/캡스톤
bash tools/setup_wsl.sh            # 파이썬 패키지, WSL용 Ollama, 모델, 작업공간 링크 (sudo 필요 없음)
cd ~/capstone_ws && colcon build --symlink-install
```
- Windows에 설치한 Ollama는 WSL에서 부를 수 없어서(WSL이 NAT 모드) WSL 안에 따로 설치했다.
- `config/`, `launch/`, `maps/`에 **새 파일을 추가하면** 다시 `colcon build` 한다. 파이썬 파일 수정은 빌드가 필요 없다.

## 실행 (터미널 3개, 모두 WSL)
```bash
# 공통: 새 터미널마다
source ~/capstone_ws/install/setup.bash && export ROS_DOMAIN_ID=30
bash /mnt/e/Coding/SchoolEdu/ND1/캡스톤/tools/ollama_start.sh   # 한 번만

# 터미널 1: 시뮬레이션 (Gazebo + Nav2). 화면을 보려면 gui:=true rviz:=true
ros2 launch home_robot sim.launch.py
# 터미널 2: 캡스톤 노드 (safety_guard + agent)
ros2 launch home_robot app.launch.py
# 터미널 3: 명령 입력
ros2 run home_robot command_input
```
명령 예: `주방으로 가 줘`, `거실 들렀다가 침실로 가`, `지금 어디야?`, 이동 중 `멈춰` -> `재개`
비상정지(키보드 대신): `ros2 topic pub --once /robot/estop std_msgs/msg/Empty`

## ROS 없이 시험
```bash
python3 tools/offline_check.py     # 가짜 로봇 + 실제 LLM으로 지시 이해·계획·복구 확인
```

## 주의
- gzserver(house 월드)가 준비되는 데 이 PC에서 약 31초 걸린다. 로봇 생성은 120초까지 기다리게 했다.
- LLM 첫 호출은 모델을 GPU에 올리느라 1분 이상 걸릴 수 있다. 그다음부터는 1초 안쪽.
