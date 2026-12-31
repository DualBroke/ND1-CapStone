# ND1 캡스톤: 말로 시키고, 위험하면 스스로 멈추는 가정용 서비스 로봇

설계안: [../캡스톤_가정용_서비스로봇_설계안.md](../캡스톤_가정용_서비스로봇_설계안.md)

TurtleBot3 burger(Gazebo house 월드)가 한국어 명령을 LLM(Ollama qwen3.5:4b)으로 해석해 Nav2로 이동하고,
위급어("멈춰")나 이상 상황에서는 LLM과 상관없이 안전 노드가 바로 멈춘다.

설계한 1~5단계를 모두 구현하고 시험했다 (2026-12-31).
- 시나리오 S1~S8과 안전 점검 1~6: 모두 통과
- 처음 보는 시나리오 30개(시드 106): 30개 성공. 고치기 전 코드로는 시드 101, 102, 104, 105에서 28, 28, 30, 29개
- 실험 결과: [../results/](../results/), 설명은 [결과보고서](../docs/결과보고서.docx)

## 폴더
```
캡스톤/
├── home_robot/                 ROS2 패키지 (ament_python). WSL ~/capstone_ws/src/home_robot 이 여기를 가리킨다
│   ├── home_robot/
│   │   ├── agent.py            LLM 호출, call(), run_agent(), run.jsonl 기록 (실습 agent.py 기반)
│   │   ├── order.py            ① 지시 이해 understand(): 말 -> JSON, 실행/되묻기/거절 판정
│   │   ├── skills.py           ②④⑤ 스킬 6개 (docs/스킬_명세서.md)
│   │   ├── planner.py          ③⑥ 계획·실행·복구 work()
│   │   ├── assist.py           깨우기·일정·안내·따라가기·주변 설명 스킬
│   │   ├── fetch.py            물건 배달 스킬 (물건 이름은 arm_items.py)
│   │   ├── when.py             말에서 시각 읽기 ("내일 아침 7시 반")
│   │   ├── person.py           LiDAR 점에서 사람 다리 찾기, 이어서 따라 보기
│   │   ├── speaker.py          노드: 로봇의 말을 PC 스피커로 (Windows 한국어 음성)
│   │   ├── arm_model.py        주방 작업대의 Panda 팔 (MuJoCo 물리 계산, ROS 없이 시험 가능)
│   │   ├── arm_station.py      노드: 팔과 물건을 Gazebo와 잇기 (시뮬레이션 전용)
│   │   ├── person_sim.py       노드: 사람·침대 모형 (시뮬레이션 전용)
│   │   ├── person_keys.py      방향키로 사람 모형 움직이기 (시뮬레이션 전용)
│   │   ├── monitor.py          노드: 측정값을 모아 브라우저에 실시간 그래프로 보이기, CSV 저장
│   │   ├── go2_body.py         노드: Go2의 LiDAR에서 자기 다리 지우기, 땅을 딛은 발 알아내기
│   │   ├── agent_node.py       노드: 명령 받기, Nav2 액션, 안전 상태 확인
│   │   ├── safety_guard.py     노드: 위급어, 근접, 막힘, 미끄러짐, 충격, 센서 끊김 -> 정지
│   │   ├── kalman.py           칼만 필터 + 3σ 미끄러짐 판정
│   │   ├── map_check.py        추정 위치가 LiDAR·지도와 맞는지 확인 (도착 확인용)
│   │   ├── reporter.py         노드: 안전 사건을 문장으로 바꿔 보고
│   │   ├── command_input.py    터미널 입력 -> /robot/command
│   │   ├── hear.py             잘못 들은 음성 명령을 아는 명령과 소리로 비교해 바로잡기
│   │   ├── stopwords.py        위급어·재개어 판정
│   │   ├── sim_models.py       조건별 로봇(마찰, 센서 노이즈)·상자·미끄러운 판 SDF 만들기
│   │   ├── sim_tools.py        상자 생성·삭제, 로봇 제자리로, 정답 위치
│   │   ├── fake_robot.py       ROS 없이 시험하는 가짜 로봇
│   │   ├── explore_map.py      지도 자동 탐색 (참고용)
│   │   └── paths.py            설정·기록 위치
│   ├── config/                 places.yaml, safety.yaml(임계값과 근거), nav2_burger.yaml, stop_words.txt, schedule.yaml(일정 예시), safety_go2.yaml(Go2용 덮어쓰기)
│   ├── data/                   지시 해석 평가 문장 60개
│   ├── launch/                 sim / app / map / gazebo_house / go2(로봇개)
│   ├── web/                    monitor.html (실시간 그래프 화면)
│   └── maps/                   house 지도
├── tools/                      점검·평가·실험 스크립트 (아래 "점검과 실험")
├── docs/스킬_명세서.md
├── results/                    실험 결과 요약(summary.json)과 그래프
└── logs/                       실행 기록 (Git에 올리지 않음)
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
# 터미널 2: 캡스톤 노드 (safety_guard + reporter + agent)
ros2 launch home_robot app.launch.py
# 터미널 3: 명령 입력
ros2 run home_robot command_input
```
명령 예: `주방으로 가 줘`, `거실 들렀다가 침실로 가`, `집 한 바퀴 돌아 줘`, `주방 청소해 줘`, `지금 어디야?`, 이동 중 `멈춰` -> `재개`
비상정지(키보드 대신): `ros2 topic pub --once /robot/estop std_msgs/msg/Empty`

## 점검과 실험
모두 WSL에서 `캡스톤` 폴더를 기준으로 실행합니다. 시뮬레이션을 화면 없이 여러 벌 켜고, 끝나면 자기가 켠 것만 끕니다.

| 명령 | 내용 | 걸린 시간 (이 PC) |
|---|---|---|
| `python3 tools/offline_check.py` | ROS 없이 가짜 로봇 + 실제 LLM으로 이해·계획·복구 16가지 | 1분 안팎 |
| `bash tools/run_checks.sh` | 시나리오 S1~S8, 안전 점검 1~6 | 약 6분 |
| `python3 tools/assist_offline.py` | ROS 없이 생활 도움 기능의 시각 읽기·깨우기·배달 흐름과 새 명령 이해 | 1분 안팎 |
| `bash tools/run_assist.sh` | 생활 도움 11가지 (W1~W3, G1~G3, F1, L1, D1~D3) | 약 6분 |
| `bash tools/run_go2.sh` | Go2 이동·멈춤·안내 (준비: `tools/setup_go2.sh`) | 약 3분 |
| `bash tools/run_eval.sh 시드` | 시나리오 30개 평가 | 약 15분 |
| `bash tools/run_experiments.sh` | 실험 E1~E4, E6과 환경을 무작위로 바꾼 주행(DR) | 약 1시간 |
| `python3 tools/llm_eval.py` | 실험 E5 (모델별 지시 해석) | 약 2분 |
| `python tools/amcl_replay.py` | 기록한 스캔으로 위치 추정 설정 비교 (기록은 `tools/record_localization.py`) | 약 40초 |
| `python tools/check_fit.py` | 도착 확인이 틀린 위치를 얼마나 걸러 내는지 계산 (기록은 위와 `tools/scan_places.py`) | 약 10초 |
| `python3 tools/analyze_experiments.py` | 결과를 `results/`에 표와 그래프로 정리 | 1분 안팎 |

- 묶음 하나만 돌리기: `bash tools/run_checks.sh move` (move, patrol, block, hazard, safety1, safety2)
- 시뮬레이션 한 벌은 CPU 약 1.5코어, 메모리 약 1 GB를 씁니다. PC가 버거우면 `JOBS=3 bash tools/run_checks.sh`처럼 줄입니다.
- 성공은 로봇의 말이 아니라 시뮬레이터의 정답 위치(`/ground_truth`)로 판정합니다.

## 주의
- gzserver(house 월드)가 준비되는 데 이 PC에서 약 31초 걸린다. 로봇 생성은 120초까지 기다리게 했다.
- LLM 첫 호출은 모델을 GPU에 올리느라 1분 이상 걸릴 수 있다. 그다음부터는 1초 안쪽.
