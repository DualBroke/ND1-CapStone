# home_robot 패키지: 코드 안내

ROS2 패키지(`ament_python`)입니다. 두 가지 로봇(burger, 사람형)이 같은 코드를 씁니다.
설치와 실행은 [Runbook](../docs/Runbook.md), 결과는 [평가 결과](../docs/평가_결과.md)에 있습니다. 여기서는 **어느 파일이 무슨 일을 하는지** 설명합니다.

- [한 번의 명령이 지나가는 길](#한-번의-명령이-지나가는-길)
- [파일](#파일): [이해와 계획](#이해와-계획) · [스킬](#스킬-로봇이-할-수-있는-일) · [안전](#안전) · [예행연습과 화재](#예행연습과-화재-계산) · [ROS 노드](#ros-노드와-연결) · [화면과 소리](#화면과-소리) · [시뮬레이션 전용](#시뮬레이션-전용)
- [설정, 데이터, 지도](#설정-데이터-지도)
- [점검과 실험](#점검과-실험)
- [알아 둘 것](#알아-둘-것)

## 한 번의 명령이 지나가는 길
```
"컵 가져다줘"
  → command_input.py   키보드나 마이크의 말을 /robot/command 로
  → order.py           LLM이 JSON으로 바꿈. 되묻거나 거절할지는 코드가 정함
  → planner.py         스킬을 차례로 부르고, 실패하면 복구
  → skills.py, fetch.py …   스킬 하나하나. 끝났는지는 위치와 센서로 확인
  → agent_node.py      Nav2, 팔, 센서와 실제로 주고받음
safety_guard.py 는 이 길과 따로 돌면서, 위험하면 언제든 멈춥니다.
```

## 파일
모두 `home_robot/home_robot/`에 있습니다.

### 이해와 계획
| 파일 | 하는 일 |
|---|---|
| `order.py` | 말 → JSON. 실행, 되묻기, 거절을 정함. 불이나 온도처럼 급하거나 뻔한 말은 LLM 없이 알아들음 |
| `speech.py` | 소리로 할 말 정하기: 화면 기록은 자세히, 소리는 짧게 한 번만 |
| `when.py` | 말에서 시각 읽기 ("내일 아침 7시 반", "30분만 잘게"), "지금 몇 시야?"에 대답하기 |
| `planner.py` | 계획, 실행, 복구 |
| `agent.py` | LLM 호출과 `run.jsonl` 기록 (강의 실습 `agent.py`에서 시작) |
| `voice.py` | 마이크 소리에서 말을 골라 글로 바꾸기 (PC 안에서) |
| `phrases.py` | 로봇에게 하는 말을 모은 `config/commands.yaml` 읽기. 잘못 적은 낱말은 켤 때 알림 |
| `hear.py` | 잘못 들은 음성 명령을 아는 명령과 소리로 비교해 바로잡기 |

### 스킬 (로봇이 할 수 있는 일)
입력, 완료 확인, 실패 코드는 [스킬 명세서](../docs/스킬_명세서.md)에 있습니다.

| 파일 | 하는 일 |
|---|---|
| `skills.py` | 이동, 순찰, 도착 확인, 충전소, 되묻기 |
| `assist.py` | 깨우기, 일정, 안내, 따라가기, 주변 설명 |
| `fetch.py` | 물건 가져다주기 (물건 이름은 `arm_items.py`) |
| `care.py` | 약과 물, 급한 말("넘어졌어")에 돕기, 전해 드린 것 기억하기 |
| `fall.py` | 말없이 쓰러진 사람 알아채기, 119 신고(모의), 안부 확인 |
| `fire.py` | 화재 대응(119 신고 모의, 대피, 소화기, 상황 설명), 집 온도, "왜 그 길로 갔어?" |

### 안전
| 파일 | 하는 일 |
|---|---|
| `safety_guard.py` | 노드. "멈춰", 근접, 막힘, 미끄러짐, 충격, 센서 끊김 → 정지. 명령을 보내던 프로그램이 죽어 로봇이 계속 움직이면 1초쯤 뒤 멈춤 |
| `pace.py` | 상황마다 낼 수 있는 속도 정하기 (사람형. 트인 길은 빠르게, 사람 곁과 좁은 길은 천천히) |
| `stopwords.py` | 정지하는 말과 재개하는 말 알아듣기 |
| `kalman.py` | 칼만 필터와 3σ 미끄러짐 판정 |
| `map_check.py` | 추정 위치가 LiDAR, 지도와 맞는지 확인 |
| `reporter.py` | 노드. 안전 사건을 문장으로 바꿔 보고 |

### 예행연습과 화재 계산
| 파일 | 하는 일 |
|---|---|
| `rehearse.py` | 움직이기 전에 지도 위에서 여러 번 해 보고 길과 방법 고르기 |
| `overhead.py` | 머리 센서로 머리 높이의 물건 찾기 |
| `person.py` | LiDAR로 사람 다리를 찾고 이어서 보기 |
| `fire_model.py` | 불과 방 온도의 계산, 불 알아채기, 불의 세기 셈하기 |

### ROS 노드와 연결
| 파일 | 하는 일 |
|---|---|
| `agent_node.py` | 명령 받기, Nav2, 팔, 머리 센서, 온도 |
| `command_input.py` | 키보드와 마이크 → `/robot/command` |
| `paths.py` | 설정과 기록의 위치 |
| `demo_time.py` | 촬영과 시연 때 로봇의 시계 옮기기 (`CAPSTONE_CLOCK=07:00`) |

### 화면과 소리
| 파일 | 하는 일 |
|---|---|
| `stage.py` + `web/stage.html` | 사람형 로봇의 발표용 상황판 (8095) |
| `monitor.py` + `web/monitor.html` | 측정값 실시간 그래프와 CSV 저장 (8090) |
| `speaker.py` | 로봇의 말을 PC 스피커로 (Windows 한국어 음성) |

### 시뮬레이션 전용
실물 로봇에는 필요 없는 파일입니다.

| 파일 | 하는 일 |
|---|---|
| `human_model.py` | 사람형 로봇의 모델 (몸, 팔 마디, 머리 센서) |
| `arm_body.py`, `arm_body_node.py` | 로봇 몸에 달린 Panda 팔 (MuJoCo 물리 계산)과 그 노드 |
| `arm_model.py`, `arm_station.py` | 기본 로봇용. 주방 작업대의 Panda 팔과 그 노드 |
| `person_sim.py`, `person_keys.py` | 사람과 침대 모형, 방향키로 움직이기 |
| `walls.py` | 사람 모형이 벽과 가구를 뚫지 않게 막고, 돌아가는 길 찾기 |
| `fire_sim.py` | 불꽃, 연기, 온도 센서, 로봇용 소화기(무선 밸브, 소화제) |
| `sim_models.py`, `sim_tools.py` | 조건별 로봇과 장애물 만들기, 로봇 제자리로, 정답 위치 |
| `fake_robot.py` | ROS 없이 시험하는 가짜 로봇 |
| `explore_map.py` | 지도 자동 탐색 (참고용) |

## 설정, 데이터, 지도
| 위치 | 내용 |
|---|---|
| `config/commands.yaml` | **로봇에게 하는 말**: 알아듣는 낱말, 마이크 문장, 명령 설명. Runbook 4장의 표도 이 파일로 만듦(`tools/command_table.py`) |
| `config/places.yaml` | 장소, 순찰 경로, 금지 구역 |
| `config/safety.yaml` | 안전 임계값과 근거. `safety_human.yaml`은 사람형에서 다른 값만 |
| `config/house.yaml` | 사람 키, 대피할 곳, 가구, 들어가지 않을 불의 크기 |
| `config/schedule.yaml` | 일정 예시. 내 일정은 `schedule_my.yaml`로 복사해서 씀 |
| `config/nav2_burger.yaml`, `config/stop_words.txt` | Nav2와 위치 추정 설정, 정지하는 말 |
| `launch/` | `sim`(기본), `human`(사람형), `app`(로봇 프로그램), `map`(지도 만들기) |
| `data/` | 말 알아듣기 시험 문장. [설명](data/README.md) |
| `maps/`, `worlds/` | house와 home 지도, home 월드와 사람 모형 |

**house 지도**는 Gazebo 월드의 충돌 도형을 LiDAR 높이(0.08~0.30 m)로 잘라 만든 정답 지도입니다(`tools/sdf_to_map.py`). 지도 좌표가 Gazebo 좌표와 같습니다.
SLAM 자동 탐색(`make_map.sh`)도 만들어 두었지만, 시작 자리가 남쪽이 열린 마당이라 LiDAR(최대 3.5 m)가 닿는 것이 없어 지도가 불완전했습니다.

**home 월드**(마당이 있는 집)는 벽, 창, 가구 배치를 직접 설계했고(`tools/make_home.py`), 가구 모델은 AWS RoboMaker Small House(MIT-0)입니다.
- 장소, 침대, 작업대, 앞문의 자리는 house와 같습니다. 그래서 `places.yaml`과 평가 문제를 두 집에서 같이 씁니다.
- 가구의 부딪히는 모양은 상자 109개이고, 지도도 같은 상자로 그려 LiDAR에 보이는 것과 어긋나지 않습니다.
- 고른 집은 `~/.cache/home_robot_sim/world.txt`에 적히고, `CAPSTONE_WORLD`로 정할 수도 있습니다.

## 점검과 실험
WSL에서 `캡스톤` 폴더를 기준으로 실행합니다. 시뮬레이션을 화면 없이 여러 벌 켜고, 끝나면 자기가 켠 것만 끕니다. 시간은 이 PC(CPU 16스레드)에서 잰 것입니다.

**코드를 고친 뒤 먼저 (시뮬레이션 없이)**

| 명령 | 내용 | 시간 |
|---|---|---|
| `python3 tools/offline_check.py` | 가짜 로봇 + 실제 LLM으로 이해, 계획, 복구 16가지 | 1분 안팎 |
| `python3 tools/assist_offline.py` | 시각 읽기, 깨우기, 배달 흐름과 명령 이해 | 1분 안팎 |
| `python3 tools/command_table.py --check` | Runbook 4장의 명령 표가 `commands.yaml`과 같은지 | 1초 |
| `python3 tools/human_offline.py` | 화재 대응, 예행연습, 쓰러짐 감지, 손 배달, 비서 흐름 | 약 30초 |

**시뮬레이션으로 점검**

| 명령 | 내용 | 시간 |
|---|---|---|
| `bash tools/run_checks.sh` | 기본 로봇 시나리오 S1~S8, 안전 점검 6종 | 약 6분 |
| `bash tools/run_assist.sh` | 기본 로봇 생활 도움 11가지 | 약 6분 |
| `bash tools/run_human.sh` | 사람형 로봇 19가지 | 약 20분 |

**숫자로 재기**

| 명령 | 내용 | 시간 |
|---|---|---|
| `bash tools/run_eval.sh 시드` | 기본 로봇, 처음 보는 문제 30개 | 약 15분 |
| `bash tools/run_human_eval.sh 시드` | 사람형 로봇, 처음 보는 문제 30개 | 약 25분 |
| `bash tools/run_experiments.sh` | 실험 E1~E4, E6, 환경을 무작위로 바꾼 주행 | 약 1시간 |
| `python3 tools/llm_eval.py` | 실험 E5, 모델별 말 알아듣기 | 약 2분 |
| `python3 tools/human_experiments.py` | 실험 H-E1~H-E4 | 약 30초 |
| `python3 tools/analyze_experiments.py` | 결과를 `results/`에 표와 그래프로 정리 | 1분 안팎 |
| `python tools/amcl_replay.py`, `python tools/check_fit.py` | 기록한 LiDAR로 위치 추정 설정과 도착 확인 비교 | 1분 안쪽 |

- 묶음 하나만: `bash tools/run_checks.sh move` (move, patrol, block, hazard, safety1, safety2)
- 시뮬레이션 한 벌은 CPU 약 1.5코어, 메모리 약 1 GB를 씁니다. PC가 버거우면 `JOBS=3 bash tools/run_checks.sh`처럼 줄입니다.
- 성공은 로봇의 말이 아니라 시뮬레이터의 정답 위치(`/ground_truth`)로 판정합니다.

## 쓰러짐 감지를 쓰기 전에
- `config/house.yaml`의 `emergency`(주소, 사람 정보)는 지어낸 값입니다. 바닥에 요를 펴는 집은 그 자리를 `fall: lie_ok`에 적습니다.
- 119 신고는 **모의**입니다. 로봇은 전화를 걸지 않습니다. 신고할 내용을 화면에 띄우고, 시연용이라고 소리로도 말합니다.
- 시뮬레이션에서는 `ros2 run home_robot person_keys`에서 `x`를 누르면 사람이 쓰러지고, 방향키나 Space를 누르면 일어납니다.
- 못 하는 것: 로봇이 없는 방에서 쓰러지면 안부를 확인하러 갈 때까지 모릅니다. 웅크린 몸이나 식탁·의자 밑에 가려진 몸은 놓칠 수 있고, 사람만 한 길고 낮은 물건이 바닥에 있으면 사람인 줄 알고 묻습니다. 괜찮다고 하시면 5분 동안은 그 자리를 다시 묻지 않습니다.

## 알아 둘 것
- WSL의 `~/capstone_ws/src/home_robot`이 이 폴더를 가리킵니다. 파이썬 파일은 고치면 바로 반영되고, `config/`, `launch/`, `maps/`에 **새 파일을 더하면** `colcon build`를 다시 합니다.
- Windows에 설치한 Ollama는 WSL에서 부를 수 없어(WSL이 NAT 모드) WSL 안에 따로 설치합니다. `tools/setup_wsl.sh`가 해 줍니다.
- Gazebo가 준비되는 데 이 PC에서 30초쯤 걸립니다. LLM 첫 호출은 모델을 GPU에 올리느라 1분 넘게 걸릴 수 있습니다.
