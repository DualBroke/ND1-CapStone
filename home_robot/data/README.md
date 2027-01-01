# 말 알아듣기 시험 문장

| 파일 | 문장 | 쓰임 |
|---|---|---|
| `commands_eval.csv` | 60 | 기본 로봇의 지시 해석 정확도 (실험 E5) |
| `commands_human_dev.csv` | 40 | 사람형 로봇의 말투를 **고칠 때** 본 문장 |
| `commands_human.csv` | 35 | 처음 보는 문장 1차. 처음 쟀을 때 33개(94%) |
| `commands_human_new.csv` | 32 | 처음 보는 문장 2차. 처음 쟀을 때 27개(84%) |
| `commands_human_final.csv` | 40 | 처음 보는 문장 3차, **최종**. 처음 쟀을 때 35개(88%) |

재기: `python3 tools/llm_eval.py --models qwen3.5:4b --csv home_robot/data/commands_human_final.csv --out human_words.json` (결과는 `logs/experiments/`)

고칠 때 본 문장의 점수는 실력이 아닙니다. 1차와 2차의 틀린 문장은 잰 뒤에 고치는 데 썼으므로, 보고서에는 **3차를 처음 잰 88%**를 씁니다. 아래 다섯 문장도 점수를 적은 뒤에 고쳤습니다.

| 3차에서 틀린 말 | 그때 로봇이 알아들은 것 |
|---|---|
| "아까 길을 바꾼 이유가 궁금해" | 일정 안내 |
| "리모컨 좀 이리 줘" | 물건 집기로 보고 거절 |
| "약통 거실로 부탁해" | 가져다준 뒤 거실로 한 번 더 가기 |
| "배터리 없으면 충전하고 있어" | 상태 알려 주기 |
| "살려 줘 불이 번진다" | 할 수 없는 일로 보고 거절 (화재 신고라 가장 먼저 고침) |

## 열
| 열 | 뜻 |
|---|---|
| `text` | 로봇에게 하는 말 |
| `intent` | M1 의도 8종. 사람형 로봇 문장은 FIRE, GUIDE처럼 기능 이름 |
| `variant` | 원문 / 오타 / 띄어쓰기 / 동의어 / 반말 / 존댓말 |
| `expected` | 정답 `동작:장소;동작:장소`. 거절 문장 중 동작이 정해지지 않은 것은 비움 |
| `decision` | 정답 판단: `execute` 실행 / `ask` 되묻기 / `refuse` 거절 / `stop` 정지 |

## `commands_eval.csv`를 만든 방법
- **M1 원본 `robot_commands.csv`가 아닙니다.** 원본이 이 PC에 없어서 M1 교재 66~67쪽의 형식(열 `text`, `intent`, 의도 8종 MOVE, PICK, PLACE, STOP, SPEAK, CHARGE, CLEAN, FIND)을 따라 팀이 직접 만들었습니다. 교재의 예시 문장 몇 개는 그대로 넣었습니다.
- 프롬프트(`order.py`)의 예시 문장과 겹치지 않게 썼습니다. 겹치면 외운 답을 재는 셈입니다.
- 정지 문장은 LLM이 아니라 정지하는 말 목록(`stopwords.py`)으로 판정합니다.
- 원본 데이터를 받으면 같은 형식으로 `python3 tools/llm_eval.py --csv 경로`로 잴 수 있습니다. 이때는 `intent`만 비교합니다.
