# 지시 해석 평가 데이터 (E5)

`commands_eval.csv` 60문장. **M1 원본 `robot_commands.csv`가 아니다.** 원본은 이 PC에 없어서
M1 교재 p66~67의 형식(열 text, intent / 의도 8종 MOVE, PICK, PLACE, STOP, SPEAK, CHARGE, CLEAN, FIND)을
따라 팀이 직접 만들었다. 교재의 예시 문장 몇 개("거실 바닥을 청소해줘", "충전 도크에 도킹해" 등)는 그대로 넣었다.

| 열 | 뜻 |
|---|---|
| text | 로봇에게 하는 말 |
| intent | M1 의도 8종 |
| variant | 원문 / 오타 / 띄어쓰기 / 동의어 / 반말 / 존댓말 |
| expected | 정답 steps `동작:장소;동작:장소` (설계안 4.1 (3) 대응표). 거절 문장 중 동작이 정해지지 않은 것은 비움 |
| decision | 코드의 판단 정답: execute 실행 / ask 되묻기 / refuse 거절 / stop 위급어(안전 노드) |

- 프롬프트(order.py)의 예시 문장과 겹치지 않게 썼다. 겹치면 외운 답을 재는 셈이다(로보틱스 자료 s24).
- STOP 문장은 LLM이 아니라 위급어 사전(stopwords.py)으로 판정한다. "멈 춰", "스탑"은 사전에 없어서
  놓칠 것으로 예상한 문장이다(일부러 넣음).
- 원본 데이터를 받으면 같은 형식(text, intent)으로 `tools/llm_eval.py --csv 경로`로 잴 수 있다.
  이때는 intent만 비교한다(expected, decision 열이 없으므로).
