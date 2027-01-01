"""LLM 호출과 기록: log(), call(), run_agent()  (로보틱스 실습 agent.py 기반)

- call     : 도구(스킬) 하나를 실행하고 logs/run.jsonl 에 한 줄 적는다.
- run_agent: 에이전트 루프. 도구가 필요 없으면 답으로 끝내고, 같은 행동이 두 번 실패하거나
             안전 정지면 멈춘다. 15단계까지만 돈다.
"""
import json
import os
import re
import time

import ollama

from .paths import log_dir

MODEL = os.environ.get("CAPSTONE_MODEL", "qwen3.5:4b")
OPT = {"temperature": 0, "presence_penalty": 0, "num_ctx": 8192}
INFO = {"schema_version": "1.0", "prompt_version": ""}
LOG = log_dir() / "run.jsonl"
PATIENCE = 90.0                        # LLM의 답을 기다리는 시간 [초]. 처음 한 번은 모델을 읽느라 30초쯤 걸린다
LATCH = ("E_STOP", "SAFETY_STOP")      # 복구하지 않고 멈추는 실패 코드
_LATCH_RE = re.compile(r"\((?:" + "|".join(LATCH) + r")\)")


def latched(text):
    """결과에 실패(E_STOP)·실패(SAFETY_STOP)가 있는가. 괄호까지 맞춰 본다:
    그냥 'E_STOP' in text 로 보면 OBSTACLE_STOP(OBSTACL+E_STOP)도 걸린다."""
    return bool(_LATCH_RE.search(text))

say = print                            # 진행 상황을 알리는 함수 (ROS 노드가 바꿔 끼운다)


def timed(kind, text, sec, r):
    """LLM이 답할 때마다 부른다: 무엇을 물었는지, 걸린 시간, 답(토큰 수). ROS 노드가 그래프로 보내는 함수로 바꿔 끼운다."""


def log(stage, **row):
    row = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), **INFO, "stage": stage, **row}
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")


def chat(*a, **k):
    """Ollama에 묻는다. 꺼져 있거나 답이 없으면 예외가 난다(끝없이 기다리지 않는다)"""
    return ollama.Client(timeout=PATIENCE).chat(*a, **k)


def call(tools, name, args, stage="skill", **more):
    try:
        table = {f.__name__: f for f in tools}
        result = table[name](**args)
    except Exception as e:             # 틀린 이름이나 인자
        result = f"실패({type(e).__name__}): {e}"
    say(f"  {name}({args}) -> {result}")
    log(stage, skill=name, args=args, result=result, **more)
    return str(result)


def run_agent(messages, tools, limit=15):
    failed = []
    for step in range(limit):
        t0 = time.time()
        r = chat(MODEL, messages, tools=tools, think=False, options=OPT)
        timed("다시 계획", "실패한 뒤 다음 행동 고르기", time.time() - t0, r)
        messages.append(r.message)
        if not r.message.tool_calls:   # 도구가 필요 없으면 끝
            return r.message.content
        for c in r.message.tool_calls:
            name, args = c.function.name, dict(c.function.arguments)
            retry = failed.count((name, args))
            result = call(tools, name, args, stage="recover", step=step, retry=retry,
                          latency_ms=r.total_duration // 10**6,
                          tokens=(r.prompt_eval_count or 0) + (r.eval_count or 0))
            messages.append({"role": "tool", "tool_name": name, "content": result})
            if result.startswith("실패"):
                failed.append((name, args))
                if retry or latched(result):
                    return "멈춤: " + result
    return "멈춤: 단계 제한"
