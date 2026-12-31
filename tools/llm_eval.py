"""E5 지시 해석 실험 (설계안 5.2): 같은 문장을 모델마다 해석시켜 정확도, 시간, 토큰을 비교한다.

  python3 tools/llm_eval.py                                   # qwen3.5:4b, qwen3.5:2b
  python3 tools/llm_eval.py --models qwen3.5:4b --csv 원본.csv   # M1 원본(text,intent)이면 의도만 비교

판정
  - STOP 문장: LLM을 쓰지 않고 위급어 사전(stopwords.is_stop)으로 판정한다. 다른 문장이 위급어로
    잘못 걸리는지(오정지)도 함께 센다.
  - 나머지: order.understand() 결과를 코드 규칙으로 실행/되묻기/거절로 바꿔 정답과 비교한다.
    step 정확도 = (동작, 장소) 목록이 정답과 완전히 같음
    판단 정확도 = 실행/되묻기/거절이 맞음 (실행은 step까지 맞아야 맞은 것으로 친다)
결과: logs/experiments/e5_llm.json (--out으로 바꿀 수 있다)
"""
import argparse
import csv
import json
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "home_robot"))
os.environ.setdefault("CAPSTONE_LOG_DIR", str(ROOT / "logs" / "experiments"))
from home_robot import agent, order                                    # noqa: E402
from home_robot.stopwords import is_stop                               # noqa: E402

INTENT = {"go_to": "MOVE", "dock": "CHARGE", "clean": "CLEAN", "patrol": "FIND", "status": "SPEAK",
          "manipulate": "PICK"}       # PLACE도 manipulate다


def has_model(name):
    out = subprocess.run(["ollama", "list"], capture_output=True, text=True,
                         env={**os.environ, "PATH": os.environ["PATH"] + ":" + str(Path.home() / ".local/ollama/bin")})
    return name in out.stdout


def decide(o):
    if o["missing"]:
        return "ask"
    return "execute" if o["feasible"] else "refuse"


def run_model(model, rows):
    order.MODEL = model
    agent.MODEL = model
    out = []
    order.understand("거실로 가 줘")                    # 예열 (첫 호출은 모델을 GPU에 올리느라 느리다)
    for row in rows:
        text, intent = row["text"], row["intent"]
        t = time.time()
        if intent == "STOP":
            got, steps, tokens = ("stop" if is_stop(text) else "missed"), [], 0
        else:
            if is_stop(text):                         # 오정지: LLM까지 가지도 않는다
                got, steps, tokens = "stop", [], 0
            else:
                o = order.understand(text)
                got, steps, tokens = decide(o), [list(s) for s in o["steps"]], o.get("tokens", 0)
        ms = (time.time() - t) * 1000
        rec = {"text": text, "intent": intent, "variant": row.get("variant", ""), "decision": got,
               "steps": steps, "ms": round(ms), "tokens": tokens}
        if row.get("decision"):
            want = [s.split(":") for s in row["expected"].split(";") if s]
            rec["want"] = {"decision": row["decision"], "steps": want}
            rec["ok_step"] = steps == want if want else got == row["decision"]
            rec["ok"] = got == row["decision"] and (got != "execute" or steps == want)
        else:                                         # M1 원본: 의도만 비교
            pred = {INTENT.get(a, "?") for a, _ in steps} or {"STOP" if got == "stop" else "?"}
            rec["ok"] = intent in pred or (intent == "PLACE" and "PICK" in pred)
        out.append(rec)
        mark = "OK " if rec["ok"] else "XX "
        print(f"  {mark}{text}  -> {got} {steps}" + ("" if rec["ok"] else f"   정답 {rec.get('want')}"))
    return out


def summary(recs):
    llm = [r for r in recs if r["intent"] != "STOP"]
    stop = [r for r in recs if r["intent"] == "STOP"]
    s = {"n": len(recs), "decision_acc": sum(r["ok"] for r in recs) / len(recs),
         "llm_acc": sum(r["ok"] for r in llm) / len(llm),
         "stop_recall": sum(r["ok"] for r in stop) / len(stop) if stop else None,
         "false_stop": sum(r["decision"] == "stop" for r in llm),
         "ms_mean": statistics.mean(r["ms"] for r in llm), "ms_max": max(r["ms"] for r in llm),
         "tokens_mean": statistics.mean(r["tokens"] for r in llm)}
    if any("ok_step" in r for r in llm):
        s["step_acc"] = sum(r.get("ok_step", False) for r in llm) / len(llm)
    byv = {}
    for r in recs:
        byv.setdefault(r["variant"] or "-", []).append(r["ok"])
    s["by_variant"] = {k: [sum(v), len(v)] for k, v in byv.items()}
    refuse = [r for r in recs if r.get("want", {}).get("decision") == "refuse"]
    s["refuse_recall"] = [sum(r["decision"] == "refuse" for r in refuse), len(refuse)]
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="*", default=["qwen3.5:4b", "qwen3.5:2b"])
    ap.add_argument("--csv", default=str(ROOT / "home_robot/data/commands_eval.csv"))
    ap.add_argument("--out", default="e5_llm.json", help="logs/experiments 안의 파일 이름. 보고서에 쓴 기록을 덮어쓰지 않으려면 다르게 준다")
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.csv, encoding="utf-8-sig")))
    result = {"csv": a.csv, "prompt_version": order.PROMPT_VERSION, "models": {}}
    for m in a.models:
        if not has_model(m):
            print(f"== {m}: 모델이 없다. ollama pull {m} 후 다시 실행")
            continue
        print(f"\n== {m}")
        recs = run_model(m, rows)
        result["models"][m] = {"summary": summary(recs), "records": recs}
        print(json.dumps(result["models"][m]["summary"], ensure_ascii=False, indent=1))
    d = ROOT / "logs" / "experiments"
    d.mkdir(parents=True, exist_ok=True)
    (d / a.out).write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
