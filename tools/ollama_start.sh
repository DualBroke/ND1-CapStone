#!/usr/bin/env bash
# WSL 안의 Ollama 서버를 백그라운드로 켠다. 이미 켜져 있으면 그대로 둔다.
#   bash tools/ollama_start.sh
O="$HOME/.local/ollama"
if curl -s -m 2 http://127.0.0.1:11434/api/version >/dev/null; then
  echo "Ollama 이미 실행 중: $(curl -s http://127.0.0.1:11434/api/version)"
  exit 0
fi
OLLAMA_HOST=127.0.0.1:11434 nohup "$O/bin/ollama" serve > "$O/serve.log" 2>&1 &
for i in $(seq 1 30); do
  sleep 0.5
  if curl -s -m 2 http://127.0.0.1:11434/api/version >/dev/null; then
    echo "Ollama 시작: $(curl -s http://127.0.0.1:11434/api/version)  (기록: $O/serve.log)"
    exit 0
  fi
done
echo "Ollama가 켜지지 않았다. $O/serve.log 를 본다." && exit 1
