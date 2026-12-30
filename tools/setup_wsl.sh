#!/usr/bin/env bash
# 캡스톤 개발 환경 준비 (WSL Ubuntu 22.04, sudo 없이 실행)
#   bash tools/setup_wsl.sh
# 하는 일
#   1) 파이썬 패키지: ollama 0.6.5, pydantic v2 (실습과 같은 버전)
#   2) Ollama를 ~/.local/ollama 에 설치 (Windows의 Ollama는 WSL에서 부를 수 없어서 WSL 안에 따로 둔다)
#   3) qwen3.5:4b 모델: Windows에 받아 둔 모델이 있으면 복사, 없으면 내려받기
#   4) ~/capstone_ws/src/home_robot -> 이 폴더의 home_robot 링크
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
OLLAMA_VER=v0.40.26
O="$HOME/.local/ollama"

echo "[1/4] 파이썬 패키지"
pip3 install --user -q ollama==0.6.5 "pydantic>=2,<3" zstandard

echo "[2/4] Ollama $OLLAMA_VER -> $O"
if [ ! -x "$O/bin/ollama" ]; then
  mkdir -p "$O" && cd "$O"
  [ -f ollama-linux-amd64.tar.zst ] || curl -L -o ollama-linux-amd64.tar.zst \
    "https://github.com/ollama/ollama/releases/download/$OLLAMA_VER/ollama-linux-amd64.tar.zst"
  python3 -c "import sys, zstandard; zstandard.ZstdDecompressor().copy_stream(open(sys.argv[1], 'rb'), open(sys.argv[2], 'wb'))" \
    ollama-linux-amd64.tar.zst ollama.tar
  tar -xf ollama.tar && rm -f ollama.tar
  cd "$HERE"
fi
"$O/bin/ollama" --version || true

echo "[3/4] 모델 qwen3.5:4b"
WIN_MODELS="/mnt/c/Users/$(cmd.exe /c 'echo %USERNAME%' 2>/dev/null | tr -d '\r')/.ollama/models"
if [ ! -d "$HOME/.ollama/models/manifests/registry.ollama.ai/library/qwen3.5" ]; then
  if [ -d "$WIN_MODELS/manifests/registry.ollama.ai/library/qwen3.5" ]; then
    echo "  Windows 모델 복사: $WIN_MODELS"
    mkdir -p "$HOME/.ollama" && cp -r "$WIN_MODELS" "$HOME/.ollama/"
  else
    bash "$HERE/tools/ollama_start.sh"
    "$O/bin/ollama" pull qwen3.5:4b
  fi
fi

echo "[4/4] 작업공간 ~/capstone_ws"
mkdir -p "$HOME/capstone_ws/src"
ln -sfn "$HERE/home_robot" "$HOME/capstone_ws/src/home_robot"
ls -l "$HOME/capstone_ws/src"
echo "완료. 다음: bash tools/ollama_start.sh  ->  cd ~/capstone_ws && colcon build --symlink-install"
