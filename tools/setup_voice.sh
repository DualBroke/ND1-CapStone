#!/usr/bin/env bash
# 마이크 입력 준비 (선택, sudo 없이, 약 300 MB).  bash tools/setup_voice.sh
#   1) 음성 인식 패키지 sherpa-onnx 를 ~/.local/home_robot_stt 에 따로 설치 (ROS2의 파이썬 패키지는 그대로 둔다)
#   2) SenseVoice 모델(한국어 포함, CPU용)을 ~/.cache/stt_models 에 내려받기. 이후에는 인터넷이 필요 없다
set -e -o pipefail
T="$HOME/.local/home_robot_stt"
M="$HOME/.cache/stt_models"
N=sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17

echo "[1/2] sherpa-onnx -> $T"
[ -d "$T/sherpa_onnx" ] || pip3 install -q --no-deps --target "$T" sherpa-onnx==2.0.4 sherpa-onnx-core==2.0.4

echo "[2/2] 모델 -> $M/$N"
if [ ! -f "$M/$N/.done" ]; then
  mkdir -p "$M" && cd "$M"
  curl -fL "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/$N.tar.bz2" | tar xj
  touch "$N/.done"
fi
[ -e /usr/lib/x86_64-linux-gnu/libpulse-simple.so.0 ] || echo "libpulse0 이 없다: sudo apt install libpulse0"
echo "완료. 마이크 시험: python3 tools/mic_check.py"
