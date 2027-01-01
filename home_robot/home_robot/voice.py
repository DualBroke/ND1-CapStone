"""마이크 -> 문장. 인터넷 없이 PC 안에서 인식한다 (SenseVoice, sherpa-onnx, CPU).

  설치: bash tools/setup_voice.sh     시험: python3 tools/mic_check.py
  Voice(on_text).start()   말 한 마디가 끝날 때마다 on_text(문장, 말을 시작한 시각)을 부른다.
패키지는 ~/.local/home_robot_stt 에 따로 두고 sys.path 맨 뒤에 붙인다. ROS2가 쓰는 numpy 등을 바꾸지 않기 위해서다.
녹음은 메모리에서만 쓰고 파일로 남기지 않는다.
"""
import collections
import ctypes
import os
import re
import sys
import threading
import time
from pathlib import Path

import numpy as np
import yaml

from .paths import config_dir
from .stopwords import RESUME, STOP

RATE, FRAME = 16000, 480                              # 30 ms
PACKAGES = Path.home() / ".local/home_robot_stt"
MODEL = Path.home() / ".cache/stt_models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17"
HELP = "마이크를 열지 못했어요. Windows PowerShell에서 `wsl --shutdown`을 한 뒤 WSL을 다시 켜 주세요(켜 둔 WSL 작업은 모두 꺼져요)."


class Mic:
    """PulseAudio(WSLg)에서 16 kHz 모노로 읽는다. libpulse0만 있으면 되고 파이썬 패키지는 필요 없다."""

    class Spec(ctypes.Structure):
        _fields_ = [("format", ctypes.c_int), ("rate", ctypes.c_uint32), ("channels", ctypes.c_uint8)]

    class Attr(ctypes.Structure):
        _fields_ = [(k, ctypes.c_uint32) for k in ("maxlength", "tlength", "prebuf", "minreq", "fragsize")]

    def __init__(self):
        if os.path.exists("/mnt/wslg/PulseServer"):
            os.environ.setdefault("PULSE_SERVER", "unix:/mnt/wslg/PulseServer")
        self.lib = ctypes.CDLL("libpulse-simple.so.0")
        self.lib.pa_simple_new.restype = ctypes.c_void_p
        self.lib.pa_simple_read.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p]
        err, auto = ctypes.c_int(), 0xFFFFFFFF
        self.s = self.lib.pa_simple_new(          # 2 = 녹음, 3 = 16비트 리틀엔디언
            None, b"home_robot", 2, None, b"mic", ctypes.byref(self.Spec(3, RATE, 1)), None,
            ctypes.byref(self.Attr(auto, auto, auto, auto, FRAME * 2)), ctypes.byref(err))
        if not self.s:
            raise OSError(f"{HELP} (PulseAudio 오류 {err.value})")
        self.buf = ctypes.create_string_buffer(FRAME * 2)

    def read(self):
        err = ctypes.c_int()
        if self.lib.pa_simple_read(self.s, self.buf, FRAME * 2, ctypes.byref(err)) < 0:
            raise OSError(f"마이크가 끊겼다 (PulseAudio 오류 {err.value})")
        return np.frombuffer(self.buf.raw, np.int16).astype(np.float32) / 32768


class Segmenter:
    """소리 크기로 말 한 마디를 잘라 낸다. 기준은 주변 소음(최근 3초의 아래쪽 20%)에 맞춰 바뀐다."""

    def __init__(self, ratio=3.0, floor=0.004, end=0.5, shortest=0.2, longest=8.0):
        self.ratio, self.floor = ratio, floor
        self.end, self.shortest, self.longest = (int(s * RATE / FRAME) for s in (end, shortest, longest))
        self.noise = collections.deque(maxlen=100)
        self.pre = collections.deque(maxlen=12)       # 첫소리가 잘리지 않게 앞 0.36초를 붙인다
        self.talk, self.loud, self.quiet, self.level = [], 0, 0, 0.0

    def push(self, frame):
        """말이 끝났으면 그 소리(배열), 아니면 None"""
        self.level = float(np.sqrt(np.mean(frame ** 2)))
        limit = max(self.floor, self.ratio * float(np.percentile(self.noise, 20))) if self.noise else self.floor
        loud = self.level > limit
        if not self.talk:
            self.pre.append(frame)
            self.noise.append(self.level)
            self.loud = self.loud + 1 if loud else 0
            if self.loud >= 3:
                self.talk, self.quiet = list(self.pre), 0
            return None
        self.talk.append(frame)
        self.loud += loud
        self.quiet = 0 if loud else self.quiet + 1
        full = len(self.talk) >= self.longest
        if self.quiet < self.end and not full:
            return None
        if full:                                      # 계속 시끄러운 곳: 지금 소리를 새 소음 기준으로 삼는다
            self.noise.extend(float(np.sqrt(np.mean(f ** 2))) for f in self.talk[-100:])
        out = np.concatenate(self.talk) if self.loud >= self.shortest else None
        self.talk, self.loud = [], 0
        self.pre.clear()
        return out


def known_words():
    places = yaml.safe_load((config_dir() / "places.yaml").read_text(encoding="utf-8"))
    names = [k for g in ("places", "via") for p in (places.get(g) or {}).values() for k in p["ko"]]
    return [w for w in {*names, *STOP, *RESUME} if len(w) > 1]


def join_words(text, words):
    """인식 결과에 섞인 띄어쓰기를 아는 낱말 안에서만 없앤다 ("거 실로 가" -> "거실로 가")"""
    for w in words:
        text = re.sub(r"\s*".join(map(re.escape, w.replace(" ", ""))), w, text)
    return re.sub(r"\s+", " ", text).strip()


def sound_problem(audio, noise):
    """소리가 나쁘면 그 이유와 할 일, 괜찮으면 ''. noise: 말하지 않을 때의 소리 크기"""
    size = float(np.percentile(np.sqrt(np.mean(audio[:len(audio) // FRAME * FRAME].reshape(-1, FRAME) ** 2, axis=1)), 80))
    if np.mean(np.abs(audio) > 0.97) > 0.002:
        return "소리가 너무 커서 찌그러짐: 마이크에서 조금 떨어지거나 Windows 마이크 음량을 낮추세요"
    if size < 0.01:
        return "소리가 너무 작음: 마이크에 가까이 대고 말하세요"
    if size < 5 * noise:
        return "주변 소음이 큼: 마이크에 가까이 대고 말하거나 조용한 곳에서 말하세요"
    return ""


class Recognizer:
    def __init__(self):
        if not (MODEL / "model.int8.onnx").exists() or not PACKAGES.exists():
            raise OSError("음성 인식이 설치되지 않았어요. 캡스톤 폴더에서 `bash tools/setup_voice.sh`를 실행해 주세요.")
        if str(PACKAGES) not in sys.path:
            sys.path.append(str(PACKAGES))
        import sherpa_onnx
        self.r = sherpa_onnx.OfflineRecognizer.from_sense_voice(
            model=str(MODEL / "model.int8.onnx"), tokens=str(MODEL / "tokens.txt"),
            num_threads=2, language="ko", use_itn=False)
        self.words = known_words()

    def text(self, audio):
        s = self.r.create_stream()
        s.accept_waveform(RATE, audio)
        self.r.decode_stream(s)
        t = join_words(s.result.text, self.words)
        return "" if t in ("그", ".") else t          # 말이 없는 소리는 늘 "그"로 나왔다


class Voice:
    def __init__(self, on_text, mic=Mic):
        self.on_text, self.mic, self.error = on_text, mic, None
        self.ready, self.seg = threading.Event(), Segmenter()
        self.problem = ""                             # 마지막에 들은 소리의 문제

    def start(self, timeout=10.0):
        """들을 준비가 되면 True. 소리 서버가 멈춰 있으면 여는 데서 끝없이 기다리므로 시간을 제한한다."""
        threading.Thread(target=self._run, daemon=True).start()
        end = time.time() + timeout
        while time.time() < end and not self.ready.is_set() and not self.error:
            time.sleep(0.05)
        if not self.ready.is_set() and not self.error:
            self.error = HELP + " (소리 서버가 응답하지 않음)"
        return self.ready.is_set() and not self.error

    def _run(self):
        try:
            rec = Recognizer()
            mic = self.mic()
            mic.read()
            if self.error:                            # 늦게 열림: 이미 포기했다고 알렸으므로 쓰지 않는다
                return
            self.ready.set()
            while True:
                audio = self.seg.push(mic.read())
                if audio is not None:
                    began = time.time() - len(audio) / RATE
                    self.problem = sound_problem(audio, float(np.percentile(self.seg.noise, 20)))
                    text = rec.text(audio)
                    if text:
                        self.on_text(text, began)
        except (OSError, ImportError) as e:
            late = self.ready.is_set()
            self.error = str(e)
            if late:
                print(f"\n[마이크] {e} 키보드 입력은 계속 돼요.")
