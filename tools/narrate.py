"""나레이션 대본을 Windows 한국어 음성으로 읽어 영상에 넣는다 (Windows 파이썬, PyAV 필요. 인터넷을 쓰지 않는다)

  python tools/narrate.py docs/나레이션_대본_사람형로봇.md docs/데모영상_사람형로봇.mp4 docs/데모영상_사람형로봇_합성음성.mp4

대본의 표에서 시각과 읽을 말을 가져온다. 다음 줄이 시작하기 전에 끝나도록 빠르기를 고른다. 화면은 다시 압축하지 않는다.
사람이 직접 녹음하는 것을 대신할 수는 없다. 제출 규칙이 합성 음성을 받는지 먼저 확인한다.
"""
import json
import re
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

import av
import numpy as np

HZ, GAP = 22050, 0.35          # 다음 말과 띄우는 시간 [초]
PS = r"""param($list)
Add-Type -AssemblyName System.Speech
$f = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(22050, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono)
$s = New-Object System.Speech.Synthesis.SpeechSynthesizer
$s.SelectVoice(($s.GetInstalledVoices() | Where-Object { $_.VoiceInfo.Culture.Name -eq 'ko-KR' } | Select-Object -First 1).VoiceInfo.Name)
foreach ($j in (Get-Content -Raw -Encoding UTF8 $list | ConvertFrom-Json)) { $s.Rate = $j.rate; $s.SetOutputToWaveFile($j.wav, $f); $s.Speak($j.text) }
$s.SetOutputToNull()
"""


def script(path):
    """대본의 표 -> [(초, 말), ...]"""
    rows = re.findall(r"^\| (\d+):(\d\d) \|[^|]*\| ([^|]+) \|", Path(path).read_text(encoding="utf-8"), re.M)
    return [(int(m) * 60 + int(s), text.strip()) for m, s, text in rows]


def read(wav):
    with wave.open(str(wav)) as w:
        a = np.frombuffer(w.readframes(w.getnframes()), np.int16)
    loud = np.nonzero(np.abs(a) > 200)[0]                       # 앞뒤의 조용한 부분을 뗀다
    return a[max(0, loud[0] - 1000):loud[-1] + 2500] if len(loud) else a


def speak(lines, folder):
    """rate별로 읽은 소리. lines: [(번호, 말, 빠르기)]"""
    jobs = [{"text": t, "rate": r, "wav": str(folder / f"{k}_{r}.wav")} for k, t, r in lines]
    (folder / "jobs.json").write_text(json.dumps(jobs, ensure_ascii=False), encoding="utf-8")
    (folder / "say.ps1").write_text(PS, encoding="utf-8-sig")
    subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(folder / "say.ps1"), str(folder / "jobs.json")], check=True)
    return {k: read(folder / f"{k}_{r}.wav") for k, _, r in lines}


def main(md, src, out):
    lines, inp = script(md), av.open(src)
    v = inp.streams.video[0]
    total = float(inp.duration / av.time_base)
    room = [b - a[0] - GAP for a, b in zip(lines, [x[0] for x in lines[1:]] + [total])]
    with tempfile.TemporaryDirectory() as d:
        d, sound, left = Path(d), {}, list(range(len(lines)))
        for rate in range(0, 7):                                # 보통 빠르기부터, 자리에 안 들어가는 것만 조금씩 빠르게
            got = speak([(k, lines[k][1], rate) for k in left], d)
            for k in left[:]:
                if len(got[k]) / HZ <= room[k] or rate == 6:
                    sound[k] = got[k], rate
                    left.remove(k)
            if not left:
                break
    mix = np.zeros(int(total * HZ), np.int32)
    for k, (t, text) in enumerate(lines):
        a, i = sound[k][0], int((t + 0.15) * HZ)
        a = a[:len(mix) - i]
        mix[i:i + len(a)] += a
        print(f"{t // 60}:{t % 60:02d}  {len(a) / HZ:4.1f}초 / {room[k]:4.1f}초  빠르기 +{sound[k][1]}{'  넘침' if len(a) / HZ > room[k] else ''}  {text[:30]}")
    pcm = np.clip(mix * (0.8 * 32767 / max(1, np.abs(mix).max())), -32767, 32767).astype(np.int16)
    with av.open(out, "w", options={"movflags": "faststart"}) as o:
        ov, oa = o.add_stream_from_template(v), o.add_stream("aac", rate=44100, layout="mono")
        oa.bit_rate = 96000
        for p in inp.demux(v):
            if p.dts is not None:
                p.stream = ov
                o.mux(p)
        f = av.AudioFrame.from_ndarray(pcm[None], format="s16", layout="mono")
        f.sample_rate, f.pts = HZ, 0
        r = av.AudioResampler(format="fltp", layout="mono", rate=44100)
        fifo = av.AudioFifo()
        for x in [*r.resample(f), *r.resample(None)]:
            x.pts = None
            fifo.write(x)
        n = 0
        while (x := fifo.read(1024, partial=True)) is not None:
            x.pts, n = n, n + x.samples
            for p in oa.encode(x):
                o.mux(p)
        for p in oa.encode(None):
            o.mux(p)
    inp.close()


if __name__ == "__main__":
    main(*sys.argv[1:4])
