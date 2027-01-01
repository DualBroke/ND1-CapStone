"""찍은 화면(film.mp4)과 상황판(stage.mp4)을 자르고 이어 발표용 영상을 만든다. Windows 파이썬: pip install av opencv-python pillow

  python tools/cut_film.py 장면표.json 만들파일.mp4
장면표: [{"title": "제목", "sub": "설명", "sec": 3},                                        제목 화면
         {"dir": "logs/s61", "from": 12, "to": 40, "view": "film|stage|both", "speed": 4, "text": "자막"}, ...]
from, to: 찍기 시작한 뒤의 시각 [초] (film 기준). 상황판은 두 영상이 시작한 시각의 차이로 맞춘다.
"""
import json
import sys
from fractions import Fraction
from pathlib import Path

import av
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1920, 1080, 24
FONT = "C:/Windows/Fonts/malgunbd.ttf"
F = {s: ImageFont.truetype(FONT, s) for s in (30, 40, 44, 64, 84)}
BACK, INK, INK2 = (14, 18, 22), (240, 243, 245), (160, 171, 181)


class Clip:
    """시각을 말하면 그때의 장면을 준다"""

    def __init__(self, folder, name):
        p = Path(folder) / f"{name}.mp4"
        self.c, self.info = cv2.VideoCapture(str(p)), json.load(open(p.with_suffix(".json")))
        self.fps, self.k, self.im = self.c.get(cv2.CAP_PROP_FPS) / self.info.get("speed", 1), -1, None

    def at(self, t):
        want = max(0, int(t * self.fps))
        if want < self.k or want > self.k + 200:
            self.c.set(cv2.CAP_PROP_POS_FRAMES, want)
            self.k = want - 1
        while self.k < want:
            if not self.c.grab():
                return self.im
            self.k += 1
        ok, im = self.c.retrieve()
        self.im = im if ok else self.im
        return self.im


def card(title, sub):
    im = Image.new("RGB", (W, H), BACK)
    d = ImageDraw.Draw(im)
    big = F[84] if max(map(len, title.split("\n"))) < 22 else F[64]
    d.multiline_text((W / 2, H / 2 - 60), title, font=big, fill=INK, anchor="mm", align="center", spacing=24)
    d.multiline_text((W / 2, H / 2 + 60 + 50 * title.count("\n")), sub, font=F[40], fill=INK2, anchor="mm", align="center", spacing=14)
    return cv2.cvtColor(np.array(im), cv2.COLOR_RGB2BGR)


def layer(text, speed, right=W - 22):
    """자막과 배속 표시 (한 번만 그려 두고 덮는다)"""
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    if text:
        x0, y0, x1, y1 = d.multiline_textbbox((W / 2, H - 78), text, font=F[44], anchor="mm", align="center", spacing=10)
        d.rounded_rectangle((x0 - 30, y0 - 18, x1 + 30, y1 + 20), 16, fill=(8, 12, 16, 215))
        d.multiline_text((W / 2, H - 78), text, font=F[44], fill=(*INK, 255), anchor="mm", align="center", spacing=10)
    if speed > 1.2:
        s = f"{speed:g}배속"
        w = d.textlength(s, font=F[30])
        d.rounded_rectangle((right - w - 40, 8, right, 54), 12, fill=(38, 48, 58, 230))
        d.text((right - w / 2 - 20, 30), s, font=F[30], fill=(*INK, 255), anchor="mm")
    a = np.array(im)
    return cv2.cvtColor(a[..., :3], cv2.COLOR_RGB2BGR).astype(np.float32), a[..., 3:].astype(np.float32) / 255


def main(plan, out):
    box = av.open(out, "w")
    s = box.add_stream("libx264", rate=Fraction(FPS))
    s.width, s.height, s.pix_fmt, s.options = W, H, "yuv420p", {"crf": "24", "preset": "medium"}
    clips, n, marks = {}, 0, []

    def put(im):
        nonlocal n
        for p in s.encode(av.VideoFrame.from_ndarray(im, format="bgr24")):
            box.mux(p)
        n += 1

    for z in json.load(open(plan, encoding="utf-8")):
        marks.append((n / FPS, z.get("title") or z.get("text", "")))
        if "title" in z:
            im = card(z["title"], z.get("sub", ""))
            for _ in range(int(z.get("sec", 3) * FPS)):
                put(im)
            continue
        c = clips.setdefault(z["dir"], {})
        for v in ("film", "stage") if z["view"] == "both" else (z["view"],):
            if v not in c:
                c[v] = Clip(z["dir"], v)
        gap = 0.0
        if z["view"] != "film":
            gap = json.load(open(Path(z["dir"]) / "film.json"))["start"] - c["stage"].info["start"]
        speed = z.get("speed", 1)
        top, mask = layer(z.get("text", ""), speed, W - 22 if z["view"] == "film" else W // 2 + 60)
        for k in range(int((z["to"] - z["from"]) / speed * FPS)):
            t = z["from"] + k * speed / FPS
            if z["view"] == "both":                      # 왼쪽 위 3인칭 화면, 왼쪽 아래 예행연습 칸, 오른쪽 지도
                s0 = c["stage"].at(t + gap)
                im = np.full((H, W, 3), BACK[::-1], np.uint8)
                im[:60] = s0[:60]
                im[68:68 + 1000, 890:890 + 1012] = s0[68:1068, 435:1447]
                im[68:68 + 478, 20:20 + 850] = cv2.resize(c["film"].at(t), (850, 478), interpolation=cv2.INTER_AREA)
                a, b = z.get("card", (374, 660))         # 상황판 오른쪽 줄에서 보여 줄 높이
                part = cv2.resize(s0[a:b, 1460:1902], None, fx=1.7, fy=1.7, interpolation=cv2.INTER_CUBIC)[:500]
                im[566:566 + part.shape[0], 20:20 + part.shape[1]] = part
            else:
                im = c[z["view"]].at(t + (gap if z["view"] == "stage" else 0))
                if im.shape[1] != W:
                    im = cv2.resize(im, (W, H), interpolation=cv2.INTER_CUBIC)
            im = (im * (1 - mask) + top * mask).astype(np.uint8)
            put(im)
    for p in s.encode():
        box.mux(p)
    box.close()
    print(f"{out}: {n / FPS:.0f}초, {Path(out).stat().st_size / 1e6:.1f} MB")
    for t, w in marks:
        print(f"  {int(t // 60)}:{t % 60:04.1f}  {w}")


if __name__ == "__main__":
    main(*sys.argv[1:3])
