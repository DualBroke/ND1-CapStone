"""지도(maps/house.pgm)에 1 m 격자, 좌표, places.yaml 장소를 겹쳐 PNG로 저장한다.

  python tools/map_preview.py [home]     -> maps/house_preview.png (home: maps/home_preview.png)
장소 좌표를 정하거나 고칠 때 이 그림을 보고 흰색(빈 공간)에 있는지 확인한다.
"""
import sys
from pathlib import Path

import yaml
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1] / "home_robot"
SCALE = 8                                   # 칸 하나를 8픽셀로


def font(size):
    for name in ["malgun.ttf", "C:/Windows/Fonts/malgun.ttf",
                 "/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "DejaVuSans.ttf"]:
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def main(name="house"):
    map_yaml, out = ROOT / f"maps/{name}.yaml", ROOT / f"maps/{name}_preview.png"
    meta = yaml.safe_load(open(map_yaml, encoding="utf-8"))
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    im = Image.open(Path(map_yaml).parent / meta["image"]).convert("RGB")
    w, h = im.size
    im = im.resize((w * SCALE, h * SCALE), Image.NEAREST)
    d = ImageDraw.Draw(im)
    f, fb = font(14), font(16)

    def px(x, y):                            # 지도 좌표 [m] -> 그림 픽셀
        return (x - ox) / res * SCALE, (h - (y - oy) / res) * SCALE

    import math
    for gx in range(math.ceil(ox), math.floor(ox + w * res) + 1):
        X, _ = px(gx, 0)
        d.line([(X, 0), (X, h * SCALE)], fill=(120, 170, 255) if gx else (255, 80, 80), width=1)
        d.text((X + 2, 2), f"x={gx}", fill=(40, 90, 200), font=f)
    for gy in range(math.ceil(oy), math.floor(oy + h * res) + 1):
        _, Y = px(0, gy)
        d.line([(0, Y), (w * SCALE, Y)], fill=(120, 170, 255) if gy else (255, 80, 80), width=1)
        d.text((2, Y + 2), f"y={gy}", fill=(40, 90, 200), font=f)

    places = yaml.safe_load(open(ROOT / "config/places.yaml", encoding="utf-8"))
    for group, color in [("places", (0, 150, 0)), ("via", (230, 120, 0))]:
        for name, p in (places.get(group) or {}).items():
            X, Y = px(p["x"], p["y"])
            d.ellipse([X - 7, Y - 7, X + 7, Y + 7], fill=color)
            d.text((X + 9, Y - 9), f"{name} {(p.get('ko') or [''])[0]}", fill=color, font=fb)
    for z in places.get("forbidden") or []:
        x0, y0 = px(z["xmin"], z["ymax"])
        x1, y1 = px(z["xmax"], z["ymin"])
        d.rectangle([x0, y0, x1, y1], outline=(220, 0, 0), width=3)
        d.text((x0 + 3, y0 + 3), z["name"], fill=(220, 0, 0), font=fb)
    X, Y = px(-2.0, -0.5)
    d.rectangle([X - 5, Y - 5, X + 5, Y + 5], outline=(200, 0, 200), width=2)
    d.text((X + 8, Y + 4), "시작", fill=(200, 0, 200), font=f)
    im.save(out)
    print(out, im.size)


if __name__ == "__main__":
    main(*sys.argv[1:])
