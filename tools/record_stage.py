"""상황판(http://localhost:8095)을 영상으로 저장한다. Windows 파이썬에서 실행한다(크롬이나 엣지를 화면 없이 띄워 찍는다).

  pip install websocket-client opencv-python
  python tools/record_stage.py 저장할파일.mp4 [초] [배속] [주소]        예: python tools/record_stage.py 불끄기.mp4 200 4
상황판(ros2 run home_robot stage)을 먼저 켠다. 배속은 화면 왼쪽 아래에 적힌다. Ctrl+C로 일찍 끝내면 그때까지가 저장된다.
"""
import base64
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.request

import cv2
import numpy as np
import websocket

W, H, OUT_FPS = 1920, 1080, 24
BROWSERS = [r"C:\Program Files\Google\Chrome\Application\chrome.exe", r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]


class Page:
    def __init__(self, url):
        self.k, port = 0, 9400 + os.getpid() % 500
        exe = next(b for b in BROWSERS if os.path.exists(b))
        self.p = subprocess.Popen([exe, "--headless=new", f"--remote-debugging-port={port}", "--remote-allow-origins=*", f"--window-size={W},{H}", "--hide-scrollbars", "--mute-audio",
                                   "--user-data-dir=" + tempfile.mkdtemp(prefix="stage_"), "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(60):
            try:
                tab = next(t for t in json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/json")) if t["type"] == "page")
                break
            except OSError:
                time.sleep(0.2)
        self.ws = websocket.create_connection(tab["webSocketDebuggerUrl"])
        self.do("Emulation.setDeviceMetricsOverride", width=W, height=H, deviceScaleFactor=1, mobile=False)
        while "errorText" in self.do("Page.navigate", url=url):
            time.sleep(1)                       # 상황판이 켜지기를 기다린다
        time.sleep(2)

    def do(self, method, **params):
        self.k += 1
        self.ws.send(json.dumps({"id": self.k, "method": method, "params": params}))
        while (r := json.loads(self.ws.recv())).get("id") != self.k:
            pass
        return r.get("result", {})

    def shot(self):
        d = self.do("Page.captureScreenshot", format="jpeg", quality=92)
        return cv2.imdecode(np.frombuffer(base64.b64decode(d["data"]), np.uint8), cv2.IMREAD_COLOR)

    def close(self):
        self.ws.close()
        self.p.terminate()


def main(out, sec=120.0, speed=2.0, url="http://localhost:8095/"):
    page, n = Page(url), 0
    film = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), OUT_FPS, (W, H))
    t0 = time.time()
    json.dump({"start": t0, "speed": speed, "fps": OUT_FPS}, open(out[:-4] + ".json", "w"))
    try:
        while (t := time.time() - t0) < sec:
            im = page.shot()
            if speed != 1:
                cv2.putText(im, f"x{speed:g}", (22, H - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (90, 90, 90), 2, cv2.LINE_AA)
            want = int(t / speed * OUT_FPS) + 1           # 찍는 데 걸린 시간만큼 같은 장면을 채워 시간을 맞춘다
            for _ in range(want - n):
                film.write(im)
            n = max(n, want)
            time.sleep(max(0.0, max(0.2, 0.8 * speed / OUT_FPS) - (time.time() - t0 - t)))
    except KeyboardInterrupt:
        pass
    finally:
        film.release()
        page.close()
    print(f"{out}: {n / OUT_FPS:.0f}초 ({time.time() - t0:.0f}초를 {speed:g}배로)")


if __name__ == "__main__":
    a = sys.argv[1:]
    main(a[0], *map(float, a[1:3]), *a[3:4])
