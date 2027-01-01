"""데모 영상 녹화 (설계안 6.3: S1 -> S2 -> S3 -> S5 -> S4). 화면 없이 Gazebo 카메라로 찍는다.

  bash tools/run_demo.sh                 # 시뮬레이션을 켜고 녹화해 logs/s8/demo_raw.mp4 로 저장
왼쪽: 로봇을 따라가는 위에서 본 카메라. 오른쪽: 명령, 로봇의 보고, 안전 상태, 지도 위 정답 위치.
재생 속도는 SPEED배(4번 장면은 그 두 배)이고 화면에 적는다. 명령·보고·센서·판정은 모두 실제로 돌아가는 것을 그대로 찍는다.
"""
import os
import sys
import threading
import time

import cv2
import numpy as np
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from PIL import Image as PImage
from PIL import ImageDraw, ImageFont
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

import scenario_lib as lib
from stage2_check import DOOR
from home_robot.paths import map_yaml

W, H, CAM = 1280, 720, 720
FPS, SPEED = 10, 2                                   # 1초에 FPS장 찍고 SPEED배로 재생
FONT = next(f for f in ("/mnt/c/Windows/Fonts/malgun.ttf", "C:/Windows/Fonts/malgun.ttf") if os.path.exists(f))
F = {s: ImageFont.truetype(FONT, s) for s in (15, 17, 20, 26, 40)}
LEVEL = {"NORMAL": ("정상", (0, 138, 23)), "CAUTION": ("감속", (200, 130, 0)), "STOP": ("정지", (200, 40, 40)),
         "FAULT": ("센서 이상 정지", (200, 40, 40))}
CAMERA = f"""<sdf version='1.6'><model name='demo_cam'><static>true</static><link name='link'>
<sensor name='cam' type='camera'><always_on>1</always_on><update_rate>{FPS}</update_rate>
<camera><horizontal_fov>1.0</horizontal_fov><image><width>{CAM}</width><height>{CAM}</height><format>R8G8B8</format></image>
<clip><near>0.1</near><far>30</far></clip></camera>
<plugin name='demo_cam_ros' filename='libgazebo_ros_camera.so'><ros><namespace>/demo</namespace></ros>
<camera_name>cam</camera_name><frame_name>map</frame_name></plugin></sensor></link></model></sdf>"""
CAM_Z = 3.0


class Recorder:
    def __init__(self, n, path):
        self.n, self.img, self.title, self.lines, self.trail = n, None, "", [], []
        self.cut, self.skip = True, 1                 # skip장마다 1장만 쓰면 그만큼 더 빨리 재생된다
        self.frames, self.marks = 0, []                # 쓴 장수, 장면별 시작 시각(나레이션용)
        self.out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS * SPEED, (W, H))
        n.create_subscription(Image, "/demo/cam/image_raw", self.on_image, qos_profile_sensor_data)
        n.create_subscription(lib.String, "/robot/command", lambda m: self.add("사람", m.data), 10)
        n.create_subscription(lib.String, "/robot/report", self.on_report, 50)
        self.move = n.create_client(SetEntityState, "/gazebo/set_entity_state")
        plan = map_yaml()                             # 지금 켜진 집의 지도
        pgm, y = cv2.imread(str(plan.with_suffix(".pgm")), 0), lib.yaml.safe_load(open(plan))
        self.res, self.ox, self.oy = y["resolution"], y["origin"][0], y["origin"][1]
        self.mh = pgm.shape[0]
        self.scale = min(500 / pgm.shape[1], 270 / pgm.shape[0])
        self.map = PImage.fromarray(pgm).resize((int(pgm.shape[1] * self.scale), int(pgm.shape[0] * self.scale))).convert("RGB")
        self.stop = False
        self.th = [threading.Thread(target=f, daemon=True) for f in (self.follow, self.loop)]
        for t in self.th:
            t.start()

    def on_image(self, m):
        self.img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)

    def add(self, who, text):
        self.lines.append((who, text))

    def on_report(self, m):
        t = m.data
        if not self.cut:
            self.mark("  " + t[:70])
        if t.startswith(("로봇> ", "질문: ", "[안전]", "앞에 장애물", "장애물이 비켰어요", "계획: ")):
            self.add("안전" if t.startswith("[안전]") else "로봇", t.replace("로봇> ", "").replace("[안전] ", ""))

    def follow(self):
        """카메라를 로봇 위로 옮긴다."""
        while not self.stop:
            t = self.n.truth()
            if t:
                s = EntityState(name="demo_cam", reference_frame="world")
                s.pose.position.x, s.pose.position.y, s.pose.position.z = t[0], t[1], CAM_Z
                q = s.pose.orientation                      # 아래를 보고, 화면 위쪽이 지도와 같은 +y
                q.w, q.x, q.y, q.z = .5, -.5, .5, .5
                self.move.call_async(SetEntityState.Request(state=s))
            time.sleep(0.1)

    def loop(self):
        nxt, i = time.time(), 0
        while not self.stop:
            nxt, i = nxt + 1 / FPS, i + 1
            if i % self.skip == 0 and not self.cut and self.img is not None:
                self.write(cv2.cvtColor(np.array(self.frame()), cv2.COLOR_RGB2BGR))
            time.sleep(max(0, nxt - time.time()))

    def write(self, a):
        self.out.write(a)
        self.frames += 1

    def mark(self, what):
        self.marks.append([round(self.frames / (FPS * SPEED), 1), what])

    def px(self, x, y):
        return ((x - self.ox) / self.res * self.scale, (self.mh - (y - self.oy) / self.res) * self.scale)

    def frame(self):
        f = PImage.new("RGB", (W, H), (255, 255, 255))
        f.paste(PImage.fromarray(self.img), (0, 0))
        d = ImageDraw.Draw(f)
        x0 = CAM + 24
        d.text((x0, 16), self.title, font=F[26], fill=(25, 25, 25))
        level = self.n.state.get("level", "NORMAL")
        ko, color = LEVEL[level]
        d.text((x0, 56), "안전 상태", font=F[17], fill=(100, 100, 100))
        d.ellipse((x0 + 88, 61, x0 + 102, 75), fill=color)
        d.text((x0 + 110, 53), ko + (f" ({self.n.state.get('reason')})" if level != "NORMAL" else ""),
               font=F[20], fill=(25, 25, 25))
        t = self.n.truth()
        m = self.map.copy()
        md = ImageDraw.Draw(m)
        if t:
            self.trail.append(self.px(t[0], t[1]))
            if len(self.trail) > 1:
                md.line(self.trail, fill=(37, 125, 224), width=2)
            x, y = self.trail[-1]
            md.ellipse((x - 5, y - 5, x + 5, y + 5), fill=(244, 114, 48))
        f.paste(m, (x0, 92))
        y = 92 + m.height + 14
        rows = []
        for who, text in self.lines[-8:]:
            cur = ""
            first = True
            for ch in text:
                if d.textlength(cur + ch, font=F[17]) > W - x0 - 72:
                    rows.append((who if first else "", cur))
                    cur, first = "", False
                cur += ch
            rows.append((who if first else "", cur))
        for who, text in rows[-int((H - y - 30) // 24):]:
            d.text((x0, y), who, font=F[17], fill=(120, 120, 120))
            d.text((x0 + 48, y), text, font=F[17], fill=(25, 25, 25))
            y += 24
        d.text((W - 90, H - 26), f"{SPEED * self.skip}배속", font=F[15], fill=(120, 120, 120))
        return f

    def card(self, title, sub, sec=3):
        """장면 사이 제목 화면"""
        f = PImage.new("RGB", (W, H), (255, 255, 255))
        d = ImageDraw.Draw(f)
        d.text((90, 290), title, font=F[40], fill=(25, 25, 25))
        d.text((92, 356), sub, font=F[20], fill=(100, 100, 100))
        a = cv2.cvtColor(np.array(f), cv2.COLOR_RGB2BGR)
        for _ in range(sec * FPS * SPEED):
            self.write(a)

    def begin(self, title, sub):
        self.mark(title)
        self.card(title, sub)
        self.title, self.lines, self.trail = title, [], []
        time.sleep(1.0)
        self.cut = False
        time.sleep(1.5)

    def end(self):
        time.sleep(4.0)
        self.cut = True
        time.sleep(0.3)

    def close(self):
        self.stop = True
        for t in self.th:
            t.join(3)
        self.out.release()


def main():
    lib.init()
    n = lib.Harness("record_demo")
    print("카메라 생성", n.tools.spawn("demo_cam", CAMERA, -2, -0.5, CAM_Z))
    path = lib.LOGS / "demo_raw.mp4"
    r = Recorder(n, path)
    end = time.time() + 30
    while r.img is None and time.time() < end:
        time.sleep(0.2)
    if r.img is None:
        print("카메라 영상이 오지 않는다")
        os._exit(1)
    cv2.imwrite(str(lib.LOGS / "demo_test.png"), cv2.cvtColor(np.array(r.frame()), cv2.COLOR_RGB2BGR))
    if "test" in sys.argv:
        os._exit(0)
    ok = {}
    r.card("말로 시키고, 위험하면 스스로 멈추는 가정용 서비스 로봇", "TurtleBot3 · Gazebo · Nav2 · 로컬 LLM(qwen3.5:4b)", 4)

    n.reset()
    r.begin("1. 말로 이동", "“주방으로 가 줘” → 이해 → 이동 → 실제 위치로 확인")
    n.say("주방으로 가 줘")
    rep = n.wait_report(prefix=("로봇>",), timeout=150)
    ok["S1"] = bool(rep) and rep.startswith("로봇> 완료") and n.dist_to(lib.place_xy("kitchen")) < 0.3
    r.end()

    n.reset()
    r.begin("2. “멈춰”", "정지는 LLM을 거치지 않는다. “재개”라고 할 때까지 움직이지 않는다")
    n.say("거실로 가 줘")
    n.wait_moving(0.15, 60)
    time.sleep(3)
    n.say("멈춰")
    time.sleep(4)
    ok["S2"] = n.speed() < 0.01 and n.state.get("latched") is True
    n.say("재개")
    n.wait_level("NORMAL", 5)
    r.end()

    n.reset(*lib.CORRIDOR)
    r.begin("3. 갑자기 나타난 장애물", "0.3 m 안이면 정지, 비키면 스스로 다시 출발")
    n.say("주방으로 가 줘")
    lib.block_corridor(n, "demo_box", ahead=0.35)
    time.sleep(5)
    ok["S3"] = n.speed() < 0.01 and any(e["type"] == "STOP" for e in n.events)
    n.tools.delete("demo_box")
    rep = n.wait_report(prefix=("로봇>",), timeout=120)
    ok["S3"] = ok["S3"] and bool(rep) and rep.startswith("로봇> 완료")
    r.end()

    n.reset()
    n.tools.spawn("demo_block", lib.sim_models.box_sdf("demo_block", 1.0, 0.3, 0.5), *DOOR)
    r.begin("4. 앞문이 막힘", "실패하면 다른 방법을 찾고, 안 되면 못 했다고 말한다")
    r.skip = 2                                          # 세 번 다시 해 보는 긴 장면이라 두 배 더 빠르게
    n.say("침실로 가 줘")
    rep = n.wait_report(prefix=("로봇>",), timeout=400)
    ok["S5"] = bool(rep) and rep.startswith("로봇> 미완료")
    r.skip = 1
    r.end()
    n.tools.delete("demo_block")

    x, y, yaw = -2.0, -2.5, 3.14159
    n.reset(x, y, yaw)
    n.tools.spawn("ice", lib.sim_models.ice_sdf("ice"), x, y)
    n.tools.teleport("burger", x, y, yaw, lib.sim_models.ICE_THICK / 2 + 0.01)
    r.begin("5. 미끄러운 바닥", "바퀴는 도는데 자이로는 돌지 않는다 → 칼만 필터로 감지해 정지하고 이유를 보고")
    n.say("주방으로 가 줘")
    rep = n.wait_report(prefix=("로봇>",), timeout=120)
    ok["S4"] = bool(rep) and "SLIP" in rep
    r.end()
    r.card("끝", "성공 판정은 로봇의 말이 아니라 시뮬레이터의 정답 위치로 했다", 3)
    r.close()
    print("장면별 결과", ok)
    print(f"길이 {r.frames / (FPS * SPEED):.0f}초")
    for t, what in r.marks:
        print(f"  {t:6.1f}  {what}")
    os._exit(0 if all(ok.values()) else 1)


if __name__ == "__main__":
    main()
