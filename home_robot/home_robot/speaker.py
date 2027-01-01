"""말하기 노드: 로봇의 말을 PC 스피커로 읽는다. Windows에 들어 있는 한국어 음성을 쓴다(인터넷 없이).

  /robot/say      {"text": ..., "volume": 0~100}   깨우기·안내처럼 소리로 하는 말
  /robot/report   "로봇> ", "질문: "으로 시작하는 줄. 이미 말한 내용은 다시 읽지 않는다
  /safety/event   멈추면 짧게 말한다 (무엇을 말할지는 speech.py)
  /robot/speaking {"text": ..., "on": true/false, "ask": 대답을 기다리나}   마이크가 로봇 자신의 말을 명령으로 듣지 않게 알린다
환경변수 CAPSTONE_MUTE=1 이면 소리를 내지 않고 시간만 보낸다(자동 시험).
WSL의 소리 서버가 아니라 powershell.exe를 거치므로 WSLg 소리가 멈춰 있어도 들린다.
"""
import json
import os
import queue
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from . import speech

PS = """[Console]::InputEncoding=[Text.Encoding]::UTF8; Add-Type -AssemblyName System.Speech
$s=New-Object System.Speech.Synthesis.SpeechSynthesizer
$v=$s.GetInstalledVoices()|?{$_.VoiceInfo.Culture.Name -eq 'ko-KR'}|select -First 1
if(-not $v){'NOVOICE';exit}; $s.SelectVoice($v.VoiceInfo.Name); 'READY'
while($null -ne ($l=[Console]::In.ReadLine())){$p=$l.Split('|',2); $s.Volume=[int]$p[0]; $s.Speak($p[1]); 'DONE'}"""


def seconds(text):
    return 0.6 + 0.13 * len(text)


class Speaker(Node):
    def __init__(self):
        super().__init__("speaker")
        self.q, self.p, self.said = queue.Queue(), None, []      # said: 이번 명령에서 이미 소리로 한 말
        self.pub = self.create_publisher(String, "/robot/speaking", 10)
        self.create_subscription(String, "/robot/say", self.on_say, 10)
        self.create_subscription(String, "/robot/report", self.on_report, 50)
        self.create_subscription(String, "/safety/event", self.on_safety, 20)
        self.mute = os.environ.get("CAPSTONE_MUTE") == "1" or not self.open()
        self.get_logger().info("말하기 시작" + (" (소리 끔)" if self.mute else ""))
        threading.Thread(target=self.run, daemon=True).start()

    def open(self):
        try:
            self.p = subprocess.Popen(["powershell.exe", "-NoProfile", "-Command", PS], stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, cwd="/mnt/c")
            if b"READY" in self.p.stdout.readline():
                return True
            self.get_logger().warn("Windows에 한국어 음성이 없다. 설정 > 시간 및 언어 > 음성에서 추가한다.")
        except OSError as e:
            self.get_logger().warn(f"소리를 낼 수 없다({e}). 글로만 알린다.")
        return False

    def on_say(self, m):
        d = json.loads(m.data)
        self.said.append(d["text"])
        self.q.put((d["text"], int(d.get("volume", 70)), bool(d.get("ask"))))

    def on_report(self, m):
        if m.data.startswith("명령: "):
            self.said.clear()
        if t := speech.report(m.data, self.said):
            self.q.put((t, 70, m.data.startswith("질문: ")))

    def on_safety(self, m):
        e = json.loads(m.data)
        if e.get("type") == "STOP" and e.get("latched"):       # 멈추라는데 밀린 말을 이어서 하지 않는다. 가장 크게 하는 말(화재)은 남긴다
            keep = []
            while not self.q.empty():
                keep += [x for x in [self.q.get()] if x[1] >= 100]
            for x in keep:
                self.q.put(x)
        if t := speech.safety(e):
            self.q.put((t, 70, False))

    def run(self):
        while True:
            text, volume, ask = self.q.get()
            text = " ".join(text.split())
            self.pub.publish(String(data=json.dumps({"text": text, "on": True}, ensure_ascii=False)))
            try:
                if self.mute:
                    time.sleep(seconds(text) / 4)
                else:
                    self.p.stdin.write(f"{volume}|{speech.sound(text)}\n".encode())
                    self.p.stdin.flush()
                    self.p.stdout.readline()
            except OSError as e:
                self.get_logger().warn(f"말하기가 끊겼다({e})")
                self.mute = True
            self.pub.publish(String(data=json.dumps({"text": text, "on": False, "ask": ask}, ensure_ascii=False)))


def main():
    rclpy.init()
    node = Speaker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if node.p:
        node.p.kill()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
