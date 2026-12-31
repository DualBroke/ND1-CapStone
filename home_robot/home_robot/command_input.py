"""터미널 입력 -> /robot/command,  /robot/report 와 /safety/event 를 화면에 보여 준다.

  ros2 run home_robot command_input
  ros2 run home_robot command_input --mic     # 키보드와 마이크 둘 다 (먼저 bash tools/setup_voice.sh)
  "끝"을 입력하면 끝난다. "멈춰"는 바로 정지, "재개"는 정지를 푼다.
마이크: 정지하는 말은 언제나 듣고 바로 보낸다. 다른 명령은 그냥 Enter를 누른 뒤 LISTEN초 안에 시작한 한 마디만 보낸다.
옆 사람의 말이나 TV 소리에 로봇이 움직이지 않게 하기 위해서다.
로봇이 묻거나 깨운 뒤에는 Enter 없이도 대답을 듣는다. 로봇이 스피커로 낸 말은 명령으로 듣지 않는다.
"""
import difflib
import json
import readline  # noqa: F401  불러오기만 해도 input()의 백스페이스가 한글을 글자 단위로 지운다
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .stopwords import is_stop

LISTEN = 8.0      # Enter를 누른 뒤 말을 시작할 때까지 기다리는 시간 [s]


def mostly_in(text, spoken):
    """text의 글자 대부분이 spoken에 차례로 이어져 있는가 (띄어쓰기·문장부호는 무시)"""
    a, b = ("".join(c for c in s if c.isalnum()) for s in (text, spoken))
    same = sum(m.size for m in difflib.SequenceMatcher(None, a, b, False).get_matching_blocks() if m.size > 1)
    return bool(a) and same / len(a) >= 0.7


class CommandInput(Node):
    def __init__(self):
        super().__init__("command_input")
        self.pub = self.create_publisher(String, "/robot/command", 10)
        self.create_subscription(String, "/robot/report", lambda m: print(f"\r{m.data}\n명령> ", end=""), 10)
        self.create_subscription(String, "/safety/event", self.on_event, 10)
        self.voice, self.asked = None, 0.0            # 마이크, Enter를 누른 시각 (0 = 누르지 않음)
        self.saying, self.said_end = "", 0.0          # 로봇이 말하는 문장, 끝난 시각 (말하는 중이면 inf)
        self.create_subscription(String, "/robot/speaking", self.on_speaking, 10)

    def start_mic(self):
        from .voice import Voice
        print("마이크를 준비하는 중...")
        self.voice = Voice(self.on_voice)
        if self.voice.start():
            print("마이크 준비됨. 그냥 Enter를 누르고 말하세요. \"멈춰\"는 Enter 없이도 듣습니다.")
        else:
            print(f"[마이크] {self.voice.error}\n키보드로는 계속 쓸 수 있습니다.")
            self.voice = None

    def on_speaking(self, msg):
        d = json.loads(msg.data)
        self.saying, self.said_end = d["text"], float("inf") if d["on"] else time.time()
        if not d["on"] and d.get("ask"):
            self.asked = time.time()

    def echo(self, text, began):
        """로봇이 방금 스피커로 낸 말이 마이크로 되돌아온 것인가"""
        if began > self.said_end + 0.7:
            return False
        return mostly_in(text, self.saying)

    def on_voice(self, text, began):
        if self.echo(text, began):
            return
        if is_stop(text):
            note = ""
        elif self.asked and self.asked - 0.5 <= began <= self.asked + LISTEN:
            note, self.asked = "", 0.0
        else:
            note = "  (보내지 않음: Enter를 누르고 말하세요)"
        print(f"\r[들은 말] {text}{note}\n명령> ", end="", flush=True)
        if not note:
            self.pub.publish(String(data=text))

    def on_event(self, msg):
        e = json.loads(msg.data)
        print(f"\r[안전] {e.get('type')} {e.get('reason', '')} {e.get('detail', '')}\n명령> ", end="")


def spin(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 는 아래 except 에서만 처리한다
    node = CommandInput()
    spinner = threading.Thread(target=spin, args=(node,), daemon=True)
    spinner.start()
    if "--mic" in sys.argv:
        node.start_mic()
    try:
        while rclpy.ok():
            try:
                text = input("명령> ").strip()
            except UnicodeDecodeError:  # 글자가 깨져 들어와도 프로그램은 끝나지 않는다
                print("글자가 깨져서 읽지 못했습니다. 다시 입력해 주세요.")
                continue
            if text == "끝":
                break
            if text:
                node.pub.publish(String(data=text))
            elif node.voice:
                node.asked = time.time()
                print("듣고 있습니다. 말하세요.")
    except (KeyboardInterrupt, EOFError):
        pass
    rclpy.try_shutdown()
    spinner.join(2.0)  # 받는 스레드가 끝난 뒤에 노드를 지운다 (먼저 지우면 Aborted 로 끝난다)
    node.destroy_node()


if __name__ == "__main__":
    main()
