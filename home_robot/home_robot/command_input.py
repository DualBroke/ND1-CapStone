"""터미널 입력 -> /robot/command,  /robot/report 와 /safety/event 를 화면에 보여 준다.

  ros2 run home_robot command_input
  ros2 run home_robot command_input --mic     # 키보드와 마이크 둘 다 (먼저 bash tools/setup_voice.sh)
  "끝"을 입력하면 끝난다. "멈춰"는 바로 정지, "재개"는 정지를 푼다.
마이크: 정지하는 말은 언제나 듣고 바로 보낸다. 다른 명령은 Enter를 누른 뒤 LISTEN초 안에 시작한 한 마디만 보낸다.
옆 사람의 말이나 TV 소리에 로봇이 움직이지 않게 하기 위해서다.
잘못 들은 말은 아는 명령과 소리로 비교해 고친다(hear.py). 애매하면 보내기 전에 묻는다: 맞으면 Enter, 아니면 다시 말한다.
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

from . import care, speech
from .hear import understand
from .stopwords import is_stop

LISTEN = 8.0      # Enter를 누른 뒤 말을 시작할 때까지 기다리는 시간 [s]
CONFIRM = 15.0    # "이 말이 맞나요?"에 Enter로 답할 수 있는 시간 [s]
YES = ("응", "네", "예", "맞아", "그래", "어")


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
        self.answering = False                        # 로봇의 질문에 대답하는 중 (아무 말이나 할 수 있다)
        self.guess, self.guessed = "", 0.0            # 확인을 기다리는 말, 물은 시각
        self.saying, self.said_end = "", 0.0          # 로봇이 말하는 문장, 끝난 시각 (말하는 중이면 inf)
        self.create_subscription(String, "/robot/speaking", self.on_speaking, 10)

    def start_mic(self):
        from .voice import Voice
        print("마이크를 준비하는 중...")
        self.voice = Voice(self.on_voice)
        if self.voice.start():
            print("마이크 준비됨. Enter를 누르고 말하세요. \"멈춰\", \"불이야\", \"도와줘\"는 Enter 없이도 들어요.")
        else:
            print(f"[마이크] {self.voice.error}\n키보드로는 계속 쓸 수 있어요.")
            self.voice = None

    def on_speaking(self, msg):
        d = json.loads(msg.data)
        self.saying, self.said_end = d["text"], float("inf") if d["on"] else time.time()
        if not d["on"] and d.get("ask"):
            self.asked, self.answering = time.time(), True

    def echo(self, text, began):
        """로봇이 방금 스피커로 낸 말이 마이크로 되돌아온 것인가"""
        if began > self.said_end + 0.7:
            return False
        return mostly_in(text, self.saying) or mostly_in(text, speech.sound(self.saying))      # 화면의 119를 소리로는 일일구라고 읽는다

    def on_voice(self, text, began):
        if self.echo(text, began):
            return
        if is_stop(text) or len(text) <= 20 and care.shout(text):      # "불이야", "살려 줘"도 Enter를 기다리지 않는다
            return self.send(text, text)
        if not (self.asked and self.asked - 0.5 <= began <= self.asked + LISTEN):
            return self.show(f"[들은 말] {text}  (보내지 않음: Enter를 누르고 말하세요)")
        if self.guess and text.rstrip(".!") in YES:
            return self.confirm()
        kind, best = understand(text)
        if kind == "send" or self.answering:
            return self.send(best if kind == "send" else text, text)
        hint = f"\n  {self.voice.problem}" if self.voice and self.voice.problem else ""
        self.asked = time.time()                      # 다시 말할 수 있게 계속 듣는다
        if kind == "ask":
            self.guess, self.guessed = best, time.time()
            self.show(f"[들은 말] {text}{hint}\n  '{best}'가 맞나요? 맞으면 Enter, 아니면 다시 말하거나 입력하세요.")
        else:
            self.guess = ""
            self.show(f"[들은 말] {text}{hint}\n  못 알아들었어요. 다시 말해 주세요. (듣고 있어요)")

    def show(self, line):
        print(f"\r{line}\n명령> ", end="", flush=True)

    def send(self, text, heard=""):
        self.asked, self.answering, self.guess = 0.0, False, ""
        if heard:
            self.show(f"[들은 말] {heard}" + (f"  -> {text}" if text != heard else ""))
        self.pub.publish(String(data=text))

    def confirm(self):
        """확인을 기다리던 말을 보낸다. 없거나 오래됐으면 False"""
        if not self.guess or time.time() - self.guessed > CONFIRM:
            self.guess = ""
            return False
        text = self.guess
        self.send(text)
        self.show(f"보냄: {text}")
        return True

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
                print("글자가 깨져서 읽지 못했어요. 다시 입력해 주세요.")
                continue
            if text == "끝":
                break
            if text:
                node.send(text)
            elif node.voice and not node.confirm():
                node.asked, node.answering = time.time(), False
                print("듣고 있어요. 말하세요.")
    except (KeyboardInterrupt, EOFError):
        pass
    rclpy.try_shutdown()
    spinner.join(2.0)  # 받는 스레드가 끝난 뒤에 노드를 지운다 (먼저 지우면 Aborted 로 끝난다)
    node.destroy_node()


if __name__ == "__main__":
    main()
