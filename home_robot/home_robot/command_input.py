"""터미널 입력 -> /robot/command,  /robot/report 와 /safety/event 를 화면에 보여 준다.

  ros2 run home_robot command_input
  "끝"을 입력하면 끝난다. "멈춰"는 바로 정지, "재개"는 정지를 푼다.
"""
import json
import readline  # noqa: F401  불러오기만 해도 input()의 백스페이스가 한글을 글자 단위로 지운다
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class CommandInput(Node):
    def __init__(self):
        super().__init__("command_input")
        self.pub = self.create_publisher(String, "/robot/command", 10)
        self.create_subscription(String, "/robot/report", lambda m: print(f"\r{m.data}\n명령> ", end=""), 10)
        self.create_subscription(String, "/safety/event", self.on_event, 10)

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
    except (KeyboardInterrupt, EOFError):
        pass
    rclpy.try_shutdown()
    spinner.join(2.0)  # 받는 스레드가 끝난 뒤에 노드를 지운다 (먼저 지우면 Aborted 로 끝난다)
    node.destroy_node()


if __name__ == "__main__":
    main()
