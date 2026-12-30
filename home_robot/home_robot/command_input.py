"""터미널 입력 -> /robot/command,  /robot/report 와 /safety/event 를 화면에 보여 준다.

  ros2 run home_robot command_input
  "끝"을 입력하면 끝난다. "멈춰"는 바로 정지, "재개"는 정지를 푼다.
"""
import json
import threading

import rclpy
from rclpy.node import Node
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


def main():
    rclpy.init()
    node = CommandInput()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        while rclpy.ok():
            text = input("명령> ").strip()
            if text == "끝":
                break
            if text:
                node.pub.publish(String(data=text))
    except (KeyboardInterrupt, EOFError):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
