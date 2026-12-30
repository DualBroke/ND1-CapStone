"""시뮬레이션 도구 점검: 정답 위치, TF(AMCL) 위치, 순간이동, 상자 생성, 안전 상태.

  (sim_start, app_start 뒤) python3 tools/smoke_sim.py
"""
import json
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "home_robot"))
from home_robot import sim_models                    # noqa: E402
from home_robot.sim_tools import SimTools            # noqa: E402


def main():
    rclpy.init()
    n = Node("smoke_sim")
    tools = SimTools(n)
    tf = Buffer()
    TransformListener(tf, n)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    state, events = {}, []
    n.create_subscription(String, "/safety/state", lambda m: state.update(json.loads(m.data)), latched)
    n.create_subscription(String, "/safety/event", lambda m: events.append(m.data), 20)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    time.sleep(3)

    def tfpose():
        try:
            t = tf.lookup_transform("map", "base_footprint", Time())
            return (round(t.transform.translation.x, 3), round(t.transform.translation.y, 3))
        except Exception as e:
            return repr(e)[:60]

    print("정답 위치:", tools.truth, " TF 위치:", tfpose())
    print("안전 상태:", state)
    ok_tp = tools.reset_robot(-1.0, -1.5, 1.57)
    time.sleep(2)
    print("순간이동", ok_tp, "-> 정답:", tools.truth, " TF:", tfpose())
    ok_box = tools.spawn("smoke_box", sim_models.box_sdf("smoke_box"), -1.0, -0.5)
    time.sleep(1)
    print("상자 생성", ok_box, " 삭제", tools.delete("smoke_box"))
    tools.reset_robot(-2.0, -0.5, 0.0)
    time.sleep(2)
    print("원위치 -> 정답:", tools.truth, " TF:", tfpose())
    print("10초 동안 가만히 두고 안전 사건 확인")
    events.clear()
    time.sleep(10)
    print("안전 상태:", state, "\n사건:", events)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
