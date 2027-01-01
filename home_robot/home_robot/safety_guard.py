"""안전 감시 노드: LLM 없이 위급 정지, 이상 감지, 정지 유지(래치)를 맡는다. (설계안 4.4)

정지 방법은 모두 같다: Nav2 목표 전체 취소 + /cmd_vel 0, 정지 상태인 동안 0 속도를 계속 보낸다.

| 등급    | 원인 (reason)                                   | 재개                         |
| CAUTION | NEAR_OBSTACLE(근접 0.5 m), SLIP(미끄러짐 초기)   | 조건이 풀리면 자동            |
| STOP    | OBSTACLE(근접 0.3 m)                             | 2초 동안 0.5 m 밖이면 자동    |
| STOP 래치 | USER_STOP, E_STOP, IMPACT, SLIP(지속), STUCK   | 사람이 "재개"                 |
| FAULT 래치 | SCAN_DROPOUT, IMU_DROPOUT, ODOM_DROPOUT, SCAN_INVALID, SENSOR_MISSING | 사람이 "재개" |

설계안과 다르게 정한 것 (이유는 각 함수 설명):
- 근접 감시는 앞으로 가라는 명령(cmd_vel 선속도 > 0)이 있을 때만 본다.
- 센서 끊김은 센서 메시지의 시각끼리 비교한다 (/clock이 10 Hz라 0.1초 판정에 쓸 수 없다).
- 막힘·근접·충격 판정의 시간도 센서 메시지 시각(sensor_now)으로 잰다. 벽시계로 재면 느린 PC에서 시뮬레이션이
  실제보다 느리게 갈 때, 멀쩡히 가는 로봇을 '3초 동안 못 움직였다'고 보고 멈춘다(2026-12-31, 0.1배속에서 재현).
- LiDAR inf(3.5 m 안에 아무것도 없음)는 정상 값으로 본다. 마당처럼 트인 곳에서는 대부분이 inf다.
- 근접 정지가 obstacle_hold초 넘게 풀리지 않으면 정지를 풀고 resumed="timeout"으로 알린다.
  에이전트는 이때 OBSTACLE_STOP 실패를 받아 다른 길을 찾는다 (그대로 두면 영원히 못 움직인다).

/safety/state : {"level", "reason", "latched", "value", "resumed", "time"} (JSON, 래치 QoS, 1 Hz 재발행)
/safety/event : 사건 하나마다 JSON (reporter가 문장으로 바꾸고 기록한다)
/robot/pace   : 에이전트가 바라는 속도 {"v", "w", "soft", "why"} (사람형만, pace.py). 1.5초 넘게 안 오면 Nav2에 정해진 속도로 돌아간다
/safety/speed : {"v": 지금 낼 수 있는 속도, "why": 그 까닭, "wet": 미끄러운 곳의 이름} 그래프용
/safety/slip  : [ω_odom, ω_imu, ω_kf, 경계(3σ), 검정값, 편향] 미끄러짐 그래프용
"""
import json
import math
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Empty, Float64MultiArray, String

from . import pace, skills, things
from .kalman import SlipDetector
from .stopwords import is_resume, is_stop

NAV_ACTIONS = ["/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints"]
LATCHED = {"USER_STOP", "E_STOP", "IMPACT", "SLIP", "STUCK"}
PARAMS = {
    "zero_rate": 20.0,                       # 정지 중 0 속도 발행 주기 [Hz]
    "scan_topic": "/scan", "imu_topic": "/imu", "odom_topic": "/odom",
    "use_proximity": True, "use_stuck": True, "use_slip": True, "use_impact": True,
    "use_dropout": True,
    # 근접 (전방 ±front_deg, LiDAR 중심 기준 거리)
    "front_deg": 30.0, "caution_dist": 0.5, "stop_dist": 0.3, "clear_dist": 0.5,
    "clear_time": 2.0, "obstacle_hold": 10.0, "slow_percent": 50.0, "wet_percent": 40.0, "forward_min": 0.01,
    # 막힘 (엔코더 오도메트리)
    "stuck_speed": 0.05, "stuck_time": 3.0, "stuck_move": 0.03,
    # 미끄러짐 (칼만 필터, 설계안 4.4 (4))
    "gyro_sd": 2.0e-4, "odom_w_sd": 0.08, "kf_q": 1.0e-4, "bias_correct": True,
    "slip_n": 8, "slip_stop_n": 60, "slip_min_w": 0.05,
    # 충격 (IMU 수평 가속도)
    "impact_accel": 20.0, "impact_window": 1, "impact_cmd_look": 0.5,
    "impact_accel_change": 32.0, "impact_change_look": 0.15,
    # 센서 끊김·이상
    "scan_timeout": 0.5, "imu_timeout": 0.1, "odom_timeout": 0.5, "invalid_ratio": 0.5,
    "missing_wall": 10.0,
}
SPEEDS = ["max_velocity", "min_velocity", "max_accel", "max_decel"]
SLIP_KEYS = ["gyro_sd", "odom_w_sd", "kf_q", "bias_correct", "slip_n", "slip_stop_n", "slip_min_w"]


class SafetyGuard(Node):
    def __init__(self):
        super().__init__("safety_guard")
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in PARAMS}
        self.add_on_set_parameters_callback(self.on_params)   # 실험 중 임계값을 바꿀 수 있게
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state = {"level": "NORMAL", "reason": "", "latched": False, "value": None,
                      "resumed": "", "time": time.time()}
        self.pub_state = self.create_publisher(String, "/safety/state", latched)
        self.pub_event = self.create_publisher(String, "/safety/event", 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_limit = self.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.pub_slip = self.create_publisher(Float64MultiArray, "/safety/slip", 10)
        self.pub_impact = self.create_publisher(Float64MultiArray, "/safety/impact", 10)
        self.cancel = {a: self.create_client(CancelGoal, a + "/_action/cancel_goal")
                       for a in NAV_ACTIONS}
        self.create_subscription(String, "/robot/command", self.on_command, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, latched)
        self.create_subscription(Empty, "/robot/estop", lambda _: self.stop("E_STOP", "/robot/estop"), 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(LaserScan, self.p["scan_topic"], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, self.p["imu_topic"], self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.p["odom_topic"], self.on_odom, 20)

        # 감시에 쓰는 값
        self.cmd_seen, self.nudged, self.runs = 0.0, -1.0, 0
        self.cmd_v, self.cmd_w, self.cmd_time = 0.0, 0.0, 0.0     # 마지막 0이 아닌 명령 (센서 시각)
        self.front, self.front_at = float("inf"), 0.0             # 앞에서 가장 가까운 점까지의 거리와 그쪽 방향
        self.pose = None                    # 지도에서의 위치. 앞에 있는 것이 기억해 둔 가구인지 볼 때만 쓴다
        self.clear_since = None
        self.stamp = {}                     # 센서별 마지막 메시지 시각 (시뮬레이션 시간)
        self.wall = {}                      # 센서별 마지막 수신 (벽시계)
        self.start_wall = time.time()
        self.slip_det = SlipDetector(**{k: self.p[k] for k in SLIP_KEYS})
        self.odom_hist = []                 # (센서 시각, x, y) 막힘 판정용
        self.cmd_hist, self.last_drop = [], 0.0
        self.wheel, self.last_change = (0.0, 0.0), 0.0        # 마지막 좌우 바퀴 명령, 그것이 바뀐 시각
        self.acc = []                       # 최근 수평 가속도 (ax, ay) 충격 판정용
        self.peak, self.peak_at = None, 0.0 # 그래프로 보낼 가장 큰 가속도와 마지막으로 보낸 시각
        self.stuck_since = None
        self.limit_on = False
        self.wet, self.normal_speed = None, None            # 미끄러운 곳의 이름, Nav2에 원래 정해진 속도와 가속
        self.asked_at, self.start_ask, self.set_at = 0.0, None, None      # 그 값을 물은 때, 처음 물은 때, 바꿔 달라고 보내고 답을 기다리기 시작한 때
        self.pace, self.pace_at = None, 0.0                 # 에이전트가 바라는 속도와 그것을 받은 때
        self.sent, self.sent_at, self.limits = None, 0.0, None      # Nav2에 마지막으로 보낸 속도와 그때, velocity_smoother에 넣은 값
        self.pub_speed = self.create_publisher(String, "/safety/speed", 10)
        self.create_subscription(String, "/robot/pace", self.on_pace, 10)
        self.ask_speed = self.create_client(GetParameters, "/velocity_smoother/get_parameters")
        self.set_speed = self.create_client(SetParameters, "/velocity_smoother/set_parameters")

        self.create_timer(1.0 / self.p["zero_rate"], self.hold)
        self.create_timer(0.05, self.watch)
        skills.load_places()
        things.known()                      # 가구 목록을 미리 읽는다. 잘못됐으면 멈춰야 할 때가 아니라 켤 때 알게 된다
        self.create_timer(1.0, self.publish_state)
        self.publish_state()
        self.get_logger().info("안전 감시 시작: " + ", ".join(
            k[4:] for k in PARAMS if k.startswith("use_") and self.p[k]))

    def on_params(self, params):
        for q in params:
            if q.name in self.p and not q.name.endswith("_topic"):
                self.p[q.name] = q.value
                if q.name in SLIP_KEYS:
                    self.slip_det.set(**{q.name: q.value})
        return SetParametersResult(successful=True)

    # ---------- 상태 바꾸기 ----------
    def set_state(self, level, reason, latched, value=None, resumed=""):
        what = things.ahead(self.pose, self.front, self.front_at) if reason in ("OBSTACLE", "NEAR_OBSTACLE") else ""
        self.state = {"level": level, "reason": reason, "latched": latched, "value": value,
                      "resumed": resumed, "time": time.time(), "what": what}
        self.publish_state()
        if self.pace is None:
            self.speed_limit(level == "CAUTION")
        else:
            self.set_pace()

    def stop(self, reason, detail="", value=None, level="STOP"):
        t0 = time.time()
        self.pub_cmd.publish(Twist())                     # 먼저 0 속도
        for client in self.cancel.values():               # Nav2 목표 전체 취소
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())
        was = self.state["level"]
        latched = level == "FAULT" or reason in LATCHED
        self.set_state(level, reason, latched, value)
        self.event(level, reason=reason, detail=detail, value=value, what=self.state["what"], before=was, latched=latched,
                   handled_ms=round((time.time() - t0) * 1000, 1))
        self.get_logger().warn(f"{level}: {reason} {detail} {value if value is not None else ''}")

    def caution(self, reason, value):
        if self.state["level"] == "NORMAL":
            self.set_state("CAUTION", reason, False, value)
            self.event("CAUTION", reason=reason, value=value, what=self.state["what"])

    def normal(self, resumed, detail=""):
        before, what = self.state["reason"], self.state.get("what", "")
        self.set_state("NORMAL", "", False, None, resumed)
        self.event("RESUME", reason=before, detail=detail, resumed=resumed, what=what)

    def speed_limit(self, on):
        if on != self.limit_on:
            self.limit_on = on
            m = SpeedLimit(percentage=True, speed_limit=self.p["slow_percent"] if on else 0.0)
            self.pub_limit.publish(m)

    def busy_latched(self):
        return self.state["latched"]

    # ---------- 입력 ----------
    def on_command(self, msg):
        if is_stop(msg.data):
            self.stop("USER_STOP", msg.data)
        elif is_resume(msg.data) and self.state["level"] != "NORMAL":
            self.normal("user", msg.data)
            self.slip_det.reset()
            self.stuck_since = None

    def on_cmd(self, msg):
        self.cmd_seen = self.sensor_now()
        # 충격 판정용: 최근 impact_cmd_look초 동안 명령 속도(바퀴 속도로 환산)가 줄었으면 시각을 적어 둔다
        now, v = self.sensor_now(), (abs(msg.linear.x), abs(msg.angular.z) * 0.08)
        self.cmd_hist = [h for h in self.cmd_hist if now - h[0] < self.p["impact_cmd_look"]] + [(now, *v)]
        if any(max(h[k] for h in self.cmd_hist) - self.cmd_hist[-1][k] > 0.02 for k in (1, 2)):
            self.last_drop = now
        wheel = (msg.linear.x - msg.angular.z * 0.08, msg.linear.x + msg.angular.z * 0.08)
        if max(abs(wheel[0] - self.wheel[0]), abs(wheel[1] - self.wheel[1])) > 0.005:
            self.last_change = now
        self.wheel = wheel
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.cmd_v, self.cmd_w, self.cmd_time = msg.linear.x, msg.angular.z, now
        else:
            self.cmd_v, self.cmd_w = 0.0, 0.0

    def on_pose(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z))

        self.on_wet(skills.slippery_at(p.x, p.y, 0.45 + max(0.0, self.cmd_v - pace.BASE)))      # 문턱을 넘기 전에 다 늦추도록 0.45 m 앞에서부터. 빠르면 더 일찍

    def on_wet(self, place):
        """젖은 바닥에 들어가면 속도와 가속을 줄이고, 나오면 되돌린다. 바퀴가 헛도는 것은 급하게 돌거나 출발할 때다.
        /speed_limit은 앞으로 가는 속도만 줄이므로, 도는 속도까지 정하는 velocity_smoother의 값을 바꾼다."""
        if place == self.wet or not self.known_speed():
            return
        before, self.wet = self.wet, place
        self.smooth()
        self.event("NOTICE" if place else "RESUME", reason="SLIPPERY", what=skills.ko(place or before), resumed="" if place else "clear")
        if self.pace is not None:
            self.set_pace()

    def known_speed(self):
        """Nav2에 정해진 속도를 아는가. 모르면 물어 둔다. 켜질 때는 답이 사라지기도 해서, 알 때까지 1초마다 다시 묻는다"""
        if self.normal_speed:
            return True
        now = time.time()
        self.start_ask = self.start_ask or now
        if now - self.asked_at > 1.0 and self.ask_speed.service_is_ready():
            self.asked_at = now

            def got(f):
                v = [list(x.double_array_value) for x in f.result().values]
                if not self.normal_speed and len(v) == len(SPEEDS) and all(len(x) == 3 for x in v):      # Nav2가 아직 켜지는 중이면 비어 있다
                    self.normal_speed = dict(zip(SPEEDS, v))
            self.ask_speed.call_async(GetParameters.Request(names=SPEEDS)).add_done_callback(got)
        if now - self.start_ask > 10.0:
            self.start_ask = now
            self.get_logger().warning("Nav2의 속도를 알아내지 못해 상황에 맞는 속도와 젖은 바닥 감속이 켜지지 않았습니다. 다시 묻는 중입니다.")
        return False

    def smooth(self):
        """velocity_smoother의 가장 큰 속도와 가속. 젖은 바닥에서는 모두 wet_percent로"""
        p, k = self.fresh_pace(), self.p["wet_percent"] / 100 if self.wet else 1.0
        new = {n: [x * k for x in v] for n, v in self.normal_speed.items()}
        if p and not self.wet:
            new["max_velocity"], new["min_velocity"] = [pace.FAST, 0.0, p["w"]], [new["min_velocity"][0], 0.0, -p["w"]]
            for n in ("max_accel", "max_decel"):
                new[n] = [new[n][0] * p["soft"], 0.0, new[n][2]]
        now = time.time()
        if new != self.limits or self.set_at and now - self.set_at > 1.0:      # 받았다는 답이 1초 안에 없으면 다시 보낸다
            self.limits, self.set_at = new, now

            def done(f):
                if self.limits is new and all(x.successful for x in f.result().results):
                    self.set_at = None
            self.set_speed.call_async(SetParameters.Request(parameters=[
                Parameter(name=n, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=v)) for n, v in new.items()])).add_done_callback(done)

    # ---------- 상황에 맞는 속도 (pace.py) ----------
    def on_pace(self, m):
        self.pace, self.pace_at = json.loads(m.data), time.time()
        self.set_pace()

    def fresh_pace(self):
        return self.pace if self.pace and time.time() - self.pace_at < 1.5 else None

    def set_pace(self):
        """에이전트가 바라는 속도를 앞이 트인 거리, 장애물, 젖은 바닥에 맞춰 줄여 Nav2에 알린다"""
        if not self.known_speed():
            return
        p, base = self.fresh_pace(), self.normal_speed["max_velocity"][0]
        v, why = (p["v"], p["why"]) if p else (base, "보통 속도")
        if v > (room := pace.ahead(self.front, self.p["caution_dist"])):
            v, why = room, "앞이 가까움"
        if self.state["level"] == "CAUTION" and v > base * self.p["slow_percent"] / 100:
            v, why = base * self.p["slow_percent"] / 100, "미끄러짐" if self.state["reason"] == "SLIP" else "장애물 가까이"
        if self.wet and v > base * self.p["wet_percent"] / 100:
            v, why = base * self.p["wet_percent"] / 100, "젖은 바닥"
        self.smooth()
        now = time.time()
        if self.sent is None or abs(v - self.sent) > 0.015 or now - self.sent_at > 1.0:      # 놓친 것이 있어도 1초 안에 맞춰지게 되풀이한다
            self.sent, self.sent_at = v, now
            self.pub_limit.publish(SpeedLimit(percentage=True, speed_limit=100.0 * v / base))
        self.show_speed(v, why)

    def show_speed(self, v, why):
        self.pub_speed.publish(String(data=json.dumps({"v": round(v, 3), "why": why, "wet": skills.ko(self.wet) if self.wet else ""}, ensure_ascii=False)))

    def sensor_now(self):
        """가장 최근 센서 메시지의 시각 [초]. 시뮬레이션이 느려지면 같이 느려진다."""
        return max(self.stamp.values(), default=0.0)

    def seen(self, name, header):
        self.stamp[name] = header.stamp.sec + header.stamp.nanosec * 1e-9
        self.wall[name] = time.time()

    def on_scan(self, m):
        self.seen("scan", m.header)
        n = len(m.ranges)
        if n == 0:
            return
        bad = sum(1 for r in m.ranges if math.isnan(r) or (math.isfinite(r) and r < m.range_min))
        if self.p["use_dropout"] and bad / n > self.p["invalid_ratio"] and not self.busy_latched():
            self.stop("SCAN_INVALID", f"유효하지 않은 값 {bad}/{n}", round(bad / n, 2), level="FAULT")
            return
        half = math.radians(self.p["front_deg"])
        d, at = float("inf"), 0.0
        for i, r in enumerate(m.ranges):
            a = math.atan2(math.sin(m.angle_min + i * m.angle_increment),
                           math.cos(m.angle_min + i * m.angle_increment))
            if abs(a) <= half and math.isfinite(r) and r >= m.range_min:
                d, at = min((d, at), (r, a))
        self.front, self.front_at = d, at
        if self.p["use_proximity"]:
            self.proximity(d)
        if self.pace is not None:
            self.set_pace()

    def proximity(self, d):
        """근접 장애물. 앞으로 가라는 명령이 있을 때만 판정한다.
        제자리 회전 중에 벽이 앞에 오는 경우까지 멈추면, 벽은 비키지 않으므로 다시 출발하지 못한다."""
        s = self.state
        if s["level"] == "STOP" and s["reason"] == "OBSTACLE":
            if d >= self.p["clear_dist"]:
                self.clear_since = self.clear_since or time.time()
                if time.time() - self.clear_since >= self.p["clear_time"]:
                    self.normal("clear", f"{self.p['clear_time']:.0f}초 동안 {self.p['clear_dist']} m 밖")
            else:
                self.clear_since = None
                if time.time() - s["time"] > self.p["obstacle_hold"]:
                    self.normal("timeout", f"{self.p['obstacle_hold']:.0f}초 넘게 장애물이 그대로")
            return
        forward = self.cmd_v > self.p["forward_min"] and self.sensor_now() - self.cmd_time < 0.5
        if s["latched"]:
            return
        if forward and d < self.p["stop_dist"]:
            self.clear_since = None
            self.stop("OBSTACLE", "전방", round(d, 3))
        elif forward and d < self.p["caution_dist"]:
            self.caution("NEAR_OBSTACLE", round(d, 3))
        elif s["level"] == "CAUTION" and s["reason"] == "NEAR_OBSTACLE" and d >= self.p["caution_dist"]:
            self.normal("clear")

    def on_imu(self, m):
        self.seen("imu", m.header)
        # 칼만 필터 갱신 (정지 중이면 편향도 추정한다, kalman.py)
        now = self.sensor_now()
        self.slip_det.imu(m.angular_velocity.z, now, self.cmd_v == 0.0 and self.cmd_w == 0.0)
        # 충격: 정지·감속 명령이 없었는데 수평 가속도가 갑자기 크면 충돌로 본다.
        # 크기만 보면 안 된다: 예비 실험(tools/calibrate.py)에서 0.22 m/s로 가다 스스로 급정지할 때 40.7,
        # 상자에 부딪힐 때 45.2 m/s²로 거의 같았다 (속도가 한 번에 0이 되는 것은 둘 다 같다).
        self.acc.append((m.linear_acceleration.x, m.linear_acceleration.y))
        if len(self.acc) > self.p["impact_window"]:
            self.acc.pop(0)
        a = math.hypot(sum(v[0] for v in self.acc) / len(self.acc), sum(v[1] for v in self.acc) / len(self.acc))
        own = now - self.last_drop < self.p["impact_cmd_look"]        # 스스로 줄인 속도
        # 명령이 조금씩 바뀌는 중에도 평소 27까지 튄다(명령이 일정하면 7). 그래서 그동안은 기준을 올린다.
        changing = now - self.last_change < self.p["impact_change_look"]
        limit = self.p["impact_accel_change"] if changing else self.p["impact_accel"]
        if not self.p["use_impact"]:
            return
        judged = not own and not self.busy_latched()
        if judged and a > limit:
            self.stop("IMPACT", "충돌 의심", round(a, 2))
        self.show_impact(now, a, limit if judged else math.nan)

    def show_impact(self, now, a, limit):
        """그래프용: 0.05초마다 그사이 가장 컸던 가속도와 그때의 기준을 보낸다. 판정하지 않던 때의 기준은 nan이다."""
        new = (a > limit, a, limit)
        self.peak = max(self.peak or new, new)                       # 기준을 넘은 값이 먼저다
        if not 0 <= now - self.peak_at < 0.05:
            self.pub_impact.publish(Float64MultiArray(data=[float(v) for v in self.peak[1:]]))
            self.peak, self.peak_at = None, now

    def on_odom(self, m):
        self.seen("odom", m.header)
        now = self.stamp["odom"]
        p = m.pose.pose.position
        self.odom_hist.append((now, p.x, p.y))
        while self.odom_hist and now - self.odom_hist[0][0] > self.p["stuck_time"] + 0.5:
            self.odom_hist.pop(0)
        self.runaway(now, abs(m.twist.twist.linear.x), abs(m.twist.twist.angular.z))
        if self.p["use_slip"]:
            self.slip(m.twist.twist.angular.z)
        if self.p["use_stuck"]:
            self.stuck(now)

    def runaway(self, now, v, w):
        """멈추라고 했거나 명령이 끊겼는데 바퀴가 계속 돈다: 멈출 때까지 속도 0을 다시 보낸다.
        무작위 평가 30문제에서 두 번, 제자리에서 돈 로봇이 마지막 명령대로 계속 돌았다(2027-01-01). 왜 그랬는지는 되풀이해 보지 못했다."""
        quiet = now - (self.cmd_time if self.cmd_v == self.cmd_w == 0.0 else self.cmd_seen + 0.6)
        if (v < 0.03 and w < 0.06) or quiet < 0.4:
            if self.runs:
                self.get_logger().warn(f"멈췄다 (속도 0을 {self.runs}번 다시 보냄)")
            self.runs = 0
        elif now - self.nudged > 0.1:
            if self.runs in (0, 10, 50):
                self.get_logger().warn(f"명령 없이 {now - self.cmd_time:.1f}초째 움직인다({v:.2f} m/s, {w:.2f} rad/s). 다시 멈춘다")
            self.nudged, self.runs = now, self.runs + 1
            self.pub_cmd.publish(Twist())

    def slip(self, w_odom):
        """미끄러짐: 엔코더 각속도와 칼만 추정 각속도(자이로)의 차이를 3σ로 검정한다 (kalman.py)."""
        d = self.slip_det
        level, r, bound, test = d.odom(w_odom)
        self.pub_slip.publish(Float64MultiArray(data=[w_odom, d.kf.x + d.bias, d.kf.x, bound, test, d.bias]))
        if not level and self.state["level"] == "CAUTION" and self.state["reason"] == "SLIP":
            self.normal("clear")
        if self.busy_latched():
            return
        if level == "STOP":
            self.stop("SLIP", "미끄러짐이 계속됨", round(r, 3))
        elif level == "CAUTION":
            self.caution("SLIP", round(r, 3))

    def stuck(self, now):
        """막힘: 앞으로 가라는 명령이 stuck_time 동안 이어지는데 엔코더 이동 거리가 stuck_move보다 작다."""
        moving_cmd = abs(self.cmd_v) > self.p["stuck_speed"] and self.sensor_now() - self.cmd_time < 0.5
        if not moving_cmd or self.state["level"] != "NORMAL" and self.state["level"] != "CAUTION":
            self.stuck_since = None
            return
        self.stuck_since = self.stuck_since or now
        if now - self.stuck_since < self.p["stuck_time"]:
            return
        old = [h for h in self.odom_hist if now - h[0] >= self.p["stuck_time"]]
        if not old:
            return
        _, x0, y0 = old[-1]
        _, x1, y1 = self.odom_hist[-1]
        moved = math.hypot(x1 - x0, y1 - y0)
        if moved < self.p["stuck_move"] and not self.busy_latched():
            self.stop("STUCK", f"{self.p['stuck_time']:.0f}초 동안 이동 {moved:.3f} m", round(moved, 3))

    # ---------- 주기 작업 ----------
    def watch(self):
        """센서 끊김: 센서끼리 시각을 비교한다. 가장 최근 센서 시각보다 timeout 넘게 늦으면 끊김."""
        if not self.p["use_dropout"] or self.state["level"] == "FAULT":
            return
        names = {"scan": self.p["scan_timeout"], "imu": self.p["imu_timeout"],
                 "odom": self.p["odom_timeout"]}
        missing = [n for n in names if n not in self.stamp]
        if missing:
            if time.time() - self.start_wall > self.p["missing_wall"] and self.stamp:
                self.stop("SENSOR_MISSING", ", ".join(missing), level="FAULT")
            return
        ref = max(self.stamp.values())
        for n, limit in names.items():
            gap = ref - self.stamp[n]
            if gap > limit:
                self.stop(f"{n.upper()}_DROPOUT", f"{gap:.2f}초 동안 없음", round(gap, 3), level="FAULT")
                return

    def hold(self):
        if self.state["level"] in ("STOP", "FAULT"):
            self.pub_cmd.publish(Twist())

    def publish_state(self):
        self.pub_state.publish(String(data=json.dumps(self.state, ensure_ascii=False)))
        if self.pace is None and self.known_speed():         # 속도를 스스로 고르지 않는 로봇도 그래프에는 보인다
            k = min(self.p["slow_percent"] if self.state["level"] == "CAUTION" else 100.0, self.p["wet_percent"] if self.wet else 100.0)
            if self.limits:
                self.smooth()                                # 받았다는 답이 없었으면 다시 보낸다
            self.show_speed(self.normal_speed["max_velocity"][0] * k / 100, "젖은 바닥" if self.wet else "장애물 가까이" if k < 100 else "보통 속도")

    def event(self, kind, **info):
        e = {"type": kind, "time": time.time(), **info}
        self.pub_event.publish(String(data=json.dumps(e, ensure_ascii=False)))


def main():
    rclpy.init()
    node = SafetyGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
