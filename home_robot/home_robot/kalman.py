"""칼만 필터 기반 미끄러짐 감지 (설계안 4.4 (4), M7 실습 4의 KalmanFilter1D를 각속도에 사용)

ROS를 쓰지 않는 순수 파이썬이라 safety_guard와 실험 분석(tools/experiments.py)이 같은 코드를 쓴다.

  상태      x = ω (실제 회전 각속도)
  예측      x⁻ = x̂,  P⁻ = P + Q
  측정      z = ω_imu − b̂   (R = σ_gyro²,  b̂ = 정지 중 자이로 평균 = 편향 추정, M13 교재 p140)
  갱신      K = P⁻/(P⁻+R),  x̂ = x⁻ + K(z − x⁻),  P = (1−K)P⁻
  검정      r = ω_odom − x̂,  r²/(P + R_odom) > 9  (3σ, M13 교재 p142)
            slip_n번 연속 넘으면 CAUTION, slip_stop_n번 연속이면 STOP
"""
import math


class KalmanFilter1D:
    def __init__(self, q, r, x=0.0, p=1.0):
        self.q, self.r, self.x, self.p = q, r, x, p

    def update(self, z):
        self.p += self.q
        k = self.p / (self.p + self.r)
        self.x += k * (z - self.x)
        self.p *= (1 - k)
        return self.x


class SlipDetector:
    def __init__(self, gyro_sd=2e-4, odom_w_sd=0.08, kf_q=1e-4, bias_correct=True,
                 slip_n=8, slip_stop_n=60, slip_min_w=0.05, bias_rate=0.01, still_time=1.0):
        self.kf = KalmanFilter1D(kf_q, gyro_sd ** 2)
        self.odom_var = odom_w_sd ** 2
        self.bias_correct, self.bias_rate, self.still_time = bias_correct, bias_rate, still_time
        self.slip_n, self.slip_stop_n, self.slip_min_w = slip_n, slip_stop_n, slip_min_w
        self.bias, self.still_since, self.count, self.w_odom = 0.0, None, 0, 0.0

    def set(self, **p):
        if "gyro_sd" in p:
            self.kf.r = p["gyro_sd"] ** 2
        if "odom_w_sd" in p:
            self.odom_var = p["odom_w_sd"] ** 2
        if "kf_q" in p:
            self.kf.q = p["kf_q"]
        for k in ("bias_correct", "slip_n", "slip_stop_n", "slip_min_w"):
            if k in p:
                setattr(self, k, p[k])

    def imu(self, w_imu, t, still):
        """자이로 값 하나. still = 지금 움직이라는 명령이 없는가 (편향 추정용)."""
        if still and abs(self.w_odom) < 0.06:          # 명령이 없어도 바퀴가 돌고 있으면 정지가 아니다. 그때 배우면 회전을 편향으로 잘못 안다
            self.still_since = t if self.still_since is None else self.still_since
            if t - self.still_since > self.still_time and self.bias_correct:
                self.bias += self.bias_rate * (w_imu - self.bias)
        else:
            self.still_since = None
        return self.kf.update(w_imu - self.bias)

    def odom(self, w_odom):
        """엔코더 각속도 하나 -> (판정, r, 경계, 검정값). 판정: "", "CAUTION", "STOP"."""
        self.w_odom = w_odom
        r = w_odom - self.kf.x
        var = self.kf.p + self.odom_var
        test = r * r / var
        if test > 9 and abs(r) > self.slip_min_w:
            self.count += 1
        else:
            self.count = 0
        level = ("STOP" if self.count >= self.slip_stop_n else
                 "CAUTION" if self.count >= self.slip_n else "")
        return level, r, 3 * math.sqrt(var), test

    def reset(self):
        self.count = 0
