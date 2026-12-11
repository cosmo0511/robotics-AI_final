"""R1 확인 시험 (자동): LED 세 색 전환, 좌우 바퀴 독립 구동, 고수준 전진·회전·정지, 카메라 영상 수신.

사전 조건: Isaac Sim(run_sim.py) 실행 + `ros2 launch duckie_control partA.launch.py follower:=false evaluator:=false`
실행:      ros2 run duckie_control r1_check            (결과: 화면 + ~/duckie_tests/r1_check_<시각>.md)

판정 기준 (보고서 R1 표):
  LED      : 서비스 응답 success=True 이고 /duckie/led_state 가 요청 색으로 바뀜 (화면 색은 영상/캡처로 확인)
  저수준   : 한쪽 바퀴만 명령 -> 그 바퀴 측정 각속도 ≈ 명령(±15 %), 반대 바퀴 ≈ 0, 회전 방향 부호 일치
  고수준   : 전진 v -> 바퀴 ≈ v/r, 측정 전진 속도 ≈ v (±15 %) / 회전 w -> wL ≈ -wR, 측정 w ≈ 명령 (±15 %) / 정지 -> ≈ 0
  카메라   : /duckie/camera/image_raw 수신, 해상도 320x240, 주기 >= 15 Hz
측정값은 /duckie/joint_states(바퀴)와 /duckie/ground_truth/pose(평가 전용) 로 얻는다.
"""
from __future__ import annotations

import datetime
import math
import os
import time

import rclpy
import rclpy.parameter
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64, String

from duckie_interfaces.srv import SetLED

from .params import DriveModel, load_params


class R1Check(Node):
    def __init__(self):
        super().__init__("r1_check", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.drive = DriveModel.from_params(load_params())
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_twist = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
        self.p_l = self.create_publisher(Float64, "/duckie/wheel_left_cmd", 10)
        self.p_r = self.create_publisher(Float64, "/duckie/wheel_right_cmd", 10)
        self.cli = self.create_client(SetLED, "/duckie_led_control")
        self.js = None
        self.pose = None
        self.led_state = None
        self.img_times, self.img_size = [], None
        self.create_subscription(JointState, "/duckie/joint_states", self._js, 10)
        self.create_subscription(PoseStamped, "/duckie/ground_truth/pose", self._pose, 10)
        self.create_subscription(String, "/duckie/led_state", self._led, latched)
        self.create_subscription(Image, "/duckie/camera/image_raw", self._img, qos_profile_sensor_data)
        self.rows = []

    # ---- 콜백
    def _js(self, m):
        d = dict(zip(m.name, m.velocity))
        self.js = (d.get("left_wheel_joint", float("nan")), d.get("right_wheel_joint", float("nan")))

    def _pose(self, m):
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                     m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def _led(self, m):
        self.led_state = m.data

    def _img(self, m):
        self.img_times.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)  # 시뮬레이션 시간
        self.img_size = (m.width, m.height)

    # ---- 유틸
    def sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sec, publish=None, wall_cap=60.0):
        """시뮬레이션 시간 sec 초 동안 spin (시뮬레이터가 실시간보다 느려도 같은 시험 조건). /clock 이 없으면 wall_cap 후 종료."""
        w0 = time.time()
        while self.sim_now() == 0.0 and time.time() - w0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        t_end = self.sim_now() + sec
        while self.sim_now() < t_end and time.time() - w0 < wall_cap:
            if publish:
                publish()
            rclpy.spin_once(self, timeout_sec=0.02)

    def record(self, item, expected, measured, ok):
        self.rows.append((item, expected, measured, "PASS" if ok else "FAIL"))
        self.get_logger().info(f"[{'PASS' if ok else 'FAIL'}] {item}: 기대 {expected} / 측정 {measured}")

    @staticmethod
    def close(a, b, rel=0.15, abs_tol=0.3):
        return abs(a - b) <= max(abs_tol, rel * abs(b))

    # ---- 시험
    def test_led(self):
        self.spin_for(1.0)  # latched /duckie/led_state 초기값 먼저 수신
        if not self.cli.wait_for_service(timeout_sec=10.0):
            self.record("LED 서비스", "/duckie_led_control 존재", "없음", False)
            return
        for c in ("red", "green", "blue", "off"):
            fut = self.cli.call_async(SetLED.Request(color=c))
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            res = fut.result()
            self.spin_for(1.5)  # 화면 확인 시간
            ok = bool(res and res.success and self.led_state == c)
            self.record(f"LED {c}", f"success, led_state={c}",
                        f"{getattr(res, 'success', None)}, led_state={self.led_state}", ok)
        fut = self.cli.call_async(SetLED.Request(color="purple"))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        self.record("LED 잘못된 색 거부", "success=False", f"success={fut.result().success}", not fut.result().success)

    def drive_test(self, name, publish, exp_wl, exp_wr, exp_v, exp_w, dur=2.0):
        self.spin_for(1.0, publish)          # 가속
        p0, j_samples = self.pose, []
        t_end, w0 = self.sim_now() + dur, time.time()
        while self.sim_now() < t_end and time.time() - w0 < 60.0:
            publish()
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.js:
                j_samples.append(self.js)
        p1 = self.pose
        self.spin_for(1.0, lambda: self.p_twist.publish(Twist()))   # 정지
        if not j_samples or p0 is None or p1 is None:
            self.record(name, "데이터 수신", "joint_states/ground_truth 없음", False)
            return
        wl = sum(s[0] for s in j_samples) / len(j_samples)
        wr = sum(s[1] for s in j_samples) / len(j_samples)
        dts = p1[3] - p0[3]
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        heading = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        mid = p0[2] + math.atan2(math.sin(p1[2] - p0[2]), math.cos(p1[2] - p0[2])) / 2  # 호의 현 방향 = 시작+회전/2
        sign = 1.0 if abs(math.atan2(math.sin(heading - mid), math.cos(heading - mid))) < math.pi / 2 else -1.0
        dth = math.atan2(math.sin(p1[2] - p0[2]), math.cos(p1[2] - p0[2]))
        arc = dist * (abs(dth) / 2) / math.sin(abs(dth) / 2) if abs(dth) > 1e-6 else dist  # 현(chord) -> 호(arc) 길이
        v = sign * arc / dts if dts > 0 else float("nan")
        w = dth / dts if dts > 0 else float("nan")
        ok = (self.close(wl, exp_wl) and self.close(wr, exp_wr)
              and self.close(v, exp_v, abs_tol=0.01) and self.close(w, exp_w, abs_tol=0.1))
        self.record(name, f"wL={exp_wl:+.2f} wR={exp_wr:+.2f} rad/s, v={exp_v:+.3f} m/s, w={exp_w:+.2f} rad/s",
                    f"wL={wl:+.2f} wR={wr:+.2f}, v={v:+.3f}, w={w:+.2f} (sim {dts:.1f}s)", ok)

    def test_motors(self):
        r, L = self.drive.r, self.drive.L
        self.spin_for(2.0)
        self.drive_test("저수준: 왼쪽 바퀴만 5 rad/s", lambda: (self.p_l.publish(Float64(data=5.0)), self.p_r.publish(Float64(data=0.0))),
                        5.0, 0.0, r * 5.0 / 2, -r * 5.0 / L)
        self.drive_test("저수준: 오른쪽 바퀴만 5 rad/s", lambda: (self.p_l.publish(Float64(data=0.0)), self.p_r.publish(Float64(data=5.0))),
                        0.0, 5.0, r * 5.0 / 2, r * 5.0 / L)
        tw = Twist()
        tw.linear.x = 0.10
        wl, wr = self.drive.twist_to_wheels(0.10, 0.0)
        self.drive_test("고수준: 전진 v=0.10 m/s", lambda: self.p_twist.publish(tw), wl, wr, 0.10, 0.0)
        tw2 = Twist()
        tw2.angular.z = 1.0
        wl, wr = self.drive.twist_to_wheels(0.0, 1.0)
        self.drive_test("고수준: 제자리 회전 w=+1.0 rad/s", lambda: self.p_twist.publish(tw2), wl, wr, 0.0, 1.0)
        tw3 = Twist()
        tw3.linear.x, tw3.angular.z = 0.08, -0.5
        wl, wr = self.drive.twist_to_wheels(0.08, -0.5)
        self.drive_test("고수준: 곡선 v=0.08, w=-0.5", lambda: self.p_twist.publish(tw3), wl, wr, 0.08, -0.5)
        self.drive_test("고수준: 정지 (0, 0)", lambda: self.p_twist.publish(Twist()), 0.0, 0.0, 0.0, 0.0)

    def test_camera(self):
        self.img_times = []
        self.spin_for(2.0)
        n = len(self.img_times)
        hz = (n - 1) / (self.img_times[-1] - self.img_times[0]) if n > 2 else 0.0
        ok = n > 2 and self.img_size == (320, 240) and hz >= 15.0
        self.record("카메라 영상", "320x240, >= 15 Hz (시뮬레이션 시간 기준)", f"{self.img_size}, {hz:.1f} Hz, {n} frames", ok)


def main():
    rclpy.init()
    n = R1Check()
    try:
        n.test_led()
        n.test_motors()
        n.test_camera()
    finally:
        out = os.path.expanduser(f"~/duckie_tests/r1_check_{datetime.datetime.now():%Y%m%d_%H%M%S}.md")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w", encoding="utf-8") as f:
            f.write(f"# R1 확인 결과 ({datetime.datetime.now():%Y-%m-%d %H:%M})\n\n"
                    f"r = {n.drive.r} m, L = {n.drive.L} m, wL = (v - L w/2)/r, wR = (v + L w/2)/r\n\n"
                    "| 항목 | 기대 | 측정 | 판정 |\n|---|---|---|---|\n")
            for row in n.rows:
                f.write("| " + " | ".join(row) + " |\n")
        print(f"\n결과 저장: {out}")
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
