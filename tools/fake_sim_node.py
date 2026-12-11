#!/usr/bin/env python3
"""Isaac Sim 대용 ROS 2 노드 (개발용): run_sim.py 와 *같은 토픽 인터페이스* 를 흉내 낸다.

목적: GPU/Isaac Sim 없이 duckie_base · line_follower · dock_evaluator 의 ROS 연결(토픽·서비스·QoS·sim time)을
종단간 시험. 영상은 offline_sim.SyntheticCamera(핀홀 투영) 로 만들고, 로봇은 차동구동 기구학 + 모터 1차 지연.
** 보고서의 R2 시험 결과는 반드시 Isaac Sim 에서 다시 측정한다. **

발행: /clock, /duckie/camera/image_raw, /duckie/joint_states, /duckie/ground_truth/pose, /sim/start_condition
구독: /duckie/joint_command, /duckie/led_state, /sim/reset
실행: python3 tools/fake_sim_node.py --cond A-01
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ros2_ws", "src", "duckie_control"))
from offline_sim import SyntheticCamera  # noqa: E402

from duckie_control.params import CameraModel, DriveModel, load_params  # noqa: E402
from duckie_control.track import Track, load_track_config, wrap_angle  # noqa: E402


def stamp(t: float) -> Time:
    return Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class FakeSim(Node):
    def __init__(self, a):
        super().__init__("fake_duckie_sim")
        self.a = a
        P = load_params()
        self.tcfg = load_track_config()
        self.track = Track.from_config(self.tcfg)
        self.cam = CameraModel.from_params(P)
        self.drive = DriveModel.from_params(P)
        self.rend = SyntheticCamera(self.cam, self.track, self.tcfg, ss=1)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_img = self.create_publisher(Image, "/duckie/camera/image_raw", 5)
        self.pub_js = self.create_publisher(JointState, "/duckie/joint_states", 10)
        self.pub_gt = self.create_publisher(PoseStamped, "/duckie/ground_truth/pose", 10)
        self.pub_cond = self.create_publisher(String, "/sim/start_condition", latched)
        self.create_subscription(JointState, "/duckie/joint_command", self.on_cmd, 10)
        self.create_subscription(String, "/duckie/led_state", self.on_led, latched)
        self.create_subscription(String, "/sim/reset", self.on_reset, 10)
        self.t = 0.0
        self.reset(a.cond)

    def reset(self, cid: str):
        c = self.tcfg["start_conditions"][cid]
        self.x, self.y, self.yaw = self.track.start_pose(c["s"], c["lateral"], c["yaw_deg"])
        self.wl = self.wr = self.cl = self.cr = 0.0
        self.ql = self.qr = 0.0
        self.cond = cid
        self.pub_cond.publish(String(data=cid))
        self.get_logger().info(f"출발 조건 {cid}: ({self.x:.3f}, {self.y:.3f}, {math.degrees(self.yaw):.1f}deg)")

    def on_cmd(self, m: JointState):
        d = dict(zip(m.name, m.velocity))
        self.cl = d.get("left_wheel_joint", self.cl)
        self.cr = d.get("right_wheel_joint", self.cr)

    def on_led(self, m: String):
        self.get_logger().info(f"[LED] {m.data}")

    def on_reset(self, m: String):
        self.reset(m.data.strip() or self.cond)

    def step(self):
        dt = 1.0 / 60.0
        a = dt / (self.a.motor_tau + dt)
        self.wl += a * (self.cl - self.wl)
        self.wr += a * (self.cr - self.wr)
        v, w = self.drive.wheels_to_twist(self.wl * self.a.slip, self.wr * self.a.slip)
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw = wrap_angle(self.yaw + w * dt)
        self.ql += self.wl * dt
        self.qr += self.wr * dt
        self.t += dt
        k = int(round(self.t * 60))
        self.pub_clock.publish(Clock(clock=stamp(self.t)))
        self.pub_js.publish(JointState(header=self._hdr("base_link"), name=["left_wheel_joint", "right_wheel_joint"],
                                       position=[self.ql, self.qr], velocity=[self.wl, self.wr]))
        if k % 2 == 0:  # 30 Hz
            img = self.rend.render(self.x, self.y, self.yaw)
            rgb = img[..., ::-1].copy()
            m = Image(header=self._hdr("camera_optical_link"), height=rgb.shape[0], width=rgb.shape[1],
                      encoding="rgb8", is_bigendian=0, step=rgb.shape[1] * 3, data=rgb.tobytes())
            self.pub_img.publish(m)
            g = PoseStamped(header=self._hdr("world"))
            g.pose.position.x, g.pose.position.y, g.pose.position.z = self.x, self.y, 0.02
            g.pose.orientation.w, g.pose.orientation.z = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
            self.pub_gt.publish(g)

    def _hdr(self, frame):
        from std_msgs.msg import Header

        return Header(stamp=stamp(self.t), frame_id=frame)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cond", default="A-01")
    ap.add_argument("--motor-tau", type=float, default=0.05)
    ap.add_argument("--slip", type=float, default=0.98, help="Isaac 자체 시험에서 본 약 2 % 속도 부족을 흉내")
    ap.add_argument("--rate", type=float, default=1.0, help="실시간 배율 상한 (1 = 실시간)")
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = FakeSim(a)
    try:
        while rclpy.ok():
            t0 = time.time()
            n.step()
            for _ in range(5):
                rclpy.spin_once(n, timeout_sec=0.0)
            rem = (1.0 / 60.0) / a.rate - (time.time() - t0)
            if rem > 0:
                time.sleep(rem)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
