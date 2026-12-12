#!/usr/bin/env python3
"""Isaac Sim SO-101 대용 ROS 2 노드 (개발용): 통합 장면(mission_scene.usda)의 SO-101 · 큐브 *토픽 인터페이스* 를 흉내 낸다.

목적: GPU/Isaac Sim 없이 mission_manager · so101 waypoint_node · mission_evaluator 의 신호 흐름(토픽·QoS·sim time·
     상태 전이·중복 신호 무시·기록)을 tools/fake_sim_node.py(Duckiebot 대용)와 함께 종단간 시험.
  - 관절: /so101/joint_command 위치 목표를 1차 지연으로 따라가 /so101/joint_states 발행 (60 Hz)
  - 큐브: **물리 아님**. SO-101 URDF 정기구학으로 gripper_frame_link 위치를 구해, 그리퍼가 닫히고(< 0.3 rad)
    큐브와 3 cm 안이면 붙어서 따라가고, 열리면(> 0.8 rad) 수직으로 떨어진다 (적재함 위면 적재함 바닥, 아니면 지면).
** 파지·적재 성공은 반드시 Isaac Sim 통합 장면에서 다시 시험한다 (README 9.4절). **

발행: /so101/joint_states, /sim/cube/pose        구독: /so101/joint_command, /duckie/ground_truth/pose, /clock
실행: python3 tools/fake_so101_node.py
"""
from __future__ import annotations

import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "duckie_control"))
from duckie_control.params import load_params  # noqa: E402
from duckie_control.track import load_track_config  # noqa: E402

URDF = os.path.join(ROOT, "partB1", "SO-ARM100", "Simulation", "SO101", "so101_new_calib.urdf")
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def axis_angle(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


class UrdfFK:
    def __init__(self, path: str):
        root = ET.parse(path).getroot()
        self.children = {}
        for j in root.findall("joint"):
            self.children.setdefault(j.find("parent").get("link"), []).append(j)

    def link_pose(self, q: dict, target: str) -> np.ndarray:
        def rec(link, T):
            if link == target:
                return T
            for j in self.children.get(link, []):
                o = j.find("origin")
                M = np.eye(4)
                M[:3, :3] = rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()])
                M[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
                if j.get("type") in ("revolute", "continuous"):
                    R = np.eye(4)
                    R[:3, :3] = axis_angle([float(v) for v in j.find("axis").get("xyz").split()], q.get(j.get("name"), 0.0))
                    M = M @ R
                r = rec(j.find("child").get("link"), T @ M)
                if r is not None:
                    return r
            return None
        return rec("base_link", np.eye(4))


class FakeSO101(Node):
    def __init__(self):
        super().__init__("fake_so101_sim")
        tc, P = load_track_config(), load_params()
        bx, by, byaw = (float(v) for v in tc["so101_base"])
        self.B = np.eye(4)
        self.B[:3, :3] = rpy(0, 0, math.radians(byaw))
        self.B[:3, 3] = [bx, by, 0.0]
        c, s = math.cos(math.radians(byaw)), math.sin(math.radians(byaw))
        self.cube = np.array([bx + c * 0.20, by + s * 0.20, 0.0125])   # B-1 큐브: SO-101 기준 (0.20, 0, 0.0125)
        self.cargo = P["cargo"]
        self.bed_floor = self.cargo["top_height"] - 0.018               # Part A: 적재함 바닥 윗면 z = 0.032
        self.fk = UrdfFK(URDF)
        self.q = np.zeros(6)
        self.target = np.zeros(6)
        self.grasp_offset = None
        self.duckie = None
        self.sim_t = 0.0
        self.pub_js = self.create_publisher(JointState, "/so101/joint_states", 10)
        self.pub_cube = self.create_publisher(PoseStamped, "/sim/cube/pose", 10)
        self.create_subscription(JointState, "/so101/joint_command", self.on_cmd, 10)
        self.create_subscription(PoseStamped, "/duckie/ground_truth/pose", self.on_duckie, 10)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.last_t = None
        self.create_timer(1 / 60, self.step)

    def on_clock(self, msg: Clock):
        self.sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_cmd(self, msg: JointState):
        d = dict(zip(msg.name, msg.position))
        self.target = np.array([d.get(j, self.target[i]) for i, j in enumerate(JOINTS)])

    def on_duckie(self, msg: PoseStamped):
        q = msg.pose.orientation
        self.duckie = (msg.pose.position.x, msg.pose.position.y,
                       math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def gripper_world(self) -> np.ndarray:
        return (self.B @ self.fk.link_pose(dict(zip(JOINTS, self.q)), "gripper_frame_link"))[:3, 3]

    def support_z(self, x: float, y: float) -> float:
        if self.duckie is not None:
            dx, dy = x - self.duckie[0], y - self.duckie[1]
            c, s = math.cos(self.duckie[2]), math.sin(self.duckie[2])
            rx, ry = c * dx + s * dy, -s * dx + c * dy
            half = self.cargo["length"] / 2 - self.cargo["wall_thickness"]
            if abs(rx - self.cargo["x"]) < half and abs(ry) < half:
                return self.bed_floor
        return 0.0

    def step(self):
        t = self.sim_t
        if self.last_t is None or t < self.last_t:
            self.last_t = t
            return
        dt, self.last_t = t - self.last_t, t
        if dt <= 0:
            return
        self.q += (self.target - self.q) * min(1.0, dt / 0.08)      # 관절 드라이브 1차 지연 (tau 0.08 s)
        g = self.gripper_world()
        if self.grasp_offset is None and self.q[5] < 0.3 and np.linalg.norm(g - self.cube) < 0.03:
            self.grasp_offset = self.cube - g
            self.get_logger().info("fake: 큐브 파지")
        elif self.grasp_offset is not None and self.q[5] > 0.8:
            self.grasp_offset = None
            self.cube[2] = self.support_z(self.cube[0], self.cube[1]) + 0.0125
            self.get_logger().info(f"fake: 큐브 놓음 -> ({self.cube[0]:.3f}, {self.cube[1]:.3f}, {self.cube[2]:.4f})")
        if self.grasp_offset is not None:
            self.cube = g + self.grasp_offset
        stamp = self.get_clock().now().to_msg()
        stamp.sec, stamp.nanosec = int(t), int((t - int(t)) * 1e9)
        js = JointState(name=JOINTS, position=[float(v) for v in self.q])
        js.header.stamp = stamp
        self.pub_js.publish(js)
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = stamp, "world"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in self.cube)
        m.pose.orientation.w = 1.0
        self.pub_cube.publish(m)


def main():
    rclpy.init()
    rclpy.spin(FakeSO101())


if __name__ == "__main__":
    main()
