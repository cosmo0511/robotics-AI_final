#!/usr/bin/env python3
"""mission_evaluator: 통합 미션 시험 기록 (평가 전용, 미션 진행에는 관여하지 않음).

/mission/state 의 전이 시각으로 단계별 소요 시간을 재고, 미션이 끝나면 큐브가 실제로 Duckiebot 적재함 안에
있는지 ground truth 로 판정해 ~/duckie_tests/mission_results.csv 에 한 줄을 남긴다.
  - 큐브 위치: /sim/cube/pose (Isaac run_sim.py, 평가 전용)
  - Duckiebot 위치: /duckie/ground_truth/pose (평가 전용)
성공 = mission_manager 가 DONE (LED blue) 이고, DONE 뒤 check_delay_1 과 check_delay_2 [s] 두 시점 모두
       큐브 중심이 적재함 안쪽(벽 두께·큐브 크기 반영)이고 적재함 벽 윗면보다 낮으며, 두 시점 사이 이동이 stable_mm 이하
       ("그리퍼가 놓은 뒤에도 그대로 있으면 성공", 안내문 1.4절).
"""
from __future__ import annotations

import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from duckie_control.params import load_params

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FIELDS = ["wall_time", "test_id", "start_cond", "result", "stop_reason", "t_drive_s", "t_load_s", "t_total_s",
          "cube_x", "cube_y", "cube_z", "cube_rel_x", "cube_rel_y", "in_bed", "moved_mm", "success"]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cube_in_bed(cube_xyz, base_xy_yaw, cargo: dict, cube_size: float, margin: float = 0.002):
    """큐브 중심을 Duckiebot base 좌표(x 전방, y 왼쪽)로 바꿔 적재함 안인지 판정. (rel_x, rel_y, inside) 반환."""
    bx, by, yaw = base_xy_yaw
    dx, dy = cube_xyz[0] - bx, cube_xyz[1] - by
    c, s = math.cos(yaw), math.sin(yaw)
    rx, ry = c * dx + s * dy, -s * dx + c * dy
    half_x = cargo["length"] / 2 - cargo["wall_thickness"] - cube_size / 2 + margin
    half_y = cargo["width"] / 2 - cargo["wall_thickness"] - cube_size / 2 + margin
    inside = (abs(rx - cargo["x"]) <= half_x and abs(ry) <= half_y
              and 0.02 < cube_xyz[2] < cargo["top_height"])
    return rx, ry, inside


class MissionEvaluator(Node):
    def __init__(self) -> None:
        super().__init__("mission_evaluator")
        self.declare_parameter("test_id", "I-00")
        self.declare_parameter("csv_path", "~/duckie_tests/mission_results.csv")
        self.declare_parameter("check_delay_1", 2.0)
        self.declare_parameter("check_delay_2", 5.0)
        self.declare_parameter("stable_mm", 5.0)
        self.declare_parameter("cube_size", 0.025)
        self.csv_path = os.path.expanduser(str(self.get_parameter("csv_path").value))
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self.cargo = load_params()["cargo"]
        self.cube = None
        self.base = None
        self.cond = ""
        self.t = {}
        self.result = None
        self.reason = ""
        self.samples = []
        self.pending = []   # /clock 전에 받은 /mission/state (latched) -> 시각이 0 으로 찍히지 않게 미뤄 둔다
        self.create_subscription(String, "/mission/state", self.on_state, LATCHED)
        self.create_subscription(String, "/sim/start_condition", self.on_cond, LATCHED)
        self.create_subscription(PoseStamped, "/sim/cube/pose", self.on_cube, 10)
        self.create_subscription(PoseStamped, "/duckie/ground_truth/pose", self.on_base, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"results -> {self.csv_path}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cond(self, msg: String) -> None:
        self.cond = msg.data

    def on_cube(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self.cube = (p.x, p.y, p.z)

    def on_base(self, msg: PoseStamped) -> None:
        self.base = (msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation))

    def on_state(self, msg: String) -> None:
        t = self.now()
        if t <= 0.0:   # use_sim_time: /clock 이 아직 안 옴 -> 첫 /clock 뒤 tick 에서 처리
            self.pending.append(msg)
            return
        self.handle_state(msg.data, t)

    def handle_state(self, data: str, t: float) -> None:
        state, _, reason = data.partition(":")
        if state == "DRIVING":
            self.t, self.result, self.reason, self.samples = {"DRIVING": t}, None, "", []
        elif state in ("LOADING", "DONE", "STOP") and "DRIVING" in self.t:
            self.t.setdefault(state, t)
            if state in ("DONE", "STOP") and self.result is None:
                self.result, self.reason = state, reason.strip()
                if state == "STOP":
                    self.sample()
                    self.write()

    def sample(self) -> None:
        if self.cube is None or self.base is None:
            self.samples.append(None)
            return
        rx, ry, inside = cube_in_bed(self.cube, self.base, self.cargo, float(self.get_parameter("cube_size").value))
        self.samples.append((self.cube, rx, ry, inside))

    def tick(self) -> None:
        if self.pending and self.now() > 0.0:
            pending, self.pending = self.pending, []
            for msg in pending:
                self.handle_state(msg.data, self.now())
        if self.result != "DONE" or "DONE" not in self.t:
            return
        dt = self.now() - self.t["DONE"]
        n = len(self.samples)
        if n == 0 and dt >= float(self.get_parameter("check_delay_1").value):
            self.sample()
        elif n == 1 and dt >= float(self.get_parameter("check_delay_2").value):
            self.sample()
            self.write()

    def write(self) -> None:
        t = self.t
        d = lambda a, b: f"{t[b] - t[a]:.2f}" if a in t and b in t else ""  # noqa: E731
        end = "DONE" if "DONE" in t else "STOP"
        row = {"wall_time": time.strftime("%Y-%m-%d %H:%M:%S"), "test_id": self.get_parameter("test_id").value,
               "start_cond": self.cond, "result": self.result, "stop_reason": self.reason,
               "t_drive_s": d("DRIVING", "LOADING"), "t_load_s": d("LOADING", end), "t_total_s": d("DRIVING", end)}
        last = self.samples[-1] if self.samples else None
        if last is None:
            row.update(in_bed="no_ground_truth", success=False)
        else:
            (cx, cy, cz), rx, ry, inside = last
            moved = ""
            if len(self.samples) >= 2 and self.samples[0] is not None:
                moved = 1000 * math.dist(self.samples[0][0], last[0])
            all_in = all(s is not None and s[3] for s in self.samples)
            stable = moved != "" and moved <= float(self.get_parameter("stable_mm").value)
            row.update(cube_x=f"{cx:.4f}", cube_y=f"{cy:.4f}", cube_z=f"{cz:.4f}", cube_rel_x=f"{rx:.4f}",
                       cube_rel_y=f"{ry:.4f}", in_bed=all_in, moved_mm=f"{moved:.1f}" if moved != "" else "",
                       success=bool(self.result == "DONE" and all_in and stable))
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        self.get_logger().info(f"기록: {row}")
        self.result = "WRITTEN"


def main() -> None:
    rclpy.init()
    node = MissionEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
