"""dock_evaluator: R2 시험 기록 노드 (** 평가 전용 — 주행에 쓰이지 않음 **).

시뮬레이터 ground truth 로 아래 값을 재서 CSV 한 줄씩 기록한다 (보고서 시험 기록표 A-xx 용).
  - 라인 이탈 여부: 주행(FOLLOW/APPROACH/SEARCH) 중 바퀴축 중심의 최대 횡오차 |cte|, 이탈 판정(> 라인 반폭 + 2 cm)
  - 라인 놓침 횟수: SEARCH 상태 진입 횟수
  - 정지 위치·방향 오차: /mission/arrived 후 settle_time 뒤 자세 - 도킹 목표 자세 (진행방향 e_long, 좌우 e_lat, e_yaw)
  - 도킹 허용 범위 만족 여부 (track.yaml dock_tolerance)
구독
  /duckie/ground_truth/pose        geometry_msgs/PoseStamped (Isaac Sim run_sim.py 발행)
  /duckie/line_follower/state      std_msgs/String
  /mission/arrived                 std_msgs/Bool
  /sim/start_condition             std_msgs/String (출발 조건 ID)
"""
from __future__ import annotations

import csv
import datetime
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from .follower_core import ControlParams
from .params import CameraModel, load_params
from .track import Track, load_track_config, wrap_angle

FIELDS = ["test_id", "datetime", "start_condition", "start_note", "result", "run_time_s", "max_cte_cm",
          "off_line", "line_lost_events", "e_long_cm", "e_lat_cm", "e_yaw_deg", "in_dock_tolerance", "note"]


class DockEvaluator(Node):
    def __init__(self) -> None:
        super().__init__("dock_evaluator")
        self.declare_parameter("csv_path", os.path.expanduser("~/duckie_tests/partA_results.csv"))
        self.declare_parameter("settle_time", 1.0)
        self.declare_parameter("stop_row", ControlParams().stop_row)
        self.declare_parameter("offline_margin", 0.02)
        self.csv_path = os.path.expanduser(self.get_parameter("csv_path").value)
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self.tcfg = load_track_config()
        self.track = Track.from_config(self.tcfg)
        cam = CameraModel.from_params(load_params())
        self.target = self.track.dock_target(cam, float(self.get_parameter("stop_row").value))
        self.tol = self.tcfg["dock_tolerance"]
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/duckie/ground_truth/pose", self.on_pose, 10)
        self.create_subscription(String, "/duckie/line_follower/state", self.on_state, latched)
        self.create_subscription(Bool, "/mission/arrived", self.on_arrived, latched)
        self.create_subscription(String, "/sim/start_condition", self.on_cond, latched)
        self.pose = None
        self.cond = "unknown"
        self.counter = {}
        self.reset_run()
        self.create_timer(0.1, self.tick)
        tx, ty, tyaw, _ = self.target
        self.get_logger().info(f"도킹 목표(바퀴축): x={tx:.3f} y={ty:.3f} yaw={math.degrees(tyaw):.1f}deg, CSV={self.csv_path}")

    def reset_run(self) -> None:
        self.running = False
        self.t0 = None
        self.max_cte = 0.0
        self.lost = 0
        self.arrived_t = None
        self.done = False

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cond(self, msg: String) -> None:
        if self.cond == "unknown":
            # 첫 수신(latched): 이미 시작된 주행을 지우지 않고 이름만 붙인다 (노드 연결 순서와 무관하게)
            self.cond = msg.data
            return
        if msg.data != self.cond or self.done:
            self.cond = msg.data
            self.reset_run()

    def on_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw)
        if self.running and not self.done:
            _, cte, _ = self.track.project(self.pose[0], self.pose[1])
            self.max_cte = max(self.max_cte, abs(cte))

    def on_state(self, msg: String) -> None:
        s = msg.data
        if s == "IDLE" and not self.done:
            self.reset_run()          # 시험 중단 -> 기록 없이 초기화
        if s == "WAIT_LINE" and self.done:
            self.reset_run()
        if s in ("FOLLOW", "APPROACH", "SEARCH", "WAIT_LINE") and not self.running and not self.done:
            self.running, self.t0 = True, self.now()
        if s == "SEARCH" and self.running:
            self.lost += 1
        if s == "FAILED" and self.running and not self.done:
            self.write(result="FAILED", note="라인 재탐색 시간 초과")

    def on_arrived(self, msg: Bool) -> None:
        if msg.data and self.running and not self.done and self.arrived_t is None:
            self.arrived_t = self.now()

    def tick(self) -> None:
        if self.arrived_t is not None and not self.done and \
                self.now() - self.arrived_t >= float(self.get_parameter("settle_time").value):
            self.write(result="ARRIVED")

    def write(self, result: str, note: str = "") -> None:
        self.done = True
        tx, ty, tyaw, _ = self.target
        row = {k: "" for k in FIELDS}
        n = self.counter.get(self.cond, 0) + 1
        self.counter[self.cond] = n
        cnote = self.tcfg["start_conditions"].get(self.cond, {}).get("note", "")
        row.update(test_id=f"{self.cond}#{n}", datetime=datetime.datetime.now().isoformat(timespec="seconds"),
                   start_condition=self.cond, start_note=cnote, result=result,
                   run_time_s=round(self.now() - self.t0, 2) if self.t0 else "",
                   max_cte_cm=round(100 * self.max_cte, 2),
                   off_line=self.max_cte > self.track.line_width / 2 + float(self.get_parameter("offline_margin").value),
                   line_lost_events=self.lost, note=note)
        if self.pose is not None and result == "ARRIVED":
            x, y, yaw = self.pose
            c, s = math.cos(tyaw), math.sin(tyaw)
            el = (x - tx) * c + (y - ty) * s
            ea = -(x - tx) * s + (y - ty) * c
            ey = math.degrees(wrap_angle(yaw - tyaw))
            ok = abs(el) <= self.tol["longitudinal"] and abs(ea) <= self.tol["lateral"] and abs(ey) <= self.tol["yaw_deg"]
            row.update(e_long_cm=round(100 * el, 2), e_lat_cm=round(100 * ea, 2), e_yaw_deg=round(ey, 2),
                       in_dock_tolerance=ok)
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        self.get_logger().info("시험 기록: " + ", ".join(f"{k}={row[k]}" for k in FIELDS[2:]))


def main() -> None:
    # SIGINT 를 rclpy 가 가로채지 않게 해서(KeyboardInterrupt 로 받음) 종료 직전 정지 명령을 보낼 수 있게 한다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DockEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
