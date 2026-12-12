#!/usr/bin/env python3
"""mission_manager: 통합 미션 1~5단계 자동 진행 (R6). 상태 기계는 mission_core.MissionCore.

구독
  /mission/arrived                 std_msgs/Bool (latched)    line_follower: 도킹 허용 범위 정지
  /mission/loaded                  std_msgs/Empty             SO-101 waypoint_node: 경로점 적재 실행 끝
  /duckie/line_follower/state      std_msgs/String (latched)  주행 세부 상태 (기록·실패 판정)
  /so101/waypoint_state            std_msgs/String (latched)  SO-101 IDLE/RUNNING/DONE (적재 시작 확인·중단 감지)
  /so101/joint_states              sensor_msgs/JointState     SO-101 준비 확인용
발행
  /mission/load_start              std_msgs/Empty             적재 시작 명령
  /mission/state                   std_msgs/String (latched)  WAIT_READY / DRIVING / LOADING / DONE / STOP:<원인>
  /so101/mode                      std_msgs/String            waypoint (미션 시작) / hold (적재 중 실패 시 중단)
  /so101/reset                     std_msgs/Empty             재시작 시 SO-101 노드를 IDLE 로
서비스 클라이언트
  /duckie_led_control              duckie_interfaces/SetLED   off(출발) green(도착) blue(적재 완료 뒤에만) red(실패)
  /duckie/line_follower/start·stop std_srvs/Trigger
서비스 서버
  /mission/restart                 std_srvs/Trigger           DONE/STOP 에서 다시 출발
  /mission/abort                   std_srvs/Trigger           즉시 STOP
기록
  ~/duckie_tests/mission_log.csv   상태 전이·신호마다 한 줄 (벽시계, 시뮬레이션 시간, 시험 ID, 내용)

ground truth(/duckie/ground_truth/pose, /sim/cube/pose)는 쓰지 않는다 (평가는 mission_evaluator).
"""
from __future__ import annotations

import csv
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from duckie_interfaces.srv import SetLED
from mission_control.mission_core import Action, MissionCore, MissionParams

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionManager(Node):
    def __init__(self) -> None:
        super().__init__("mission_manager")
        self.declare_parameter("test_id", "I-00")
        self.declare_parameter("auto_start", True)
        self.declare_parameter("log_csv", "~/duckie_tests/mission_log.csv")
        d = MissionParams()
        for k in ("start_delay", "drive_timeout", "load_timeout", "load_retry_period", "loaded_grace"):
            self.declare_parameter(k, float(getattr(d, k)))
        self.declare_parameter("load_max_tries", d.load_max_tries)
        p = MissionParams(**{k: self.get_parameter(k).value for k in (
            "start_delay", "drive_timeout", "load_timeout", "load_retry_period", "loaded_grace", "load_max_tries")})
        self.core = MissionCore(p=p, auto_start=bool(self.get_parameter("auto_start").value))
        self.test_id = str(self.get_parameter("test_id").value)

        self.log_path = os.path.expanduser(str(self.get_parameter("log_csv").value))
        os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
        new = not os.path.exists(self.log_path)
        self.log_f = open(self.log_path, "a", newline="", encoding="utf-8")
        self.log_w = csv.writer(self.log_f)
        if new:
            self.log_w.writerow(["wall_time", "sim_time", "test_id", "state", "event"])

        self.pub_state = self.create_publisher(String, "/mission/state", LATCHED)
        self.pub_load = self.create_publisher(Empty, "/mission/load_start", 10)
        self.pub_mode = self.create_publisher(String, "/so101/mode", 10)
        self.pub_arm_reset = self.create_publisher(Empty, "/so101/reset", 10)
        self.create_subscription(Bool, "/mission/arrived", self.on_arrived, LATCHED)
        self.create_subscription(Empty, "/mission/loaded", self.on_loaded, 10)
        self.create_subscription(String, "/duckie/line_follower/state", self.on_follower_state, LATCHED)
        self.create_subscription(String, "/so101/waypoint_state", self.on_arm_state, LATCHED)
        self.create_subscription(JointState, "/so101/joint_states", self.on_arm_js, 10)
        self.led_cli = self.create_client(SetLED, "/duckie_led_control")
        self.start_cli = self.create_client(Trigger, "/duckie/line_follower/start")
        self.stop_cli = self.create_client(Trigger, "/duckie/line_follower/stop")
        self.create_service(Trigger, "/mission/restart", self.srv_restart)
        self.create_service(Trigger, "/mission/abort", self.srv_abort)

        self.arm_js_seen = False
        self.last_published_state = None
        self.waiting_msg_t = 0.0
        self.create_timer(0.05, self.tick)
        self.apply([Action("log", f"WAIT_READY (test {self.test_id}, log {self.log_path})")])

    # ------------------------------------------------------------------ 도구
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, event: str) -> None:
        self.get_logger().info(f"[{self.core.state}] {event}")
        self.log_w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), f"{self.now():.3f}", self.test_id,
                             self.core.state, event])
        self.log_f.flush()

    def call_led(self, color: str) -> None:
        if not self.led_cli.service_is_ready():
            self.log(f"LED service not ready: {color} not sent")
            return
        fut = self.led_cli.call_async(SetLED.Request(color=color))
        fut.add_done_callback(lambda f, c=color: self._led_done(f, c))

    def _led_done(self, fut, color: str) -> None:
        try:
            r = fut.result()
            self.log(f"LED {color}: {'ok' if r.success else 'FAIL ' + r.message}")
        except Exception as exc:  # noqa: BLE001
            self.log(f"LED {color}: error {exc}")

    def call_follower(self, what: str) -> None:
        cli = self.start_cli if what == "start" else self.stop_cli
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f, w=what: self._follower_done(f, w))

    def _follower_done(self, fut, what: str) -> None:
        try:
            r = fut.result()
            ok, msg = bool(r.success), r.message
        except Exception as exc:  # noqa: BLE001
            ok, msg = False, str(exc)
        self.log(f"line_follower {what}: {'ok' if ok else 'FAIL'} {msg}")
        if what == "start":
            self.apply(self.core.on_follower_start_result(ok, msg, self.now()))

    def apply(self, actions: list) -> None:
        for a in actions:
            if a.kind == "log":
                self.log(a.arg)
            elif a.kind == "led":
                self.call_led(a.arg)
            elif a.kind == "follower":
                self.call_follower(a.arg)
            elif a.kind == "arm_mode":
                self.pub_mode.publish(String(data=a.arg))
            elif a.kind == "arm_reset":
                self.pub_arm_reset.publish(Empty())
            elif a.kind == "load_start":
                self.pub_load.publish(Empty())
                self.log("/mission/load_start published")
        state = self.core.state if self.core.state != "STOP" else f"STOP:{self.core.reason}"
        if state != self.last_published_state:
            self.last_published_state = state
            self.pub_state.publish(String(data=state))

    # ------------------------------------------------------------------ 콜백
    def on_arrived(self, msg: Bool) -> None:
        if msg.data:
            self.log("/mission/arrived True received")
        self.apply(self.core.on_arrived(bool(msg.data), self.now()))

    def on_loaded(self, _msg: Empty) -> None:
        self.log("/mission/loaded received")
        self.apply(self.core.on_loaded(self.now()))

    def on_follower_state(self, msg: String) -> None:
        self.apply(self.core.on_follower_state(msg.data, self.now()))

    def on_arm_state(self, msg: String) -> None:
        self.apply(self.core.on_arm_state(msg.data, self.now()))

    def on_arm_js(self, _msg: JointState) -> None:
        self.arm_js_seen = True

    def srv_restart(self, _req, res):
        ok, msg, actions = self.core.on_restart(self.now())
        self.apply(actions)
        res.success, res.message = ok, msg
        return res

    def srv_abort(self, _req, res):
        ok, msg, actions = self.core.on_abort(self.now())
        self.apply(actions)
        res.success, res.message = ok, msg
        return res

    def tick(self) -> None:
        t = self.now()
        if t <= 0.0:   # use_sim_time: /clock 이 아직 안 옴 (Isaac Sim ▶ 전)
            return
        if self.core.state == "WAIT_READY":
            missing = [name for name, ok in (
                ("line_follower", self.start_cli.service_is_ready() and self.core.follower_state != ""),
                ("LED service", self.led_cli.service_is_ready()),
                ("/so101/joint_states", self.arm_js_seen),
                ("so101 waypoint_node", self.core.arm_state != ""),
            ) if not ok]
            self.apply(self.core.on_ready(not missing, t))
            if missing and time.monotonic() - self.waiting_msg_t > 5.0:
                self.waiting_msg_t = time.monotonic()
                self.get_logger().info(f"waiting for: {', '.join(missing)}")
        self.apply(self.core.tick(t))


def main() -> None:
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
