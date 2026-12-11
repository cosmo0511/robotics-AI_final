"""line_follower: 영상처리 기반 라인 추종 + 정지선 도킹 노드 (R2, 통합 미션 1~3단계).

입력은 카메라 영상 하나뿐이다 (ground truth 위치는 구독하지 않음 — FAQ Q5).

구독
  /duckie/camera/image_raw            sensor_msgs/Image
발행
  /duckie/cmd_vel                     geometry_msgs/Twist     -> duckie_base 가 좌우 바퀴로 변환
  /mission/arrived                    std_msgs/Bool (latched) 도킹 허용 범위 정지 후 1회만 True
  /duckie/line_follower/state         std_msgs/String (latched) WAIT_LINE|FOLLOW|APPROACH|SEARCH|ARRIVED|FAILED|IDLE
  /duckie/line_follower/detection     std_msgs/Float32MultiArray [e, line_area, red_row, red_area, v, w]
  /duckie/line_follower/debug_image   sensor_msgs/Image (마스크·ROI·라인중심·정지 기준 행 표시)
서비스 (std_srvs/Trigger)
  /duckie/line_follower/start         IDLE/ARRIVED/FAILED -> WAIT_LINE (다시 출발)
  /duckie/line_follower/stop          즉시 정지 (IDLE)
  /duckie/line_follower/reset         상태 초기화 + 도착 신호 재무장 (시험 반복용)
클라이언트
  /duckie_led_control (SetLED)        led_on_arrival=true 이면 도착 시 green (통합 미션에서는 mission manager 가 호출해도 됨)

미션 신호 중복 방지: arrived 신호는 상태가 ARRIVED 로 처음 바뀔 때 한 번만 발행하고, reset/start 전에는 다시 발행하지 않는다.
"""
from __future__ import annotations

import dataclasses

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32MultiArray, String
from std_srvs.srv import Trigger

from duckie_interfaces.srv import SetLED

from .follower_core import ControlParams, LineFollowerCore
from .line_detector import DetectorParams, LineDetector, draw_debug


class LineFollowerNode(Node):
    def __init__(self) -> None:
        super().__init__("line_follower")
        # 데이터클래스 기본값을 ROS 파라미터로 선언 (config/line_follower.yaml 로 덮어씀)
        dp, cp = DetectorParams(), ControlParams()
        for f in dataclasses.fields(dp):
            self.declare_parameter(f"detector.{f.name}", getattr(dp, f.name))
        for f in dataclasses.fields(cp):
            self.declare_parameter(f"control.{f.name}", getattr(cp, f.name))
        self.declare_parameter("auto_start", True)
        self.declare_parameter("arrive_settle_time", 0.5)
        self.declare_parameter("image_timeout", 0.5)
        self.declare_parameter("led_on_arrival", True)
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("image_topic", "/duckie/camera/image_raw")

        for f in dataclasses.fields(dp):
            setattr(dp, f.name, type(getattr(dp, f.name))(self.get_parameter(f"detector.{f.name}").value))
        for f in dataclasses.fields(cp):
            setattr(cp, f.name, type(getattr(cp, f.name))(self.get_parameter(f"control.{f.name}").value))
        self.detector = LineDetector(dp)
        self.core = LineFollowerCore(cp)
        if not self.get_parameter("auto_start").value:
            self.core.stop()
        self.bridge = CvBridge()
        self.debug = bool(self.get_parameter("publish_debug_image").value)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
        self.pub_arrived = self.create_publisher(Bool, "/mission/arrived", latched)
        self.pub_state = self.create_publisher(String, "/duckie/line_follower/state", latched)
        self.pub_det = self.create_publisher(Float32MultiArray, "/duckie/line_follower/detection", 10)
        self.pub_dbg = self.create_publisher(Image, "/duckie/line_follower/debug_image", 5)
        self.create_subscription(Image, self.get_parameter("image_topic").value, self.on_image, qos_profile_sensor_data)
        self.create_service(Trigger, "/duckie/line_follower/start", self.srv_start)
        self.create_service(Trigger, "/duckie/line_follower/stop", self.srv_stop)
        self.create_service(Trigger, "/duckie/line_follower/reset", self.srv_reset)
        self.led_cli = self.create_client(SetLED, "/duckie_led_control")

        self.last_image_t = None
        self.arrived_t = None
        self.arrived_sent = False
        self.last_state = None
        self.create_timer(0.1, self.watchdog)
        self.publish_state()
        self.get_logger().info(f"line_follower 시작: stop_row={cp.stop_row}, v_max={cp.v_max}, kp={cp.kp}")

    # ------------------------------------------------------------------ 유틸
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_state(self) -> None:
        if self.core.state != self.last_state:
            self.last_state = self.core.state
            self.pub_state.publish(String(data=self.core.state))
            self.get_logger().info(f"상태 -> {self.core.state}")

    def send_cmd(self, v: float, w: float) -> None:
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub_cmd.publish(m)

    # ------------------------------------------------------------------ 영상 콜백 (제어 주기 = 카메라 프레임)
    def on_image(self, msg: Image) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.now()
        self.last_image_t = self.now()
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        det = self.detector.detect(img, keep_masks=self.debug)
        out = self.core.step(det, t)
        self.send_cmd(out.v, out.w)
        if out.event == "arrived":
            self.arrived_t = self.now()
        elif out.event in ("lost", "failed"):
            self.get_logger().warn(f"이벤트: {out.event} {self.core.fail_reason}")
        self.publish_state()
        self.pub_det.publish(Float32MultiArray(data=[det.error, float(det.line_area), det.red_row,
                                                     float(det.red_area), out.v, out.w]))
        if self.debug:
            dbg = draw_debug(img, det, self.detector.p, out.state, out.v, out.w, self.core.p.stop_row)
            dm = self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8")
            dm.header = msg.header
            self.pub_dbg.publish(dm)

    def watchdog(self) -> None:
        t = self.now()
        # 영상이 끊기면 정지 (라인을 볼 수 없으면 전진하지 않음)
        if self.last_image_t is not None and t - self.last_image_t > float(self.get_parameter("image_timeout").value):
            self.send_cmd(0.0, 0.0)
        # 정지 후 settle 시간이 지나면 도착 신호 1회
        if (self.core.state == "ARRIVED" and not self.arrived_sent and self.arrived_t is not None
                and t - self.arrived_t >= float(self.get_parameter("arrive_settle_time").value)):
            self.arrived_sent = True
            self.pub_arrived.publish(Bool(data=True))
            self.get_logger().info("/mission/arrived 발행 (도킹 정지 완료)")
            if self.get_parameter("led_on_arrival").value and self.led_cli.service_is_ready():
                self.led_cli.call_async(SetLED.Request(color="green"))

    # ------------------------------------------------------------------ 서비스
    def _rearm(self) -> None:
        self.core.reset()
        self.arrived_sent = False
        self.arrived_t = None
        self.pub_arrived.publish(Bool(data=False))
        self.publish_state()

    def srv_start(self, req, res):
        if self.core.state in ("IDLE", "ARRIVED", "FAILED"):
            self._rearm()
            res.success, res.message = True, "출발 (WAIT_LINE)"
        else:
            res.success, res.message = False, f"이미 주행 중: {self.core.state}"
        return res

    def srv_stop(self, req, res):
        self.core.stop()
        self.send_cmd(0.0, 0.0)
        self.publish_state()
        res.success, res.message = True, "정지 (IDLE)"
        return res

    def srv_reset(self, req, res):
        self._rearm()
        if not self.get_parameter("auto_start").value:
            self.core.stop()
            self.publish_state()
        res.success, res.message = True, f"초기화: {self.core.state}"
        return res


def main() -> None:
    # SIGINT 를 rclpy 가 가로채지 않게 해서(KeyboardInterrupt 로 받음) 종료 직전 정지 명령을 보낼 수 있게 한다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
