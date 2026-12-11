"""duckie_base: Duckiebot 저수준 인터페이스 노드 (R1).

서비스
  /duckie_led_control      duckie_interfaces/srv/SetLED   LED 색 변경 (red|green|blue|white|off)
구독
  /duckie/cmd_vel          geometry_msgs/Twist   고수준: linear.x = v [m/s], angular.z = w [rad/s] (+ = 왼쪽/반시계)
  /duckie/wheel_left_cmd   std_msgs/Float64      저수준: 왼쪽 바퀴 각속도 [rad/s] (+ = 전진 방향)
  /duckie/wheel_right_cmd  std_msgs/Float64      저수준: 오른쪽 바퀴 각속도 [rad/s]
발행
  /duckie/joint_command    sensor_msgs/JointState  Isaac Sim 바퀴 속도 명령 (velocity [rad/s])
  /duckie/led_state        std_msgs/String (latched) 현재 LED 색 -> Isaac Sim 이 LED 재질 색을 바꿈
  /duckie/wheel_cmd_mode   std_msgs/String (latched) 현재 명령 출처: cmd_vel | wheels | none

변환식 (차동구동):  wL = (v - L*w/2) / r,  wR = (v + L*w/2) / r      r, L 은 duckiebot_params.yaml
안전: 마지막 명령 후 cmd_timeout [s] 동안 새 명령이 없으면 바퀴 0 (명령 노드가 죽어도 멈춤)
명령 중재: 저수준(wheels)과 고수준(cmd_vel) 중 가장 최근에 받은 쪽만 사용 (동시에 섞지 않음)
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from duckie_interfaces.srv import SetLED

from .params import DriveModel, load_params

LED_COLORS = ("red", "green", "blue", "white", "off")


class DuckieBase(Node):
    def __init__(self) -> None:
        super().__init__("duckie_base")
        P = load_params()
        self.drive = DriveModel.from_params(P)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("rate", 30.0)
        self.declare_parameter("left_joint", "left_wheel_joint")
        self.declare_parameter("right_joint", "right_wheel_joint")
        self.timeout = float(self.get_parameter("cmd_timeout").value)
        self.jl = self.get_parameter("left_joint").value
        self.jr = self.get_parameter("right_joint").value

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(JointState, "/duckie/joint_command", 10)
        self.pub_led = self.create_publisher(String, "/duckie/led_state", latched)
        self.pub_mode = self.create_publisher(String, "/duckie/wheel_cmd_mode", latched)
        self.create_subscription(Twist, "/duckie/cmd_vel", self.on_twist, 10)
        self.create_subscription(Float64, "/duckie/wheel_left_cmd", lambda m: self.on_wheel("L", m), 10)
        self.create_subscription(Float64, "/duckie/wheel_right_cmd", lambda m: self.on_wheel("R", m), 10)
        self.create_service(SetLED, "/duckie_led_control", self.on_led)

        self.twist_cmd = (0.0, 0.0)
        self.twist_t = None
        self.wheel_cmd = {"L": 0.0, "R": 0.0}
        self.wheel_t = {"L": None, "R": None}
        self.mode = None
        self.led = "off"
        self.pub_led.publish(String(data=self.led))
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self.tick)
        self.get_logger().info(
            f"duckie_base 시작: r={self.drive.r} m, L={self.drive.L} m, 바퀴 최대 {self.drive.wheel_max} rad/s")

    # ------------------------------------------------------------------ 콜백
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_twist(self, msg: Twist) -> None:
        self.twist_cmd = self.drive.twist_to_wheels(float(msg.linear.x), float(msg.angular.z))
        self.twist_t = self.now()

    def on_wheel(self, side: str, msg: Float64) -> None:
        w = max(-self.drive.wheel_max, min(self.drive.wheel_max, float(msg.data)))
        self.wheel_cmd[side] = w
        self.wheel_t[side] = self.now()

    def on_led(self, req: SetLED.Request, res: SetLED.Response) -> SetLED.Response:
        color = req.color.strip().lower()
        if color in ("false", "0"):
            # YAML 1.1 에서 따옴표 없는 off 는 bool False 로 읽힌다: {color: off} -> 'False'
            color = "off"
        if color not in LED_COLORS:
            res.success = False
            res.message = f"지원하지 않는 색 '{req.color}'. 가능: {', '.join(LED_COLORS)}"
            return res
        self.led = color
        self.pub_led.publish(String(data=color))
        res.success = True
        res.message = f"LED -> {color}"
        self.get_logger().info(res.message)
        return res

    # ------------------------------------------------------------------ 주기 발행
    def tick(self) -> None:
        t = self.now()
        # 나이가 음수 = 시뮬레이션 시계가 뒤로 감(시뮬레이터 재시작) -> 오래된 명령으로 보고 버린다.
        # (이 검사가 없으면 이전 실행의 명령이 새 실행에서 계속 유효해져 로봇이 스스로 움직였다 — 통합 시험에서 발견)
        fresh = lambda ts: ts is not None and 0.0 <= (t - ts) <= self.timeout  # noqa: E731
        wheel_ts = [ts for ts in self.wheel_t.values() if fresh(ts)]
        twist_ok = fresh(self.twist_t)
        mode, wl, wr = "none", 0.0, 0.0
        if wheel_ts and (not twist_ok or max(wheel_ts) >= self.twist_t):
            mode = "wheels"
            wl = self.wheel_cmd["L"] if fresh(self.wheel_t["L"]) else 0.0
            wr = self.wheel_cmd["R"] if fresh(self.wheel_t["R"]) else 0.0
        elif twist_ok:
            mode = "cmd_vel"
            wl, wr = self.twist_cmd
        if mode != self.mode:
            self.mode = mode
            self.pub_mode.publish(String(data=mode))
            self.get_logger().info(f"바퀴 명령 출처: {mode}")
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.jl, self.jr]
        js.velocity = [float(wl), float(wr)]
        self.pub_cmd.publish(js)


def main() -> None:
    # SIGINT 를 rclpy 가 가로채지 않게 해서(KeyboardInterrupt 로 받음) 종료 직전 정지 명령을 보낼 수 있게 한다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DuckieBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 종료 시 정지 명령
        js = JointState(name=[node.jl, node.jr], velocity=[0.0, 0.0])
        node.pub_cmd.publish(js)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
