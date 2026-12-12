# [ROS 2 shell] leader arm (UDP) -> /so101/joint_command, only when /so101/mode == teleop
# run: ros2 run so101_control teleop_node --ros-args -p calib_file:=$PWD/partB1/teleop_calib.json
# calibration: sim[rad] = SIGN * radians(leader_deg - ZERO_deg)
#   /so101/teleop_zero (std_msgs/Empty)  : leader is in the sim zero pose -> store ZERO
#   /so101/teleop_flip (std_msgs/String) : joint name -> reverse its direction
import json
import math
import os
import socket

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LIMITS = [(-1.920, 1.920), (-1.745, 1.745), (-1.690, 1.690),
          (-1.658, 1.658), (-2.744, 2.841), (-0.175, 1.745)]
G_CLOSE, G_OPEN = 0.0, 1.2
CALIB = "/workspace/so101_project/teleop_calib.json"  # default; override: --ros-args -p calib_file:=<path>


class Teleop(Node):
    def __init__(self):
        super().__init__("so101_teleop")
        self.pub = self.create_publisher(JointState, "/so101/joint_command", 10)
        self.create_subscription(String, "/so101/mode", self.on_mode, 10)
        self.create_subscription(Empty, "/so101/teleop_zero", self.on_zero, 10)
        self.create_subscription(String, "/so101/teleop_flip", self.on_flip, 10)
        self.mode = "waypoint"
        self.last = None
        self.calib = self.declare_parameter("calib_file", CALIB).value
        self.cal = {"zero": {j: 0.0 for j in JOINTS[:-1]}, "sign": {j: 1 for j in JOINTS}}
        if os.path.exists(self.calib):
            self.cal = json.load(open(self.calib))
            self.get_logger().info(f"loaded {self.calib}")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 5005))
        self.sock.setblocking(False)
        self.create_timer(1 / 30, self.tick)
        self.show()

    def show(self):
        for j in JOINTS:
            z = self.cal["zero"].get(j, 0.0)
            self.get_logger().info(f"CALIB {j:13s} sign={self.cal['sign'][j]:+d} zero={z:+7.1f} deg")

    def save(self):
        json.dump(self.cal, open(self.calib, "w"), indent=1)
        self.show()

    def on_mode(self, msg):
        self.mode = msg.data
        self.get_logger().info(f"mode = {self.mode}")

    def on_zero(self, _):
        if self.last is None:
            self.get_logger().warn("no leader data yet")
            return
        for j in JOINTS[:-1]:
            self.cal["zero"][j] = round(self.last[f"{j}.pos"], 1)
        self.get_logger().info("ZERO stored")
        self.save()

    def on_flip(self, msg):
        j = msg.data.strip()
        if j in JOINTS:
            self.cal["sign"][j] *= -1
            self.get_logger().info(f"FLIP {j}")
            self.save()

    def tick(self):
        data = None
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
        if data is None:
            return
        a = json.loads(data)
        self.last = a
        if self.mode != "teleop":
            return
        s, z = self.cal["sign"], self.cal["zero"]
        pos = [s[j] * math.radians(a[f"{j}.pos"] - z[j]) for j in JOINTS[:-1]]
        g = a["gripper.pos"] / 100.0
        if s["gripper"] < 0:
            g = 1.0 - g
        pos.append(G_CLOSE + g * (G_OPEN - G_CLOSE))
        pos = [min(max(p, lo), hi) for p, (lo, hi) in zip(pos, LIMITS)]

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = pos
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(Teleop())


if __name__ == "__main__":
    main()
