# SO-101 waypoint pick-and-place (Part B-1, R3)
# usage: python3 waypoint_node.py         -> waits for /mission/load_start
#        python3 waypoint_node.py --now   -> starts once (for testing)
import csv
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
OPEN, CLOSE = 1.2, 0.0

# (name, 6 joint angles [rad], move time [s])
# IK (gripper down). cube center (0.20, 0, 0.0125) m.
# place: Duckiebot cargo bed center (0, 0.20), bed floor 0.05 m high
WAYPOINTS = [
    ("pre_grasp",  [-0.003, -0.335, 0.395, 1.511, 0.046, OPEN],  3.0),
    ("grasp",      [-0.003, -0.210, 0.715, 1.066, 0.046, OPEN],  2.5),
    ("close",      [-0.003, -0.210, 0.715, 1.066, 0.046, CLOSE], 1.5),
    ("lift",       [-0.002, -0.557, 0.310, 1.578, 0.046, CLOSE], 2.0),
    ("over_place", [-1.773, -0.244, -0.003, 1.578, -0.160, CLOSE], 3.0),
    ("place",      [-1.770, 0.039, -0.046, 1.578, -0.151, CLOSE], 2.0),
    ("release",    [-1.770, 0.039, -0.046, 1.578, -0.151, OPEN],  1.0),
    ("retreat",    [-1.773, -0.244, -0.003, 1.578, -0.160, OPEN],  1.5),
    ("home_end",   [-0.002, -0.557, 0.310, 1.578, 0.046, OPEN],  3.0),
]


class WaypointNode(Node):
    def __init__(self, start_now):
        super().__init__("so101_waypoint")
        self.pub = self.create_publisher(JointState, "/so101/joint_command", 10)
        self.loaded_pub = self.create_publisher(Empty, "/mission/loaded", 10)
        self.create_subscription(Empty, "/mission/load_start", self.on_start, 10)
        self.create_subscription(Empty, "/so101/reset", self.on_reset, 10)
        self.create_subscription(String, "/so101/mode", self.on_mode, 10)
        self.create_subscription(JointState, "/so101/joint_states", self.on_state, 10)

        self.mode = "waypoint"
        self.state = "IDLE"  # IDLE -> RUNNING -> DONE
        self.current = None
        self.start_now = start_now

        fname = f"joint_log_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        self.log_file = open(fname, "w", newline="")
        self.log = csv.writer(self.log_file)
        self.log.writerow(["time_s", "waypoint"] + JOINTS)
        self.get_logger().info(f"joint command log: {fname}")
        self.create_timer(0.02, self.tick)  # 50 Hz

    def on_state(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            self.current = [d[j] for j in JOINTS]
            if self.start_now:
                self.start_now = False
                self.on_start(None)

    def on_mode(self, msg):
        self.mode = msg.data
        if self.mode != "waypoint" and self.state == "RUNNING":
            self.state = "IDLE"
            self.get_logger().warn("mode changed -> waypoint run aborted")

    def on_reset(self, _):
        self.state = "IDLE"
        self.get_logger().info("reset -> IDLE")

    def on_start(self, _):
        if self.mode != "waypoint":
            self.get_logger().warn("teleop mode: start ignored")
            return
        if self.state != "IDLE":
            self.get_logger().info(f"state {self.state}: duplicate start ignored")
            return
        if self.current is None:
            self.get_logger().warn("no /so101/joint_states yet (press Play)")
            return
        self.seg = 0
        self.seg_from = list(self.current)
        self.seg_t0 = time.monotonic()
        self.start_t = self.seg_t0
        self.state = "RUNNING"
        self.get_logger().info("waypoint run START")

    def tick(self):
        if self.state != "RUNNING":
            return
        name, target, dur = WAYPOINTS[self.seg]
        t = min((time.monotonic() - self.seg_t0) / dur, 1.0)
        s = 3 * t**2 - 2 * t**3  # cubic interpolation (zero start/end velocity)
        cmd = [a + (b - a) * s for a, b in zip(self.seg_from, target)]

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = cmd
        self.pub.publish(msg)
        self.log.writerow([f"{time.monotonic() - self.start_t:.3f}", name] + [f"{c:.4f}" for c in cmd])

        if t >= 1.0:
            self.get_logger().info(f"reached: {name}")
            self.seg += 1
            self.seg_from = list(target)
            self.seg_t0 = time.monotonic()
            if self.seg == len(WAYPOINTS):
                self.state = "DONE"
                self.log_file.flush()
                self.loaded_pub.publish(Empty())
                self.get_logger().info("waypoint run DONE -> /mission/loaded published")


def main():
    rclpy.init()
    rclpy.spin(WaypointNode("--now" in sys.argv))


if __name__ == "__main__":
    main()
