"""mission_evaluator 재현 시험: latched DRIVING 을 /clock 보다 먼저 보낸 뒤 시뮬 시각 100 s 부터 시계를 돌린다.
기대: t_drive = 8.00, t_load = 19.50, t_total = 27.50 (수정 전에는 t_drive = 108.00)."""
import subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

csv = sys.argv[1]
L = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
rclpy.init()
n = Node("race_pub")
st = n.create_publisher(String, "/mission/state", L)
ck = n.create_publisher(Clock, "/clock", 10)
st.publish(String(data="DRIVING"))
ev = subprocess.Popen(["ros2", "run", "mission_control", "mission_evaluator", "--ros-args",
                       "-p", "use_sim_time:=true", "-p", "test_id:=RACE", "-p", f"csv_path:={csv}"])
end = time.monotonic() + 4.0           # 평가 노드가 latched DRIVING 을 받을 시간 (/clock 없음)
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
sim = 100.0
plan = {108.0: "LOADING", 127.5: "DONE"}
while sim < 135.0:
    m = Clock(); m.clock.sec = int(sim); m.clock.nanosec = int((sim % 1) * 1e9)
    ck.publish(m)
    for k in list(plan):
        if sim >= k:
            st.publish(String(data=plan.pop(k)))
    rclpy.spin_once(n, timeout_sec=0.0)
    time.sleep(0.01); sim += 0.05
time.sleep(1.0)
ev.terminate(); ev.wait(5)
print(open(csv).read())
