# [run on the laptop with the lerobot_0.6 env] read the real leader arm and send it over UDP
import json
import socket
import sys
import time

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
LEADER_ID = "leader"  # ~/.cache/huggingface/lerobot/calibration/teleoperators/so_leader/leader.json

leader = SO101Leader(SO101LeaderConfig(port=PORT, id=LEADER_ID, use_degrees=True))
leader.connect()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
print("reading leader arm ... (Ctrl+C to stop)")
try:
    n = 0
    while True:
        a = leader.get_action()  # body joints: degrees, gripper: 0~100
        sock.sendto(json.dumps(a).encode(), ("127.0.0.1", 5005))
        if n % 30 == 0:
            print("  ".join(f"{k.split('.')[0]}={v:7.1f}" for k, v in a.items()))
        n += 1
        time.sleep(1 / 30)
finally:
    leader.disconnect()
