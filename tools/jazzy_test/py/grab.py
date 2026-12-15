import sys, rclpy, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from PIL import Image as P
topic, out = sys.argv[1], sys.argv[2]
rclpy.init(); n = Node("grab"); got = []
def cb(m):
    if got: return
    ch = 3 if m.encoding in ("rgb8", "bgr8") else 4 if m.encoding in ("rgba8","bgra8") else 1
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width*ch].reshape(m.height, m.width, ch)
    if m.encoding.startswith("bgr"): a = a[..., [2,1,0]]
    P.fromarray(a[..., :3] if ch > 1 else a[..., 0]).save(out); got.append(1); print(topic, m.encoding, m.width, m.height)
n.create_subscription(Image, topic, cb, 2)
while not got: rclpy.spin_once(n, timeout_sec=1)
