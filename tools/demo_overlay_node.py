#!/usr/bin/env python3
"""시연 영상용 오버레이 (통합 미션 R6). 화면 녹화(ffmpeg x11grab) 위에 얹을 1280x720 RGBA 프레임을 stdout 으로 낸다.

- 오른쪽 아래: 추적 카메라 /sim/chase_cam/image_raw (run_sim.py --chase-cam, LED 색 확인용)
- 왼쪽 위: 시험 ID·출발 조건·배속 표시, /mission/state, LED 색, 시뮬레이션 시간
미션 노드·Isaac 에는 아무것도 보내지 않는다 (구독만).

사용 (tools/record_trial.sh 가 실행):
  python3 tools/demo_overlay_node.py --test-id I-01 --cond A-01 | ffmpeg ... -f rawvideo -pix_fmt rgba -s 1280x720 -i - ...
"""
import argparse
import sys
import threading
import time

import numpy as np
import rclpy
from PIL import Image, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String

W, H = 1280, 720
PIP_W, PIP_H = 400, 300
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
LED_RGB = {"red": (230, 40, 40), "green": (40, 200, 70), "blue": (40, 110, 240), "white": (240, 240, 240),
           "off": (70, 70, 70)}


class Overlay(Node):
    def __init__(self, test_id: str, cond: str, distro: str):
        super().__init__("demo_overlay")
        self.title = f"{test_id} · 출발 조건 {cond} · 화면 녹화 그대로 (배속·편집 없음)"
        self.sub_title = f"Isaac Sim 5.1 · ROS 2 {distro} · 사람 개입 없음"
        self.state = "-"
        self.led = "off"
        self.sim_t = None
        self.t0 = None   # 출발(DRIVING) 시각, 시뮬레이션 시간
        self.chase = None
        self.lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/mission/state", self.on_state, latched)
        self.create_subscription(String, "/duckie/led_state", self.on_led, 10)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(RosImage, "/sim/chase_cam/image_raw", self.on_chase, 2)

    def on_state(self, m):
        with self.lock:
            self.state = m.data
            if m.data.startswith("DRIVING") and self.t0 is None and self.sim_t is not None:
                self.t0 = self.sim_t

    def on_led(self, m):
        with self.lock:
            self.led = m.data.strip().lower()

    def on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9

    def on_chase(self, m):
        if m.encoding != "rgb8":
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        img = Image.fromarray(a).resize((PIP_W, PIP_H))
        with self.lock:
            self.chase = img


def render(o: Overlay, f_big, f_mid, f_small) -> bytes:
    canvas = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(canvas)
    with o.lock:
        state, led, chase, t0, sim_t = o.state, o.led, o.chase, o.t0, o.sim_t
    # 왼쪽 위 정보 상자
    d.rectangle([0, 0, 760, 128], fill=(0, 0, 0, 165))
    d.text((14, 6), o.title, font=f_big, fill=(255, 255, 255, 255))
    d.text((14, 40), o.sub_title, font=f_small, fill=(210, 210, 210, 255))
    d.text((14, 66), f"/mission/state: {state}", font=f_mid, fill=(255, 230, 120, 255))
    el = f"{sim_t - t0:5.1f} s" if (t0 is not None and sim_t is not None) else "  -"
    d.text((14, 96), f"출발 후 시뮬레이션 시간 {el}", font=f_small, fill=(210, 210, 210, 255))
    # LED 표시
    d.text((520, 96), "LED", font=f_small, fill=(210, 210, 210, 255))
    d.ellipse([566, 96, 590, 120], fill=LED_RGB.get(led, (70, 70, 70)) + (255,), outline=(255, 255, 255, 255))
    d.text((598, 96), led, font=f_small, fill=(255, 255, 255, 255))
    # 오른쪽 아래 추적 카메라
    x0, y0 = W - PIP_W - 12, H - PIP_H - 12
    d.rectangle([x0 - 3, y0 - 30, x0 + PIP_W + 3, y0 + PIP_H + 3], fill=(0, 0, 0, 190))
    d.text((x0 + 4, y0 - 28), "추적 카메라 (/sim/chase_cam)", font=f_small, fill=(255, 255, 255, 255))
    if chase is not None:
        canvas.paste(chase.convert("RGBA"), (x0, y0))
    return canvas.tobytes()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--test-id", default="I-01")
    ap.add_argument("--cond", default="A-01")
    ap.add_argument("--distro", default="Humble")
    ap.add_argument("--fps", type=float, default=15.0)
    a = ap.parse_args()
    rclpy.init()
    o = Overlay(a.test_id, a.cond, a.distro)
    threading.Thread(target=rclpy.spin, args=(o,), daemon=True).start()
    f_big, f_mid, f_small = (ImageFont.truetype(FONT, s) for s in (24, 22, 18))
    out = sys.stdout.buffer
    period = 1.0 / a.fps
    nxt = time.monotonic()
    try:
        while rclpy.ok():
            out.write(render(o, f_big, f_mid, f_small))
            out.flush()
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        o.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
