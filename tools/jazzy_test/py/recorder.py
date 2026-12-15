#!/usr/bin/env python3
"""통합 미션 녹화 (구독만, 미션에 아무것도 보내지 않음).
Isaac 카메라 토픽 4개 + /mission/state·LED·시뮬레이션 시간·큐브 위치를 1280x1080 한 화면으로 합쳐 mp4 로 쓰고,
상태가 바뀔 때마다 합성 화면과 카메라 원본을 PNG 로 저장한다.
  python3 recorder.py --test-id I-01 --cond A-01 --out /out/I-01
"""
import argparse, os, signal, subprocess, threading, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from PIL import Image, ImageDraw, ImageFont

W, H, TOP = 1280, 1080, 120
PW, PH = 640, 480
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
LED_RGB = {"red": (230, 40, 40), "green": (40, 200, 70), "blue": (40, 110, 240), "white": (240, 240, 240), "off": (70, 70, 70)}
PANELS_PARTA = [("track", "/sim/track_cam/image_raw", "전경 카메라 (트랙 전체)"),
                ("debug", "/duckie/line_follower/debug_image", "라인 검출 디버그 영상 (영상처리)"),
                ("chase", "/sim/chase_cam/image_raw", "추적 카메라 (LED 확인)"),
                ("duckie", "/duckie/camera/image_raw", "Duckiebot 카메라 (라인 추종 입력)")]
PANELS = [("track", "/sim/track_cam/image_raw", "전경 카메라 (트랙 전체)"),
          ("overview", "/sim/overview_cam/image_raw", "적재 구역 카메라 (SO-101)"),
          ("chase", "/sim/chase_cam/image_raw", "추적 카메라 (LED 확인)"),
          ("duckie", "/duckie/camera/image_raw", "Duckiebot 카메라 (라인 추종 입력)")]


def to_pil(m):
    ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(m.encoding)
    if ch is None:
        return None
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch].reshape(m.height, m.width, ch)
    if m.encoding.startswith("bgr"):
        a = a[..., [2, 1, 0]]
    return Image.fromarray(a[..., :3] if ch > 1 else a[..., 0]).convert("RGB")


class Rec(Node):
    def __init__(self, a):
        super().__init__("mission_recorder")
        self.a = a
        self.lock = threading.Lock()
        self.panels = PANELS_PARTA if a.parta else PANELS
        self.img = {k: None for k, _, _ in self.panels}
        self.cond_live = a.cond
        self.state, self.led, self.sim_t, self.t0, self.cube = "-", "off", None, None, None
        self.events = []  # (wall, sim, state)
        self.prev = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/duckie/line_follower/state" if a.parta else "/mission/state", self.on_state, latched)
        self.create_subscription(String, "/sim/start_condition", lambda m: setattr(self, "cond_live", m.data), latched)
        self.create_subscription(String, "/duckie/led_state", lambda m: setattr(self, "led", m.data.strip().lower()), 10)
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "sim_t", m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(PoseStamped, "/sim/cube/pose", self.on_cube, 10)
        for k, topic, _ in self.panels:
            self.create_subscription(RosImage, topic, lambda m, k=k: self.on_img(k, m), 2)

    def on_img(self, k, m):
        im = to_pil(m)
        if im is not None:
            with self.lock:
                self.img[k] = im

    def on_cube(self, m):
        p = m.pose.position
        self.cube = (p.x, p.y, p.z)

    def on_state(self, m):
        with self.lock:
            if m.data == self.state:
                return
            self.state = m.data
            if self.a.parta:
                if m.data in ("WAIT_LINE", "SEARCH", "FOLLOW") and (self.t0 is None or self.prev in ("IDLE", "ARRIVED", "FAILED", None)):
                    self.t0 = self.sim_t
            elif m.data.startswith("DRIVING") and self.t0 is None and self.sim_t is not None:
                self.t0 = self.sim_t
            self.prev = m.data
            if not self.a.parta or m.data in ("ARRIVED", "SEARCH", "FAILED"):
                self.events.append([time.monotonic(), self.sim_t, f"{self.cond_live}_{m.data}" if self.a.parta else m.data, False])


def render(r, fonts):
    f_big, f_mid, f_small = fonts
    c = Image.new("RGB", (W, H), (18, 18, 22))
    d = ImageDraw.Draw(c)
    with r.lock:
        imgs = dict(r.img)
        state, led, sim_t, t0, cube = r.state, r.led, r.sim_t, r.t0, r.cube
    head = f"Part A · 출발 조건 {r.cond_live}" if r.a.parta else f"{r.a.test_id} · 출발 조건 {r.a.cond}"
    d.text((14, 6), f"{head} · Isaac Sim 5.1 + ROS 2 Jazzy (Ubuntu 24.04) · 배속·편집 없음",
           font=f_big, fill=(255, 255, 255))
    d.text((14, 44), f"{'/duckie/line_follower/state' if r.a.parta else '/mission/state'}: {state}", font=f_mid, fill=(255, 230, 120))
    el = f"{sim_t - t0:5.1f} s" if (t0 is not None and sim_t is not None) else "  -"
    st = f"{sim_t:6.1f} s" if sim_t is not None else "-"
    d.text((14, 82), f"{'시험' if r.a.parta else '출발'} 후 시뮬레이션 시간 {el}   (sim {st})", font=f_small, fill=(210, 210, 210))
    cs = f"큐브 (m): {cube[0]:.3f}, {cube[1]:.3f}, {cube[2]:.3f}" if cube else "큐브: -"
    d.text((560, 82), cs, font=f_small, fill=(210, 210, 210))
    d.text((1010, 44), "LED", font=f_mid, fill=(210, 210, 210))
    d.ellipse([1066, 46, 1096, 76], fill=LED_RGB.get(led, (70, 70, 70)), outline=(255, 255, 255))
    d.text((1106, 44), led, font=f_mid, fill=(255, 255, 255))
    for i, (k, _, label) in enumerate(r.panels):
        x, y = (i % 2) * PW, TOP + (i // 2) * PH
        im = imgs.get(k)
        if im is not None:
            c.paste(im.resize((PW, PH)), (x, y))
        else:
            d.text((x + 20, y + PH // 2), "(영상 없음)", font=f_mid, fill=(120, 120, 120))
        d.rectangle([x, y, x + 330, y + 28], fill=(0, 0, 0))
        d.text((x + 6, y + 2), label, font=f_small, fill=(255, 255, 255))
    return c, imgs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--test-id", default="I-01")
    ap.add_argument("--cond", default="A-01")
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--parta", action="store_true", help="Part A 시험 녹화 (line_follower 상태, 디버그 영상)")
    a = ap.parse_args()
    os.makedirs(a.out + "/screenshots", exist_ok=True)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init()
    r = Rec(a)
    threading.Thread(target=rclpy.spin, args=(r,), daemon=True).start()
    fonts = tuple(ImageFont.truetype(FONT, s) for s in (26, 26, 20))
    vid = f"{a.out}/{a.test_id}_jazzy_1x.mp4"
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                           "-framerate", str(a.fps), "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
                           "-pix_fmt", "yuv420p", "-movflags", "+faststart", vid], stdin=subprocess.PIPE)
    period, nxt, n = 1.0 / a.fps, time.monotonic(), 0
    try:
        while rclpy.ok():
            frame, imgs = render(r, fonts)
            ff.stdin.write(frame.tobytes())
            now = time.monotonic()
            with r.lock:
                due = [e for e in r.events if not e[3] and now - e[0] >= 1.0]
                for e in due:
                    e[3] = True
            for e in due:
                n += 1
                tag = f"{n:02d}_{e[2].split()[0].replace('/', '_')}"
                frame.save(f"{a.out}/screenshots/{a.test_id}_{tag}.png")
                for k in ("overview", "track", "chase", "debug"):
                    if imgs.get(k) is not None:
                        imgs[k].save(f"{a.out}/screenshots/{a.test_id}_{tag}_{k}.png")
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        try:
            frame, imgs = render(r, fonts)
            frame.save(f"{a.out}/screenshots/{a.test_id}_99_final.png")
            for k in ("overview", "track", "chase"):
                if imgs.get(k) is not None:
                    imgs[k].save(f"{a.out}/screenshots/{a.test_id}_99_final_{k}.png")
            with open(f"{a.out}/{a.test_id}_states.csv", "w") as f:
                f.write("wall_s,sim_s,state\n")
                w0 = r.events[0][0] if r.events else 0
                for e in r.events:
                    f.write(f"{e[0] - w0:.2f},{e[1] if e[1] is not None else ''},{e[2]}\n")
        finally:
            ff.stdin.close()
            ff.wait()
            r.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
