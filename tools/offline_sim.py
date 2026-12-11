#!/usr/bin/env python3
"""오프라인 SIL(Software-in-the-Loop) 시험: 합성 카메라 영상 + 차동구동 기구학 + 실제 주행 코드.

목적
  - Isaac Sim 없이 영상처리(line_detector)·제어(follower_core) 코드를 폐루프로 검증하고 파라미터를 조정한다.
  - 카메라 영상은 duckiebot_params.yaml 의 장착 자세·화각과 track.yaml 의 트랙으로 직접 투영해 만든다.
  - 이 시험은 Isaac Sim 시험을 *대신하지 않는다* (물리·렌더링 차이). 보고서에는 사전 검증으로만 적는다.

사용 예
  python3 tools/offline_sim.py                     # 모든 출발 조건(A-01~A-05)
  python3 tools/offline_sim.py --cond A-02 --save-frames out/
  python3 tools/offline_sim.py --gap 0.62 0.70     # 라인 끊김 구간 추가 시험
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import cv2
import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "ros2_ws", "src", "duckie_control"))

from duckie_control.follower_core import ControlParams, LineFollowerCore  # noqa: E402
from duckie_control.line_detector import DetectorParams, LineDetector, draw_debug  # noqa: E402
from duckie_control.params import CameraModel, DriveModel, load_params  # noqa: E402
from duckie_control.track import Track, load_track_config, wrap_angle  # noqa: E402


class SyntheticCamera:
    """로봇 자세 -> 카메라 영상(BGR). 픽셀마다 지면 점을 미리 계산해 두고 월드로 옮겨 색을 정한다."""

    def __init__(self, cam: CameraModel, track: Track, cfg: dict, ss: int = 2, seed: int = 0):
        self.cam, self.track, self.ss = cam, track, ss
        W, H = cam.width * ss, cam.height * ss
        us, vs = np.meshgrid((np.arange(W) + 0.5) / ss - 0.5, (np.arange(H) + 0.5) / ss - 0.5)
        xn = (us - cam.cx) / cam.fx
        yn = (vs - cam.cy) / cam.fy
        s, c = math.sin(cam.pitch), math.cos(cam.pitch)
        denom = yn * c + s
        self.valid = denom > 1e-6
        t = np.where(self.valid, cam.h / np.where(self.valid, denom, 1.0), 0.0)
        self.X = cam.x + t * (c - yn * s)
        self.Y = -t * xn
        self.valid &= t < 3.0
        P = track.samples(0.001)
        self.P = P
        self.tree = cKDTree(P[:, :2])
        self.stop_poly = track.stop_line_corners().astype(np.float32)
        lz = cfg["loading_zone"]
        cxz, cyz = lz["center"]
        hx, hy = lz["size"][0] / 2, lz["size"][1] / 2
        self.zone = (cxz - hx, cxz + hx, cyz - hy, cyz + hy)
        self.rng = np.random.default_rng(seed)

    def render(self, x: float, y: float, yaw: float, noise: float = 3.0) -> np.ndarray:
        H, W = self.X.shape
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * self.X - s * self.Y
        wy = y + s * self.X + c * self.Y
        img = np.empty((H, W, 3), np.float32)
        img[:] = (200, 203, 205)  # 밝은 회색 바닥 (BGR)
        # 원근에 따른 약한 밝기 변화
        img *= (0.92 + 0.08 * np.clip(self.X / 0.3, 0, 1))[..., None]
        # 적재 구역 판
        x0, x1, y0, y1 = self.zone
        zone = (wx > x0) & (wx < x1) & (wy > y0) & (wy < y1)
        img[zone] = (150, 190, 215)
        # 검은 라인
        pts = np.stack([wx.ravel(), wy.ravel()], 1)
        d, i = self.tree.query(pts)
        d, i = d.reshape(H, W), i.reshape(H, W)
        ps = self.P[i, 3]
        line = (d <= self.track.line_width / 2) & (ps > 1e-4) & (ps < self.track.length - 1e-4)
        for a, b in self.track.gaps:
            line &= ~((ps >= a) & (ps <= b))
        img[line] = (25, 25, 25)
        # 빨간 정지선
        poly = self.stop_poly
        red = np.ones_like(line)
        for k in range(4):
            ax, ay = poly[k]
            bx, by = poly[(k + 1) % 4]
            red &= ((bx - ax) * (wy - ay) - (by - ay) * (wx - ax)) >= 0
        img[red] = (35, 35, 200)
        img[~self.valid] = (180, 170, 160)  # 지평선 위 (벽)
        img += self.rng.normal(0, noise, img.shape).astype(np.float32)
        img = np.clip(img, 0, 255).astype(np.uint8)
        if self.ss > 1:
            img = cv2.resize(img, (self.cam.width, self.cam.height), interpolation=cv2.INTER_AREA)
        return img


def run(cond_id: str, cond: dict, args, P, tcfg, out_dir: str | None) -> dict:
    cam = CameraModel.from_params(P)
    drive = DriveModel.from_params(P)
    track = Track.from_config(tcfg)
    if args.gap:
        track.gaps.append((args.gap[0], args.gap[1]))
    rend = SyntheticCamera(cam, track, tcfg, seed=args.seed)
    det = LineDetector(DetectorParams())
    cp = ControlParams()
    core = LineFollowerCore(cp)
    x, y, yaw = track.start_pose(cond["s"], cond["lateral"], cond["yaw_deg"])
    wl = wr = 0.0
    cmd = (0.0, 0.0)
    pending = [(0.0, 0.0)] * args.latency_frames
    dt_cam = 1.0 / P["camera"]["fps"]
    sub = 8
    t = 0.0
    traj, max_cte, max_cte_follow = [], 0.0, 0.0
    result = {"id": cond_id, "result": "timeout", "time": None}
    off_line = False
    frame = 0
    while t < args.tmax:
        img = rend.render(x, y, yaw)
        d = det.detect(img, keep_masks=out_dir is not None)
        out = core.step(d, t)
        pending.append((out.v, out.w))
        cmd = pending.pop(0)
        if out_dir is not None and frame % args.save_every == 0:
            dbg = draw_debug(img, d, det.p, out.state, out.v, out.w, cp.stop_row)
            cv2.imwrite(os.path.join(out_dir, f"{cond_id}_{frame:04d}.png"), dbg)
        # 바퀴 명령 -> 1차 지연(모터) -> 적분
        twl, twr = drive.twist_to_wheels(*cmd)
        for _ in range(sub):
            h = dt_cam / sub
            a = h / (args.motor_tau + h)
            wl += a * (twl - wl)
            wr += a * (twr - wr)
            v, w = drive.wheels_to_twist(wl * args.slip, wr * args.slip)
            w *= args.rot_slip
            x += v * math.cos(yaw) * h
            y += v * math.sin(yaw) * h
            yaw = wrap_angle(yaw + w * h)
        t += dt_cam
        frame += 1
        s_now, cte, _ = track.project(x, y)
        traj.append((t, x, y, yaw, out.state, cte))
        if out.state in ("FOLLOW", "APPROACH"):
            max_cte_follow = max(max_cte_follow, abs(cte))
        max_cte = max(max_cte, abs(cte))
        if abs(cte) > track.line_width / 2 + 0.02:
            off_line = True
        if out.event == "arrived" or out.state in ("ARRIVED", "FAILED"):
            # 정지 후 남은 관성 반영
            for _ in range(20):
                a = (dt_cam / sub) / (args.motor_tau + dt_cam / sub)
                wl += a * (0 - wl)
                wr += a * (0 - wr)
                v, w = drive.wheels_to_twist(wl, wr)
                x += v * math.cos(yaw) * dt_cam / sub
                y += v * math.sin(yaw) * dt_cam / sub
                yaw = wrap_angle(yaw + w * dt_cam / sub)
            result["result"] = out.state
            result["time"] = round(t, 2)
            break
    tx, ty, tyaw, _ = track.dock_target(cam, cp.stop_row)
    c, s = math.cos(tyaw), math.sin(tyaw)
    e_long = (x - tx) * c + (y - ty) * s
    e_lat = -(x - tx) * s + (y - ty) * c
    e_yaw = math.degrees(wrap_angle(yaw - tyaw))
    tol = tcfg["dock_tolerance"]
    result.update(
        e_long_cm=round(100 * e_long, 2), e_lat_cm=round(100 * e_lat, 2), e_yaw_deg=round(e_yaw, 2),
        max_cte_follow_cm=round(100 * max_cte_follow, 2), lost_events=core.lost_events,
        off_line=off_line,
        in_tol=(result["result"] == "ARRIVED" and abs(e_long) <= tol["longitudinal"]
                and abs(e_lat) <= tol["lateral"] and abs(e_yaw) <= tol["yaw_deg"]),
    )
    result["traj"] = traj
    return result


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cond", nargs="*", default=None)
    ap.add_argument("--tmax", type=float, default=40.0)
    ap.add_argument("--latency-frames", type=int, default=1)
    ap.add_argument("--motor-tau", type=float, default=0.05)
    ap.add_argument("--slip", type=float, default=1.0, help="바퀴 미끄럼 비율 (1 = 없음)")
    ap.add_argument("--rot-slip", type=float, default=1.0,
                    help="회전 추가 손실 비율 (Isaac 자체 시험: dt 1/240 에서 전진 0.98, 회전 0.94 -> --slip 0.98 --rot-slip 0.96)")
    ap.add_argument("--gap", type=float, nargs=2, default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-frames", default=None)
    ap.add_argument("--save-every", type=int, default=10)
    ap.add_argument("--plot", default=None, help="궤적 그림 저장 경로 (.png)")
    args = ap.parse_args()
    P = load_params()
    tcfg = load_track_config()
    conds = tcfg["start_conditions"]
    ids = args.cond or list(conds)
    if args.save_frames:
        os.makedirs(args.save_frames, exist_ok=True)
    results = [run(i, conds[i], args, P, tcfg, args.save_frames) for i in ids]
    print(f"{'ID':6} {'결과':8} {'시간s':>6} {'e_long':>7} {'e_lat':>6} {'e_yaw':>6} {'maxCTE':>7} {'lost':>4} {'이탈':>4} 허용범위")
    for r in results:
        print(f"{r['id']:6} {r['result']:8} {r['time'] if r['time'] is not None else '-':>6} "
              f"{r['e_long_cm']:7.2f} {r['e_lat_cm']:6.2f} {r['e_yaw_deg']:6.2f} {r['max_cte_follow_cm']:7.2f} "
              f"{r['lost_events']:4d} {str(r['off_line']):>5} {r['in_tol']}")
    if args.plot:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        track = Track.from_config(tcfg)
        S = track.samples(0.005)
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot(S[:, 0], S[:, 1], "k-", lw=4, alpha=0.3, label="line")
        sp = track.stop_line_corners()
        ax.fill(sp[:, 0], sp[:, 1], color="r", alpha=0.6, label="stop line")
        for r in results:
            T = np.array([(p[1], p[2]) for p in r["traj"]])
            ax.plot(T[:, 0], T[:, 1], lw=1, label=r["id"])
        cam = CameraModel.from_params(P)
        tx, ty, _, _ = track.dock_target(cam, ControlParams().stop_row)
        ax.plot(tx, ty, "b+", ms=12, label="dock target (axle)")
        ax.set_aspect("equal")
        ax.legend(fontsize=7)
        ax.set_title("offline SIL trajectories (axle center)")
        fig.savefig(args.plot, dpi=150, bbox_inches="tight")
        print("saved", args.plot)


if __name__ == "__main__":
    main()
