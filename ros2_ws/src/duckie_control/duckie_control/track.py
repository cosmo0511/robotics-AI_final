"""트랙(검은 라인) 기하: 구간 정의 -> 중심선 샘플링, 투영(진행거리 s, 횡오차), 정지선·도킹 목표.

ROS 의존성 없음. Isaac Sim 장면 생성, 평가 노드(ground truth 기반 측정 전용), 오프라인 시험이 함께 쓴다.
주의: 이 모듈의 위치 정보는 *평가·장면 생성용* 이다. 주행 노드(line_follower)는 사용하지 않는다.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import numpy as np
import yaml

from .params import CameraModel

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC_TRACK = os.path.normpath(os.path.join(_HERE, "..", "config", "track.yaml"))


def track_config_path() -> str:
    env = os.environ.get("DUCKIE_TRACK")
    if env:
        return env
    if os.path.exists(_SRC_TRACK):
        return _SRC_TRACK
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory("duckie_control"), "config", "track.yaml")


def load_track_config(path: str | None = None) -> dict:
    with open(path or track_config_path(), encoding="utf-8") as f:
        return yaml.safe_load(f)


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class Track:
    start: tuple[float, float, float]  # x, y, yaw[rad]
    segments: list[dict]
    line_width: float
    stop_s: float
    stop_width: float
    stop_length: float
    gaps: list[tuple[float, float]] = field(default_factory=list)
    _samples: np.ndarray | None = None  # (N, 4): x, y, yaw, s

    @staticmethod
    def from_config(cfg: dict) -> "Track":
        t = cfg["track"]
        sx, sy, syaw = t["start"]
        tr = Track(
            start=(float(sx), float(sy), math.radians(float(syaw))),
            segments=list(t["segments"]),
            line_width=float(t["line_width"]),
            stop_s=0.0,
            stop_width=float(t["stop_line"]["width"]),
            stop_length=float(t["stop_line"]["length"]),
            gaps=[(float(a), float(b)) for a, b in t.get("gaps", []) or []],
        )
        tr.stop_s = tr.length - float(t["stop_line"]["s_from_end"])
        return tr

    # ------------------------------------------------------------------ 기본 기하
    @property
    def length(self) -> float:
        total = 0.0
        for seg in self.segments:
            total += seg["length"] if seg["type"] == "line" else abs(math.radians(seg["angle"])) * seg["radius"]
        return total

    def pose_at(self, s: float) -> tuple[float, float, float]:
        """진행거리 s [m] 의 중심선 점 (x, y, yaw)."""
        x, y, yaw = self.start
        rem = max(0.0, min(s, self.length))
        for seg in self.segments:
            if seg["type"] == "line":
                d = min(rem, seg["length"])
                x += d * math.cos(yaw)
                y += d * math.sin(yaw)
            else:
                R = seg["radius"]
                total_ang = math.radians(seg["angle"])
                d = min(rem, abs(total_ang) * R)
                sign = 1.0 if total_ang > 0 else -1.0
                # 회전 중심 (왼쪽 법선 방향 = (-sin, cos))
                cxr = x - sign * R * math.sin(yaw)
                cyr = y + sign * R * math.cos(yaw)
                yaw += sign * d / R
                x = cxr + sign * R * math.sin(yaw)
                y = cyr - sign * R * math.cos(yaw)
            rem -= d
            if rem <= 1e-12:
                break
        return x, y, wrap_angle(yaw)

    def samples(self, ds: float = 0.002) -> np.ndarray:
        if self._samples is None or abs(self._samples[1, 3] - self._samples[0, 3] - ds) > 1e-9:
            n = int(math.ceil(self.length / ds)) + 1
            ss = np.linspace(0.0, self.length, n)
            self._samples = np.array([[*self.pose_at(s), s] for s in ss])
        return self._samples

    def project(self, x: float, y: float) -> tuple[float, float, float]:
        """점 (x, y) 를 중심선에 투영 -> (s, 횡오차 cte [m, 중심선 왼쪽 +], 그 점의 중심선 방향 yaw)."""
        P = self.samples()
        d2 = (P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2
        i = int(np.argmin(d2))
        px, py, pyaw, ps = P[i]
        # 접선 방향 보정
        tx, ty = math.cos(pyaw), math.sin(pyaw)
        along = (x - px) * tx + (y - py) * ty
        cte = -(x - px) * ty + (y - py) * tx
        return float(ps + along), float(cte), float(pyaw)

    def has_line_at(self, s: float) -> bool:
        if s < 0.0 or s > self.length:
            return False
        return not any(a <= s <= b for a, b in self.gaps)

    # ------------------------------------------------------------------ 정지·도킹
    def stop_line_pose(self) -> tuple[float, float, float]:
        return self.pose_at(self.stop_s)

    def dock_target(self, cam: CameraModel, stop_row: float) -> tuple[float, float, float, float]:
        """정지 기준(빨간 정지선 중심이 영상 행 stop_row 에 올 때 정지) 으로 기대되는 로봇(바퀴축) 정지 자세.
        반환: (x, y, yaw, s_axle)."""
        d_ahead = cam.row_to_ground_distance(stop_row)  # 카메라 바로 아래 점 -> 정지선 중심
        s_axle = self.stop_s - (cam.x + d_ahead)
        x, y, yaw = self.pose_at(s_axle)
        return x, y, yaw, s_axle

    def start_pose(self, s: float, lateral: float, yaw_deg: float) -> tuple[float, float, float]:
        """시험 출발 자세: 중심선 s 지점에서 왼쪽으로 lateral [m], 라인 방향 대비 yaw_deg 회전."""
        x, y, yaw = self.pose_at(s)
        x -= lateral * math.sin(yaw)
        y += lateral * math.cos(yaw)
        return x, y, wrap_angle(yaw + math.radians(yaw_deg))

    # ------------------------------------------------------------------ 그리기용 폴리곤
    def strip_polygons(self, ds: float = 0.005) -> list[np.ndarray]:
        """검은 라인 띠(라인 끊김 구간 제외)를 (N, 2, 2) 좌/우 경계점 배열 목록으로."""
        hw = self.line_width / 2.0
        n = int(math.ceil(self.length / ds)) + 1
        strips, cur = [], []
        for s in np.linspace(0.0, self.length, n):
            if not self.has_line_at(s):
                if len(cur) > 1:
                    strips.append(np.array(cur))
                cur = []
                continue
            x, y, yaw = self.pose_at(s)
            nx, ny = -math.sin(yaw), math.cos(yaw)
            cur.append([[x + hw * nx, y + hw * ny], [x - hw * nx, y - hw * ny]])
        if len(cur) > 1:
            strips.append(np.array(cur))
        return strips

    def stop_line_corners(self) -> np.ndarray:
        x, y, yaw = self.stop_line_pose()
        c, s = math.cos(yaw), math.sin(yaw)
        hw, hl = self.stop_width / 2.0, self.stop_length / 2.0
        pts = [(-hw, -hl), (hw, -hl), (hw, hl), (-hw, hl)]
        return np.array([[x + a * c - b * s, y + a * s + b * c] for a, b in pts])
