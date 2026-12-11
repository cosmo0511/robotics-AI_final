"""duckiebot_params.yaml 로더 (ROS 없이도 동작).

duckie_description/config/duckiebot_params.yaml 가 단일 원본이다.
- ROS 2 설치 환경: ament_index 로 duckie_description 공유 경로를 찾는다.
- 소스 트리(Isaac Sim 스크립트, 오프라인 시험): 이 파일 기준 상대 경로로 찾는다.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC_PARAMS = os.path.normpath(
    os.path.join(_HERE, "..", "..", "duckie_description", "config", "duckiebot_params.yaml")
)


def params_path() -> str:
    env = os.environ.get("DUCKIE_PARAMS")
    if env:
        return env
    if os.path.exists(_SRC_PARAMS):
        return _SRC_PARAMS
    try:  # 설치된 패키지
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory("duckie_description"), "config", "duckiebot_params.yaml")
    except Exception as exc:  # pragma: no cover
        raise FileNotFoundError("duckiebot_params.yaml 을 찾을 수 없습니다 (DUCKIE_PARAMS 환경변수 지정)") from exc


def load_params(path: str | None = None) -> dict:
    with open(path or params_path(), encoding="utf-8") as f:
        return yaml.safe_load(f)


@dataclass(frozen=True)
class CameraModel:
    """핀홀 카메라 + 장착 자세. 지면(z=0) 평면과의 기하 관계를 계산한다.

    로봇 좌표: base_link(바퀴축 중심) 를 지면으로 내린 점이 원점, x 전방, y 왼쪽, z 위.
    """

    x: float  # 광학 중심 x [m] (바퀴축 기준)
    h: float  # 광학 중심 높이 [m] (지면 기준)
    pitch: float  # 아래로 기울인 각 [rad]
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @staticmethod
    def from_params(p: dict) -> "CameraModel":
        c = p["camera"]
        w, hgt = int(c["width"]), int(c["height"])
        fx = (w / 2.0) / math.tan(math.radians(c["hfov_deg"]) / 2.0)
        return CameraModel(
            x=float(c["x"]), h=float(c["z"]), pitch=math.radians(c["pitch_deg"]),
            width=w, height=hgt, fx=fx, fy=fx, cx=w / 2.0, cy=hgt / 2.0,
        )

    # --- 영상 행(row) -> 지면 거리 -------------------------------------------------
    def row_to_ground_distance(self, v: float) -> float:
        """영상 행 v [px] 의 광선이 지면과 만나는 점까지의 수평 거리(카메라 바로 아래 점 기준) [m].
        광선이 지평선 위를 향하면 inf."""
        ang = self.pitch + math.atan2(v - self.cy, self.fy)  # 수평 아래쪽 각
        if ang <= 1e-6:
            return float("inf")
        return self.h / math.tan(ang)

    def ground_distance_to_row(self, d: float) -> float:
        """카메라 바로 아래 점에서 전방 d [m] 지면 점이 찍히는 영상 행 [px]."""
        ang = math.atan2(self.h, d)
        return self.cy + self.fy * math.tan(ang - self.pitch)

    # --- 픽셀 <-> 로봇 좌표 지면 점 ------------------------------------------------
    def pixel_to_ground(self, u: float, v: float) -> tuple[float, float] | None:
        """픽셀 (u, v) -> 지면 점 (X, Y) [m] (로봇 좌표, 바퀴축 기준). 지평선 위면 None."""
        xn = (u - self.cx) / self.fx
        yn = (v - self.cy) / self.fy
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        denom = yn * c + s
        if denom <= 1e-9:
            return None
        t = self.h / denom
        return self.x + t * (c - yn * s), -t * xn

    def ground_to_pixel(self, X: float, Y: float) -> tuple[float, float] | None:
        """지면 점 (X, Y) [m] (로봇 좌표) -> 픽셀 (u, v). 카메라 뒤쪽이면 None."""
        dx, dy, dz = X - self.x, Y, -self.h
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        zc = dx * c - dz * s  # 광축(전방) 성분
        if zc <= 1e-6:
            return None
        xc = -dy  # 영상 오른쪽 = 로봇 -y
        yc = -(dx * s + dz * c)  # 영상 아래쪽
        return self.cx + self.fx * xc / zc, self.cy + self.fy * yc / zc


@dataclass(frozen=True)
class DriveModel:
    """차동구동 기구학: (v, w) <-> (wL, wR)."""

    r: float  # 바퀴 반경 [m]
    L: float  # 윤거 [m]
    wheel_max: float  # 바퀴 최대 각속도 [rad/s]

    @staticmethod
    def from_params(p: dict) -> "DriveModel":
        w = p["wheel"]
        return DriveModel(r=float(w["radius"]), L=float(w["separation"]), wheel_max=float(w["max_speed"]))

    def twist_to_wheels(self, v: float, w: float) -> tuple[float, float]:
        """v [m/s], w [rad/s] -> (wL, wR) [rad/s].  wL = (v - L w / 2) / r, wR = (v + L w / 2) / r.
        한쪽이 한계를 넘으면 두 바퀴를 같은 비율로 줄여 회전 반경(곡률)을 유지한다."""
        wl = (v - self.L * w / 2.0) / self.r
        wr = (v + self.L * w / 2.0) / self.r
        m = max(abs(wl), abs(wr))
        if m > self.wheel_max:
            k = self.wheel_max / m
            wl, wr = wl * k, wr * k
        return wl, wr

    def wheels_to_twist(self, wl: float, wr: float) -> tuple[float, float]:
        """(wL, wR) [rad/s] -> v [m/s], w [rad/s]."""
        return self.r * (wl + wr) / 2.0, self.r * (wr - wl) / self.L
