"""라인 추종 반응형 제어 + 상태 기계 (ROS 비의존: 노드와 오프라인 시험이 같은 코드를 사용).

상태
  WAIT_LINE : 시작 직후. 라인이 보이면 FOLLOW, 안 보이면 SEARCH
  FOLLOW    : 라인 중심을 화면 가운데로 맞추며 주행  (w = -Kp*e - Kd*de/dt)
  APPROACH  : 빨간 정지선 검출 -> 감속하며 계속 추종
  SEARCH    : 라인 놓침 -> 전진하지 않고 제자리 회전으로 재탐색 (마지막으로 본 쪽으로)
  ARRIVED   : 정지선이 정지 기준 행(stop_row)에 도달 -> 정지 (재시작 명령 전까지 움직이지 않음)
  FAILED    : 재탐색 시간 초과 -> 정지 (실패 원인 기록, 재시작 대기)
  IDLE      : 정지 명령을 받은 상태
규칙: 라인이 검출되지 않으면 어떤 상태에서도 전진(v > 0)하지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass

from .line_detector import Detection


@dataclass
class ControlParams:
    v_max: float = 0.12            # 직선 주행 속도 [m/s]
    v_min: float = 0.04            # 큰 오차·곡선에서 최소 속도 [m/s]
    v_approach: float = 0.045      # 정지선 근처 속도 [m/s]
    k_slow: float = 1.0            # |e| 에 따른 감속 비율: v = v_max * (1 - k_slow*|e|)
    kp: float = 2.2                # 조향 비례 이득 [rad/s / 정규화 오차]
    kd: float = 0.10               # 조향 미분 이득 [rad/s / (정규화 오차/s)]
    w_max: float = 2.0             # 조향 각속도 제한 [rad/s]
    stop_row: float = 170.0        # 정지 기준: 정지선 평균 행이 이 값 이상이면 정지 [px]
    red_confirm_frames: int = 2    # 정지선 연속 검출 프레임 수 (잡음 제거)
    lost_frames: int = 3           # 라인 미검출 연속 프레임 수 -> SEARCH
    search_w: float = 0.9          # 재탐색 제자리 회전 속도 [rad/s]
    search_default_dir: int = -1   # 마지막 방향 정보가 없을 때 회전 방향 (+1 왼쪽, -1 오른쪽)
    search_timeout: float = 10.0   # 재탐색 시간 초과 [s] (0.9 rad/s 로 약 1.4 바퀴)


@dataclass
class ControlOutput:
    v: float
    w: float
    state: str
    event: str | None = None       # 'arrived' | 'failed' | 'lost' | 'found' | None


class LineFollowerCore:
    def __init__(self, params: ControlParams | None = None):
        self.p = params or ControlParams()
        self.reset()

    def reset(self) -> None:
        self.state = "WAIT_LINE"
        self._prev_e: float | None = None
        self._prev_t: float | None = None
        self._last_e_sign = 0
        self._lost_count = 0
        self._red_count = 0
        self._search_start: float | None = None
        self.lost_events = 0
        self.fail_reason = ""

    def stop(self) -> None:
        self.state = "IDLE"

    def step(self, det: Detection, t: float) -> ControlOutput:
        p = self.p
        if self.state in ("ARRIVED", "FAILED", "IDLE"):
            return ControlOutput(0.0, 0.0, self.state)

        # ---------------- 정지선 ----------------
        self._red_count = self._red_count + 1 if det.red_found else 0
        red_ok = self._red_count >= p.red_confirm_frames
        if red_ok and det.red_row >= p.stop_row and self.state in ("FOLLOW", "APPROACH"):
            self.state = "ARRIVED"
            return ControlOutput(0.0, 0.0, self.state, "arrived")

        # ---------------- 라인 놓침 ----------------
        if not det.line_found:
            self._lost_count += 1
            self._prev_e = None
            if self.state != "SEARCH" and (self._lost_count >= p.lost_frames or self.state == "WAIT_LINE"):
                self.state = "SEARCH"
                self._search_start = t
                self.lost_events += 1
                ev = "lost"
            else:
                ev = None
            if self.state == "SEARCH":
                if t - (self._search_start or t) > p.search_timeout:
                    self.state = "FAILED"
                    self.fail_reason = "line search timeout"
                    return ControlOutput(0.0, 0.0, self.state, "failed")
                # 라인이 마지막으로 화면 왼쪽(e<0)에 있었으면 왼쪽(+w)으로 회전
                d = -self._last_e_sign if self._last_e_sign != 0 else p.search_default_dir
                return ControlOutput(0.0, d * p.search_w, self.state, ev)
            # 짧은 미검출(1~2 프레임): 전진하지 않고 정지해서 기다림
            return ControlOutput(0.0, 0.0, self.state, ev)

        # ---------------- 라인 보임: 추종 ----------------
        ev = None
        self._lost_count = 0
        if self.state in ("WAIT_LINE", "SEARCH"):
            ev = "found"
            self.state = "FOLLOW"
            self._search_start = None
        e = det.error
        de = 0.0
        if self._prev_e is not None and self._prev_t is not None and t > self._prev_t:
            de = (e - self._prev_e) / (t - self._prev_t)
        self._prev_e, self._prev_t = e, t
        if abs(e) > 0.05:
            self._last_e_sign = 1 if e > 0 else -1

        w = -p.kp * e - p.kd * de
        w = max(-p.w_max, min(p.w_max, w))
        v = p.v_max * max(0.0, 1.0 - p.k_slow * abs(e))
        v = max(p.v_min, v)
        if red_ok:
            self.state = "APPROACH"
            v = min(v, p.v_approach)
        elif self.state == "APPROACH" and not det.red_found:
            # 정지선이 잠깐 사라짐(가림 등) -> 감속 유지
            v = min(v, p.v_approach)
        return ControlOutput(v, w, self.state, ev)
