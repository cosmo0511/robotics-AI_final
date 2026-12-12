"""통합 미션 상태 기계 (ROS 비의존: 노드와 단위 시험이 같은 코드를 쓴다).

상태 (README 8.2절 상태 전이 다이어그램)
  WAIT_READY  구성 요소(라인 추종·LED 서비스·SO-101) 준비 대기
  DRIVING     Duckiebot 주행. 세부 상태는 line_follower 상태(WAIT_LINE/FOLLOW/APPROACH/SEARCH)를 그대로 기록
  LOADING     /mission/arrived 를 받아 LED green, /mission/load_start 발행 → SO-101 경로점 적재 중
  DONE        /mission/loaded 를 받아 LED blue. 미션 끝
  STOP        실패: 원인 기록, LED red, /mission/restart 대기

신호 처리 규칙 (미션 1회에 한 번만 처리, 상태와 맞지 않는 신호는 무시)
  /mission/arrived True : DRIVING 이고 line_follower 상태가 ARRIVED 일 때만. 처리 후 DRIVING 을 떠나므로 두 번째 신호는 무시
  /mission/loaded       : LOADING 이고 이번 미션에서 SO-101 이 RUNNING 이었던 것을 본 뒤에만 (이전 미션의 늦은 신호 방지)
  restart               : DONE / STOP 에서만
라인 놓침은 line_follower 가 스스로 제자리 회전으로 다시 찾는다(SEARCH). 그 재탐색 시간이 초과되면(FAILED) STOP.

입력은 메서드 호출, 출력은 Action 목록. 시간 t 는 시뮬레이션 시간 [s].
"""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Action:
    kind: str          # led | follower | arm_mode | arm_reset | load_start | log
    arg: str = ""


@dataclass
class MissionParams:
    start_delay: float = 1.0        # 준비 확인 후 출발까지 [s]
    drive_timeout: float = 120.0    # 출발 → 도착 제한 [s]
    load_timeout: float = 60.0      # 적재 시작 → 적재 완료 제한 [s] (경로점 전체 19.5 s)
    load_retry_period: float = 2.0  # load_start 를 보냈는데 SO-101 이 RUNNING 이 안 되면 다시 보냄 [s]
    load_max_tries: int = 3
    loaded_grace: float = 3.0       # SO-101 이 DONE 인데 /mission/loaded 가 이 시간 안에 안 오면 STOP [s]


@dataclass
class MissionCore:
    p: MissionParams = field(default_factory=MissionParams)
    state: str = "WAIT_READY"
    reason: str = ""
    follower_state: str = ""
    arm_state: str = ""
    t_state: float = 0.0
    ready_t: float | None = None
    load_tries: int = 0
    last_load_t: float = 0.0
    arm_seen_running: bool = False
    arm_done_t: float | None = None
    auto_start: bool = True

    # ------------------------------------------------------------------ 내부
    def _go(self, state: str, t: float, out: list, detail: str = "") -> None:
        self.state, self.t_state = state, t
        out.append(Action("log", f"{state}{(': ' + detail) if detail else ''}"))

    def _stop(self, reason: str, t: float, out: list) -> None:
        if self.state == "DRIVING":
            out.append(Action("follower", "stop"))
        if self.state == "LOADING":
            out.append(Action("arm_mode", "hold"))   # 경로점 실행 중단 (waypoint 가 아닌 모드 → 명령 멈춤)
        self.reason = reason
        self._go("STOP", t, out, reason)
        out.append(Action("led", "red"))

    def _start_drive(self, t: float, out: list) -> None:
        self.reason = ""
        self.arm_seen_running = False
        self.arm_done_t = None
        self.load_tries = 0
        out += [Action("led", "off"), Action("arm_mode", "waypoint"), Action("arm_reset"),
                Action("follower", "start")]
        self._go("DRIVING", t, out)

    # ------------------------------------------------------------------ 입력
    def on_ready(self, ready: bool, t: float) -> list:
        """노드가 주기적으로 구성 요소 준비 여부를 알려 준다."""
        out: list = []
        if self.state == "WAIT_READY":
            if not ready:
                self.ready_t = None
            elif self.ready_t is None:
                self.ready_t = t
        return out

    def on_follower_state(self, s: str, t: float) -> list:
        out: list = []
        if s == self.follower_state:
            return out
        self.follower_state = s
        if self.state == "DRIVING":
            out.append(Action("log", f"DRIVING/{s}"))
            if s == "FAILED":
                self._stop("line_search_timeout", t, out)
        return out

    def on_follower_start_result(self, ok: bool, msg: str, t: float) -> list:
        out: list = []
        if self.state == "DRIVING" and not ok:
            self._stop(f"follower_start_failed ({msg})", t, out)
        return out

    def on_arrived(self, value: bool, t: float) -> list:
        out: list = []
        if not value:
            return out
        if self.state != "DRIVING":
            out.append(Action("log", f"ignored /mission/arrived in {self.state}"))
            return out
        if self.follower_state != "ARRIVED":
            out.append(Action("log", f"ignored /mission/arrived (line_follower state {self.follower_state})"))
            return out
        out.append(Action("led", "green"))
        self._go("LOADING", t, out, "arrived")
        self.load_tries = 1
        self.last_load_t = t
        out.append(Action("load_start"))
        return out

    def on_arm_state(self, s: str, t: float) -> list:
        out: list = []
        if s == self.arm_state:
            return out
        prev, self.arm_state = self.arm_state, s
        if self.state != "LOADING":
            return out
        out.append(Action("log", f"LOADING/arm {s}"))
        if s == "RUNNING":
            self.arm_seen_running = True
        elif s == "DONE" and self.arm_seen_running:
            self.arm_done_t = t
        elif s == "IDLE" and prev == "RUNNING":
            self._stop("arm_aborted", t, out)
        return out

    def on_loaded(self, t: float) -> list:
        out: list = []
        if self.state != "LOADING":
            out.append(Action("log", f"ignored /mission/loaded in {self.state}"))
            return out
        if not self.arm_seen_running:
            out.append(Action("log", "ignored /mission/loaded (SO-101 did not run in this mission)"))
            return out
        out.append(Action("led", "blue"))
        self._go("DONE", t, out, "loaded")
        return out

    def on_restart(self, t: float) -> tuple[bool, str, list]:
        out: list = []
        if self.state not in ("DONE", "STOP"):
            return False, f"restart only in DONE/STOP (now {self.state})", out
        self._start_drive(t, out)
        return True, "restarted", out

    def on_abort(self, t: float) -> tuple[bool, str, list]:
        out: list = []
        if self.state in ("DONE", "STOP"):
            return False, f"already {self.state}", out
        self._stop("aborted_by_user", t, out)
        return True, "stopped", out

    def tick(self, t: float) -> list:
        out: list = []
        if self.state == "WAIT_READY":
            if self.auto_start and self.ready_t is not None and t - self.ready_t >= self.p.start_delay:
                self._start_drive(t, out)
        elif self.state == "DRIVING":
            if t - self.t_state > self.p.drive_timeout:
                self._stop("drive_timeout", t, out)
        elif self.state == "LOADING":
            if t - self.t_state > self.p.load_timeout:
                self._stop("load_timeout", t, out)
            elif not self.arm_seen_running and t - self.last_load_t >= self.p.load_retry_period:
                if self.load_tries >= self.p.load_max_tries:
                    self._stop("arm_no_response", t, out)
                else:   # SO-101 노드는 RUNNING/DONE 에서 load_start 를 무시하므로 다시 보내도 안전
                    self.load_tries += 1
                    self.last_load_t = t
                    out.append(Action("log", f"load_start retry {self.load_tries}"))
                    out.append(Action("load_start"))
            elif self.arm_done_t is not None and t - self.arm_done_t > self.p.loaded_grace:
                self._stop("loaded_signal_missing", t, out)
        return out
