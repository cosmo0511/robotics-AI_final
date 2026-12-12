"""mission_core 상태 기계 시험 (ROS 없이: python3 -m pytest ros2_ws/src/mission_control/test)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from mission_control.mission_core import Action, MissionCore, MissionParams  # noqa: E402


def kinds(actions):
    return [(a.kind, a.arg) for a in actions if a.kind != "log"]


def ready_core(**kw):
    c = MissionCore(p=MissionParams(**kw))
    c.on_follower_state("IDLE", 0.0)
    c.on_arm_state("IDLE", 0.0)
    c.on_ready(True, 0.0)
    out = c.tick(1.0)
    assert c.state == "DRIVING"
    assert kinds(out) == [("led", "off"), ("arm_mode", "waypoint"), ("arm_reset", ""), ("follower", "start")]
    return c


def drive_to_arrival(c, t=20.0):
    for s in ("WAIT_LINE", "FOLLOW", "APPROACH", "ARRIVED"):
        c.on_follower_state(s, t)
    return c.on_arrived(True, t + 0.5)


def test_waits_until_ready_and_start_delay():
    c = MissionCore(p=MissionParams(start_delay=1.0))
    c.tick(5.0)
    assert c.state == "WAIT_READY"
    c.on_ready(True, 5.0)
    assert c.tick(5.5) == [] and c.state == "WAIT_READY"
    c.on_ready(False, 5.6)            # 준비가 깨지면 다시 기다림
    c.on_ready(True, 6.0)
    c.tick(6.9)
    assert c.state == "WAIT_READY"
    c.tick(7.0)
    assert c.state == "DRIVING"


def test_full_mission_led_order():
    c = ready_core()
    out = drive_to_arrival(c)
    assert c.state == "LOADING"
    assert kinds(out) == [("led", "green"), ("load_start", "")]
    c.on_arm_state("RUNNING", 21.0)
    c.on_arm_state("DONE", 40.0)
    out = c.on_loaded(40.0)
    assert c.state == "DONE"
    assert kinds(out) == [("led", "blue")]


def test_blue_never_before_loaded():
    c = ready_core()
    drive_to_arrival(c)
    c.on_arm_state("RUNNING", 20.6)
    c.on_arm_state("DONE", 20.7)       # loaded 신호 없이 SO-101 만 DONE
    for t in (21, 22, 23):
        assert ("led", "blue") not in kinds(c.tick(float(t)))
    assert c.state == "LOADING"


def test_duplicate_and_out_of_state_signals_ignored():
    c = ready_core()
    assert kinds(c.on_loaded(5.0)) == []                 # 주행 중 loaded -> 무시
    assert c.state == "DRIVING"
    c.on_follower_state("FOLLOW", 6.0)
    assert kinds(c.on_arrived(True, 6.0)) == []          # line_follower 가 ARRIVED 아님 -> 무시
    drive_to_arrival(c)
    assert kinds(c.on_arrived(True, 21.0)) == []         # 두 번째 arrived -> 무시 (load_start 1번만)
    assert kinds(c.on_loaded(21.5)) == []                # SO-101 이 RUNNING 전 loaded (이전 미션 신호) -> 무시
    assert c.state == "LOADING"
    c.on_arm_state("RUNNING", 22.0)
    c.on_loaded(41.0)
    assert c.state == "DONE"
    assert kinds(c.on_loaded(42.0)) == [] and kinds(c.on_arrived(True, 42.0)) == []
    assert c.state == "DONE"


def test_load_start_retry_then_stop():
    c = ready_core(load_retry_period=2.0, load_max_tries=3)
    drive_to_arrival(c, 10.0)       # load_start 1 (t=10.5)
    assert kinds(c.tick(12.5)) == [("load_start", "")]
    assert kinds(c.tick(14.5)) == [("load_start", "")]
    out = c.tick(16.5)
    assert c.state == "STOP" and c.reason == "arm_no_response"
    assert ("led", "red") in kinds(out) and ("arm_mode", "hold") in kinds(out)


def test_retry_stops_once_arm_runs():
    c = ready_core()
    drive_to_arrival(c, 10.0)
    c.on_arm_state("RUNNING", 11.0)
    assert kinds(c.tick(13.0)) == []


def test_line_search_timeout_stops():
    c = ready_core()
    c.on_follower_state("SEARCH", 5.0)
    out = c.on_follower_state("FAILED", 15.0)
    assert c.state == "STOP" and c.reason == "line_search_timeout"
    assert ("led", "red") in kinds(out)


def test_drive_timeout_stops_follower():
    c = ready_core(drive_timeout=30.0)
    out = c.tick(31.5)
    assert c.state == "STOP" and c.reason == "drive_timeout"
    assert ("follower", "stop") in kinds(out)


def test_arm_abort_and_load_timeout():
    c = ready_core()
    drive_to_arrival(c, 10.0)
    c.on_arm_state("RUNNING", 11.0)
    c.on_arm_state("IDLE", 12.0)       # 모드 전환 등으로 경로점 중단
    assert c.state == "STOP" and c.reason == "arm_aborted"

    c = ready_core(load_timeout=30.0)
    drive_to_arrival(c, 10.0)
    c.on_arm_state("RUNNING", 11.0)
    c.tick(41.0)
    assert c.state == "STOP" and c.reason == "load_timeout"


def test_loaded_signal_missing():
    c = ready_core(loaded_grace=3.0)
    drive_to_arrival(c, 10.0)
    c.on_arm_state("RUNNING", 11.0)
    c.on_arm_state("DONE", 30.0)
    c.tick(32.0)
    assert c.state == "LOADING"
    c.tick(33.5)
    assert c.state == "STOP" and c.reason == "loaded_signal_missing"


def test_restart_only_from_done_or_stop():
    c = ready_core()
    ok, _, _ = c.on_restart(3.0)
    assert not ok and c.state == "DRIVING"
    c.on_follower_state("FAILED", 4.0)
    ok, _, out = c.on_restart(5.0)
    assert ok and c.state == "DRIVING" and ("follower", "start") in kinds(out)
    assert c.reason == ""


def test_no_auto_start():
    c = MissionCore(auto_start=False)
    c.on_ready(True, 0.0)
    c.tick(10.0)
    assert c.state == "WAIT_READY"


def test_action_type():
    assert Action("led", "red") == Action("led", "red")
