#!/usr/bin/env bash
# R2 시험 1회 실행: 로봇을 출발 조건 자세로 되돌리고 라인 추종을 다시 시작한다.
#   사용: run_test.sh A-02      (ID 는 track.yaml start_conditions)
# 결과(정지 오차, 라인 이탈 등)는 dock_evaluator 가 ~/duckie_tests/partA_results.csv 에 한 줄 추가.
set -eu
ID=${1:-A-01}
ros2 service call /duckie/line_follower/stop std_srvs/srv/Trigger "{}" >/dev/null
ros2 topic pub --once /sim/reset std_msgs/msg/String "{data: $ID}" >/dev/null
sleep 2
ros2 service call /duckie_led_control duckie_interfaces/srv/SetLED "{color: 'off'}" >/dev/null
ros2 service call /duckie/line_follower/start std_srvs/srv/Trigger "{}"
echo "시험 $ID 시작 — 상태: ros2 topic echo /duckie/line_follower/state"
