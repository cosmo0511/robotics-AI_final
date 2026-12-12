#!/usr/bin/env bash
# 통합 미션 시험 1회 (R6, README 9.4절). Isaac Sim 은 먼저 같은 출발 조건으로 띄워 둔다 (T1):
#   $ISAAC_PY isaac/run_sim.py --scene isaac/assets/mission_scene.usda --cond <A-0x>
# 사용: ros2 run mission_control mission_test.sh I-01
#   -> mission.launch.py 를 실행하고, mission_evaluator 가 결과 한 줄을 쓰면 (또는 제한 시간이 지나면) 끝낸다.
#   전체 실행 로그: ~/duckie_tests/logs/<ID>_<시각>.log  /  결과: ~/duckie_tests/mission_results.csv
#   상태·신호 기록: ~/duckie_tests/mission_log.csv
set -u
ID=${1:-I-01}
case "$ID" in
  I-01) COND=A-01 ;;   # 라인 시작점, 정렬
  I-02) COND=A-02 ;;   # 왼쪽 1 cm, +10°
  I-03) COND=A-05 ;;   # 라인이 화면 밖 -> 제자리 회전 재탐색 후 주행
  I-04) COND=A-04 ;;   # 곡선 중간 출발 (추가)
  *) echo "알 수 없는 시험 ID: $ID (I-01..I-04)"; exit 1 ;;
esac
LIMIT=${MISSION_TEST_LIMIT:-300}   # 벽시계 제한 [s]
OUT=~/duckie_tests
mkdir -p "$OUT/logs"
LOG="$OUT/logs/${ID}_$(date +%Y%m%d_%H%M%S).log"
RES="$OUT/mission_results.csv"
rows() { if [ -f "$RES" ]; then wc -l < "$RES"; else echo 0; fi; }
n0=$(rows)

# 이전 실행에서 남은 노드가 있으면 신호가 두 번 오가므로 시작하지 않는다
left=$(timeout 15 ros2 node list --no-daemon --spin-time 2 2>/dev/null | grep -E "^/(mission_manager|mission_evaluator|so101_waypoint|line_follower|duckie_base)$")
if [ -n "$left" ]; then
  echo "이미 실행 중인 노드가 있음 (이전 launch 를 끄고 다시): $left"; exit 1
fi

cur=$(timeout 5 ros2 topic echo --once /sim/start_condition std_msgs/msg/String \
      --qos-durability transient_local --qos-reliability reliable 2>/dev/null | sed -n 's/^data: //p')
if [ -z "$cur" ]; then
  echo "경고: /sim/start_condition 이 없음 (Isaac Sim 이 켜져 있고 ▶ 상태인지 확인)"
elif [ "$cur" != "$COND" ]; then
  echo "경고: Isaac 출발 조건 $cur, 시험 $ID 는 $COND 이어야 함 (run_sim.py --cond $COND 로 다시 실행)"
fi

echo "시험 $ID (출발 조건 $COND) 시작, 로그 $LOG"
# 작업 제어를 켠다: 끄면 비대화형 셸의 백그라운드 작업(과 그 자식 노드)이 SIGINT 를 무시한 채 시작돼
# launch 를 꺼도 노드가 남는다. 켜면 Ctrl-C 와 같이 SIGINT 로 깨끗이 끝난다.
set -m
ros2 launch mission_control mission.launch.py test_id:="$ID" > "$LOG" 2>&1 &
PID=$!
t0=$(date +%s)
while [ "$(rows)" -le "$n0" ]; do
  if [ $(( $(date +%s) - t0 )) -ge "$LIMIT" ]; then echo "제한 시간 ${LIMIT}s 초과"; break; fi
  if ! kill -0 $PID 2>/dev/null; then echo "launch 가 먼저 끝남 (로그 확인)"; break; fi
  sleep 1
done
kill -INT $PID 2>/dev/null                       # Ctrl-C 와 같음: launch 가 자식 노드를 정리하고 끝남
for _ in $(seq 30); do kill -0 $PID 2>/dev/null || break; sleep 0.5; done
kill -TERM -- -$PID 2>/dev/null; wait $PID 2>/dev/null   # 15 s 안에 안 끝나면 프로세스 그룹째 종료
[ "$(rows)" -gt "$n0" ] && { head -1 "$RES"; tail -1 "$RES"; }
grep -E "mission_manager\]" "$LOG" | sed 's/\x1b\[[0-9;]*m//g' | sed -n 's/.*\[mission_manager\]: //p' | tail -25
