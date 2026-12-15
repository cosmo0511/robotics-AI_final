#!/bin/bash
export OUT_ROOT=${OUT_ROOT:-$HOME/duckie_jazzy_out}; mkdir -p $OUT_ROOT/results $OUT_ROOT/duckie_tests
# Part A 시험 (README 9.1): Isaac partA 장면 + partA.launch.py, A-01~A-05 를 3회씩, 전체를 녹화
D=$(cd "$(dirname "$0")" && pwd); R=$OUT_ROOT/results/partA; mkdir -p $R $OUT_ROOT/results/logs/isaac
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-37}
docker stop -t 10 duckie-isaac51-jazzy >/dev/null 2>&1; sleep 2
LOG=$OUT_ROOT/results/logs/isaac/partA_isaac.log
$D/isaac51_jazzy.sh isaac/run_sim.py --cond A-01 --chase-cam --extra-usd /extra/rec_cams.usda > $LOG 2>&1 &
until grep -q "물리 dt" $LOG 2>/dev/null; do sleep 3; done; sleep 10
echo "Isaac ready $(date +%T)"
NAME=duckie-partA $D/ros_jazzy.sh "exec ros2 launch duckie_control partA.launch.py auto_start:=false" > $OUT_ROOT/results/logs/partA_launch.log 2>&1 &
sleep 12
NAME=duckie-rec-partA $D/ros_jazzy.sh "exec python3 -u /jz/recorder.py --parta --test-id partA --cond A-01 --out /out/partA" > /dev/null 2>&1 &
sleep 4
CSV=$OUT_ROOT/duckie_tests/partA_results.csv
$D/ros_jazzy.sh '
CSV=~/duckie_tests/partA_results.csv
for r in 1 2 3; do for id in A-01 A-02 A-03 A-04 A-05; do
  n=$(wc -l < $CSV 2>/dev/null || echo 0)
  ros2 run duckie_control run_test.sh $id > /dev/null
  t0=$(date +%s)
  until [ "$(wc -l < $CSV 2>/dev/null || echo 0)" -gt "$n" ]; do sleep 1; [ $(( $(date +%s) - t0 )) -gt 120 ] && { echo "$id run $r: 제한 시간 초과"; break; }; done
  echo "run $r $id: $(tail -1 $CSV | cut -d, -f1,5,6,7,8,9,10,11,12,13)"
  sleep 2
done; done'
sleep 3
docker stop -t 15 duckie-rec-partA >/dev/null 2>&1
docker stop -t 10 duckie-partA >/dev/null 2>&1
docker stop -t 10 duckie-isaac51-jazzy >/dev/null 2>&1
wait
echo "=== partA done $(date +%T)"
