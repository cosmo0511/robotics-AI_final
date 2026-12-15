#!/bin/bash
export OUT_ROOT=${OUT_ROOT:-$HOME/duckie_jazzy_out}; mkdir -p $OUT_ROOT/results $OUT_ROOT/duckie_tests
# 시험 1회 (Isaac 이 이미 해당 조건으로 떠 있어야 함): 녹화 노드 시작 -> mission_test.sh -> 녹화 종료
# 사용: run_trial.sh I-01 A-01
ID=$1; COND=$2
D=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-37}
mkdir -p $OUT_ROOT/results/$ID
NAME=duckie-rec-$ID $D/ros_jazzy.sh "exec python3 -u /jz/recorder.py --test-id $ID --cond $COND --out /out/$ID" > $OUT_ROOT/results/$ID/recorder.log 2>&1 &
REC=$!
sleep 5
$D/ros_jazzy.sh "ros2 run mission_control mission_test.sh $ID" 2>&1 | tee $OUT_ROOT/results/$ID/mission_test.out
sleep 6   # DONE 뒤 큐브가 그대로 있는 장면을 조금 더
docker stop -t 15 duckie-rec-$ID >/dev/null 2>&1
wait $REC
ls -la $OUT_ROOT/results/$ID
