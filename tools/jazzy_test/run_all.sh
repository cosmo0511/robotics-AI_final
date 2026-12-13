#!/bin/bash
export OUT_ROOT=${OUT_ROOT:-$HOME/duckie_jazzy_out}; mkdir -p $OUT_ROOT/results $OUT_ROOT/duckie_tests
# 시험마다 Isaac 을 새로 띄워(큐브 처음 자리) 녹화하며 실행
D=$(cd "$(dirname "$0")" && pwd)
for pair in "$@"; do
  ID=${pair%:*}; COND=${pair#*:}
  echo "=== $ID ($COND) $(date +%T)"
  docker stop -t 10 duckie-isaac51-jazzy >/dev/null 2>&1; sleep 3
  LOG=$OUT_ROOT/results/isaac_logs/${ID}_isaac.log; rm -f $LOG
  $D/start_isaac.sh $COND $ID &
  t0=$(date +%s)
  until grep -q "물리 dt" $LOG 2>/dev/null; do
    sleep 3; [ $(( $(date +%s) - t0 )) -gt 600 ] && { echo "Isaac 시작 실패 $ID"; continue 2; }
  done
  sleep 15
  $D/run_trial.sh $ID $COND 2>&1 | grep -v "^-\|^total\|^d"
done
docker stop -t 10 duckie-isaac51-jazzy >/dev/null 2>&1
echo "=== all done $(date +%T)"
