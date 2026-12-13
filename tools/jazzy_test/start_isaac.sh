#!/bin/bash
export OUT_ROOT=${OUT_ROOT:-$HOME/duckie_jazzy_out}; mkdir -p $OUT_ROOT/results $OUT_ROOT/duckie_tests
# 사용: start_isaac.sh A-01 I-01   (Isaac 통합 장면 + 녹화용 카메라 레이어, ROS 2 Jazzy 브리지)
D=$(cd "$(dirname "$0")" && pwd); mkdir -p $OUT_ROOT/results/isaac_logs
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-37} exec $D/isaac51_jazzy.sh isaac/run_sim.py --scene isaac/assets/mission_scene.usda \
  --cond $1 --chase-cam --extra-usd /extra/rec_cams.usda > $OUT_ROOT/results/isaac_logs/${2}_isaac.log 2>&1
