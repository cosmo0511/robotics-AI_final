#!/bin/bash
export OUT_ROOT=${OUT_ROOT:-$HOME/duckie_jazzy_out}; mkdir -p $OUT_ROOT/results $OUT_ROOT/duckie_tests
# Ubuntu 24.04 + ROS 2 Jazzy 컨테이너에서 명령 실행 (ros2_ws 소스됨)
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$OUT_ROOT/duckie_tests
mkdir -p $OUT
exec docker run --rm ${NAME:+--name $NAME} --network host --ipc host --user $(id -u):$(id -g) -e HOME=/home/u \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/ws/tools/fastdds_udp_only.xml -e ROS_LOG_DIR=/tmp/roslog \
  -v $ROOT:/ws -v $(cd "$(dirname "$0")" && pwd)/py:/jz -v $OUT_ROOT/results:/out -v $OUT:/home/u/duckie_tests -v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY=${DISPLAY:-:0} -w /ws \
  duckie-jazzy:24.04 bash -c "mkdir -p /home/u 2>/dev/null; source /opt/ros/jazzy/setup.bash && source /ws/ros2_ws/install/setup.bash && $*"
