#!/bin/bash
export OUT_ROOT=${OUT_ROOT:-$HOME/duckie_jazzy_out}; mkdir -p $OUT_ROOT/results $OUT_ROOT/duckie_tests
# Isaac Sim 5.1 (rospider/isaaclab:base + conda 볼륨) 에서 isaac/*.py 실행, ROS 2 브리지 = Jazzy
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
xhost +local:root >/dev/null 2>&1 || true
exec docker run --rm --name duckie-isaac51-jazzy --gpus all --network host --ipc host \
  --shm-size 8g -e DISPLAY=${DISPLAY:-:0} -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e PYTHONUNBUFFERED=1 \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e LD_LIBRARY_PATH=/opt/conda/envs/isaac_lab/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/duckie/tools/fastdds_udp_only.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v $ROOT:/workspace/duckie -v $(cd "$(dirname "$0")" && pwd)/usd:/extra:ro -w /workspace/duckie \
  -v isaaclab_isaac-conda:/opt/conda \
  -v isaaclab_isaac-cache-ov:/root/.cache/ov -v isaaclab_isaac-cache-glcache:/root/.cache/nvidia/GLCache \
  -v isaaclab_isaac-cache-computecache:/root/.nv/ComputeCache -v isaaclab_isaac-logs:/root/.nvidia-omniverse/logs \
  -v isaaclab_isaac-data:/root/.local/share/ov/data \
  --entrypoint /opt/conda/envs/isaac_lab/bin/python rospider/isaaclab:base "$@"
