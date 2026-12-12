#!/bin/bash
# Isaac Sim 5.1 (팀 공통 환경) 을 Docker 로 실행해 이 저장소의 isaac/*.py 를 돌린다.
# 로컬에 Isaac Sim 5.1 이 설치돼 있으면 이 스크립트 없이 README 4·5절대로 python.sh 를 직접 쓰면 된다.
#
#   사용: tools/isaac51_docker.sh <isaac 스크립트> [인자...]
#     tools/isaac51_docker.sh isaac/run_sim.py --cond A-01            # GUI
#     tools/isaac51_docker.sh isaac/run_sim.py --headless --cond A-01
#     tools/isaac51_docker.sh isaac/run_sim.py --selftest
#     tools/isaac51_docker.sh isaac/build_scene.py
#
# 준비: docker 그룹 (아니면 sudo), NVIDIA Container Toolkit, `docker pull nvcr.io/nvidia/isaac-sim:5.1.0`
# ROS 2: 컨테이너 안 Isaac Sim 내장 ROS 2 라이브러리(ROS_DISTRO, 기본 jazzy = 팀 공통 환경)를 쓴다. 호스트 ROS 설치와 무관.
#        호스트의 ROS_DOMAIN_ID 를 그대로 넘긴다 (호스트 ros2 명령과 같은 값이어야 통신됨).
set -e
IMAGE=${ISAAC_IMAGE:-nvcr.io/nvidia/isaac-sim:5.1.0}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
CACHE=${ISAAC_DOCKER_CACHE:-$HOME/docker/isaac-sim-5.1}
DISTRO=${ISAAC_ROS_DISTRO:-jazzy}
[ $# -ge 1 ] || { sed -n 2,9p "$0"; exit 1; }
mkdir -p "$CACHE"/{cache,computecache,logs,config,data,pkg,kitdata,kitcache}
[ -n "$DISPLAY" ] && xhost +local:root > /dev/null 2>&1 || true
TTY=""; [ -t 0 ] && TTY="-it"
# 5.1 이미지는 root 가 아니라 isaac-sim(uid 1234) 사용자로 돈다. 호스트 사용자 uid 로 실행해야
# 저장소에 쓰는 생성물(isaac/assets/*.usda, 시험 결과)이 내 소유로 남는다. /isaac-sim 은 isaac-sim 그룹 읽기 권한.
exec docker run --rm $TTY --name duckie-isaac51 --gpus all \
  --user "$(id -u):$(id -g)" --group-add 1234 -e HOME=/isaac-sim \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e DISPLAY -e PYTHONUNBUFFERED=1 \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} -e ROS_DISTRO=$DISTRO -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.bridge/$DISTRO/lib \
  -e ROS_HOME=/isaac-sim/.cache/ros \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/duckie/tools/fastdds_udp_only.xml \
  --network=host --ipc=host \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v "$HOME/.Xauthority:/isaac-sim/.Xauthority:ro" \
  -v "$ROOT:/workspace/duckie" -w /workspace/duckie \
  -v "$CACHE/cache:/isaac-sim/.cache:rw" \
  -v "$CACHE/computecache:/isaac-sim/.nv/ComputeCache:rw" \
  -v "$CACHE/logs:/isaac-sim/.nvidia-omniverse/logs:rw" \
  -v "$CACHE/config:/isaac-sim/.nvidia-omniverse/config:rw" \
  -v "$CACHE/data:/isaac-sim/.local/share/ov/data:rw" \
  -v "$CACHE/pkg:/isaac-sim/.local/share/ov/pkg:rw" \
  -v "$CACHE/kitdata:/isaac-sim/kit/data:rw" \
  -v "$CACHE/kitcache:/isaac-sim/kit/cache:rw" \
  --entrypoint /isaac-sim/python.sh \
  "$IMAGE" "$@"
