FROM ros:jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-cv-bridge \
    python3-opencv python3-scipy python3-pil python3-numpy python3-yaml \
    fonts-noto-cjk ffmpeg python3-colcon-common-extensions && rm -rf /var/lib/apt/lists/*
