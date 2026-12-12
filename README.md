# Duckiebot × SO-101 물류 미션 (Robotics & AI 기말 프로젝트)

Isaac Sim 안에서 직접 만든 Duckiebot이 카메라 영상만으로 검은 라인을 따라가 빨간 정지선에서 도킹하고, SO-101이 큐브를 적재함에 싣는 통합 미션.

저장소: https://github.com/cosmo0511/robotics-AI_final  
Part A 시연 영상: [docs/evidence/isaac_demo_A01.mp4](docs/evidence/isaac_demo_A01.mp4) (34초, 배속 없음). 팀 1분 시연 영상: _(링크 추가 예정)_

> 이 README는 **Part A (Duckiebot)** 부분을 채운 상태다. Part B-1, B-2, 통합 미션 절은 각 담당 팀원이 채운다.

---

## 1. 시스템 구성

| 항목 | 값 |
|---|---|
| OS | Ubuntu 22.04 (ROS 2 Humble) 또는 24.04 (ROS 2 Jazzy) |
| ROS 2 | Humble (`/opt/ros/humble`) 또는 Jazzy (`/opt/ros/jazzy`). 아래 명령의 `humble` 을 자기 배포판으로 바꿔 쓴다 |
| Isaac Sim | **5.1.0 (팀 공통 환경)**. 설치 위치 예: `~/isaacsim` (아래 `ISAAC_PY=~/isaacsim/python.sh`). 처음 개발은 6.2 에서 했고, 6.x 용 코드 경로도 남겨 둠 |
| Python | ROS 노드: 시스템 python3 (Humble 3.10 / Jazzy 3.12) / Isaac 스크립트: Isaac `python.sh` (5.1 은 3.11) |
| 개발 PC | RTX 4060 Laptop GPU (Isaac RTX 렌더링·카메라에는 NVIDIA 드라이버가 정상 로딩돼 있어야 함) |
| 실물 장비 | SO-101 leader (`/dev/ttyACM0`) / follower (`/dev/ttyACM1`), Jetson (LeRobot 0.7.0, Docker), 손목 카메라 1대 (OpenCV index 0, 640×480, 25 fps, 추가 카메라 없음). 학습은 Google Colab T4 GPU |

의존 패키지(ROS 노드): `rclpy`, `cv_bridge`, `python3-opencv`, `python3-numpy`, `python3-scipy`(오프라인 시험만), `xacro`, `robot_state_publisher`.
설치: `sudo apt install ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-cv-bridge python3-opencv python3-scipy` (`xacro` 가 없으면 `partA.launch.py` 가 `file not found: 'xacro'` 로 멈춘다).

## 2. 인터페이스 표

### 2.1 Part A 토픽·서비스

| 이름 | 종류 / 타입 | 발행자 (서버) | 구독자 (클라이언트) | 단위·의미 |
|---|---|---|---|---|
| `/duckie_led_control` | 서비스 `duckie_interfaces/srv/SetLED` | `duckie_base` | mission manager, `line_follower`, 사용자 | `color` = `red`/`green`/`blue`/`white`/`off` → `success`, `message`. 다른 값은 `success=false` |
| `/duckie/led_state` | `std_msgs/String` (latched) | `duckie_base` | Isaac `duckie_sim_bridge` | 현재 LED 색. Isaac이 LED 재질 색을 바꿈 |
| `/duckie/cmd_vel` | `geometry_msgs/Twist` | `line_follower`, 사용자 | `duckie_base` | 고수준: `linear.x` = v [m/s], `angular.z` = ω [rad/s] (**+ = 왼쪽 회전**) |
| `/duckie/wheel_left_cmd` | `std_msgs/Float64` | 사용자, 시험 도구 | `duckie_base` | 저수준: 왼쪽 바퀴 각속도 [rad/s] (+ = 전진 방향) |
| `/duckie/wheel_right_cmd` | `std_msgs/Float64` | 사용자, 시험 도구 | `duckie_base` | 저수준: 오른쪽 바퀴 각속도 [rad/s] |
| `/duckie/joint_command` | `sensor_msgs/JointState` | `duckie_base` (30 Hz) | Isaac OmniGraph → ArticulationController | `velocity` = [왼쪽, 오른쪽] 바퀴 각속도 [rad/s] |
| `/duckie/wheel_cmd_mode` | `std_msgs/String` (latched) | `duckie_base` | (확인용) | 현재 명령 출처 `cmd_vel` / `wheels` / `none` |
| `/duckie/joint_states` | `sensor_msgs/JointState` | Isaac `duckie_sim_bridge` (60 Hz) | `robot_state_publisher`, `r1_check` | 바퀴 각도 [rad], 각속도 [rad/s] (측정값) |
| `/duckie/camera/image_raw` | `sensor_msgs/Image` rgb8 320×240 | Isaac OmniGraph (ROS2CameraHelper) | `line_follower` | 전방 카메라 영상 (주행의 **유일한** 입력) |
| `/duckie/camera/camera_info` | `sensor_msgs/CameraInfo` | Isaac OmniGraph | (확인용) | fx = fy = 160 px, cx = 160, cy = 120 |
| `/clock` | `rosgraph_msgs/Clock` | Isaac OmniGraph | 모든 노드 (`use_sim_time: true`) | 시뮬레이션 시간 |
| `/mission/arrived` | `std_msgs/Bool` (latched) | `line_follower` | mission manager | `True` = 도킹 허용 범위에 정지 완료 (미션당 **1회**). 재시작하면 `False` |
| `/duckie/line_follower/state` | `std_msgs/String` (latched) | `line_follower` | `dock_evaluator`, 사용자 | `WAIT_LINE` `FOLLOW` `APPROACH` `SEARCH` `ARRIVED` `FAILED` `IDLE` |
| `/duckie/line_follower/start` · `stop` · `reset` | 서비스 `std_srvs/Trigger` | `line_follower` | mission manager, 시험 도구 | 출발 / 정지(IDLE) / 처음 상태로 재무장 |
| `/duckie/line_follower/detection` | `std_msgs/Float32MultiArray` | `line_follower` | (기록용) | `[e, line_area, red_row, red_area, v, ω]` |
| `/duckie/line_follower/debug_image` | `sensor_msgs/Image` | `line_follower` | rqt_image_view | ROI·검출 결과를 그린 영상 |
| `/duckie/ground_truth/pose` | `geometry_msgs/PoseStamped` | Isaac `duckie_sim_bridge` (30 Hz) | **`dock_evaluator`·`r1_check` 만** | 평가 전용 실제 위치. **주행에는 사용하지 않음** |
| `/sim/reset` | `std_msgs/String` | `run_test.sh` | Isaac `duckie_sim_bridge` | 시험 반복용: 로봇을 출발 조건(`A-01`…)으로 되돌림 (시험 도구 전용) |
| `/sim/start_condition` | `std_msgs/String` (latched) | Isaac `duckie_sim_bridge` | `dock_evaluator` | 현재 시험 ID |

### 2.2 미션 신호 표 (통합 미션)

| 신호 | 발행 | 구독 | 의미 |
|---|---|---|---|
| `/mission/arrived` | `line_follower` | mission manager | 도킹 정지 완료 |
| 적재 시작 명령 | mission manager | SO-101 팔 제어 노드 | `/mission/load_start` (std_msgs/Empty) |
| `/mission/loaded` | SO-101 팔 제어 노드 | mission manager | 적재 완료 |
| `/duckie_led_control` 호출 | mission manager | `duckie_base` | 도착 → `green`, 적재 완료 → `blue` |

### 2.3 신호 중복 수신·재실행 방지 (Part A)

- **`/mission/arrived` 는 한 번만 발행**: `line_follower` 가 `ARRIVED` 상태에 들어가 정지한 뒤 `arrive_settle_time`(0.5 s) 동안 정지를 유지하면 `True` 를 **1회** 발행하고 `arrived_sent` 플래그를 세운다. 이후 같은 미션에서는 다시 발행하지 않는다. latched QoS(`TRANSIENT_LOCAL`)라 mission manager가 늦게 켜져도 값을 받는다.
- **도착 후에는 움직이지 않음**: `ARRIVED`·`FAILED`·`IDLE` 상태에서는 영상이 계속 들어와도 명령이 항상 (0, 0) 이다. 다시 움직이려면 `/duckie/line_follower/reset` 또는 `start` 를 명시적으로 호출해야 한다. 이때 `/mission/arrived` 에 `False` 를 발행해 다음 미션의 `True` 와 구분한다.
- **상태와 맞지 않는 명령은 무시**: `start` 는 `IDLE`/`ARRIVED`/`FAILED` 에서만 받아들이고, 주행 중 `start` 는 `success=false` 로 거절한다.
- **LED**: `line_follower` 는 도착 시 `green` 을 1회 요청한다(`led_on_arrival`). `blue` 는 Part A 코드가 절대 요청하지 않고, mission manager가 `/mission/loaded` 를 받은 뒤에만 요청한다. 통합 미션에서 mission manager가 green도 직접 관리하면 `led_on_arrival:=false` 로 끈다. 같은 색을 다시 요청해도 결과가 같아서 무해하다.
- **명령 출처 중재·안전 정지** (`duckie_base`): 저수준과 고수준 명령 중 가장 최근에 받은 쪽을 쓴다. 0.5 s 동안 새 명령이 없으면 바퀴를 0으로 한다. 시뮬레이터가 다시 시작돼 시뮬레이션 시계가 뒤로 가면, 그 이전 명령은 오래된 것으로 보고 버린다.

## 3. 디렉터리 구조

```
robotics_final/
├── README.md
├── docs/
│   ├── partA_report.md              # 보고서 Part A 절 초안 (모델·물리·제어·영상처리·시험 기록)
│   ├── selftest_physics.json        # Isaac 물리 자체 시험 결과 (run_sim.py --selftest)
│   ├── offline_sil_traj.png         # 오프라인 SIL 궤적
│   └── evidence/                    # 증빙: R1 결과(r1_check_*.md), Isaac 시험 CSV, LED·카메라 화면, 시연 영상(isaac_demo_A01.mp4)
├── isaac/
│   ├── urdf_to_usd.py               # URDF -> Duckiebot USD 변환 (pxr, 직접 작성)
│   ├── build_scene.py               # 트랙(라인·정지선)·적재 구역·조명 장면 USD 생성
│   ├── run_sim.py                   # Isaac Sim 실행: ROS 2 bridge 그래프, LED, ground truth, 리셋, 자체 시험
│   ├── pxr_boot.py                  # Isaac Sim 5.1 에서 pxr import 준비 (urdf_to_usd·build_scene 공용)
│   └── assets/
│       ├── duckiebot.usda           # Duckiebot 로봇 (생성물)
│       └── partA_scene.usda         # Part A 장면 (생성물, duckiebot.usda 참조)
├── ros2_ws/src/
│   ├── duckie_description/          # URDF/xacro, 단일 파라미터 파일, RViz 확인 launch
│   │   ├── config/duckiebot_params.yaml   # 치수·질량·바퀴·카메라 값의 유일한 출처
│   │   └── urdf/duckiebot.urdf.xacro
│   ├── duckie_interfaces/           # srv/SetLED.srv
│   └── duckie_control/
│       ├── duckie_control/
│       │   ├── base_node.py         # duckie_base: LED 서비스 + 저수준/고수준 모터 제어
│       │   ├── line_detector.py     # HSV 이진화 + 연결요소 (검은 라인, 빨간 정지선)
│       │   ├── follower_core.py     # 조향 PD + 상태 기계 (ROS 비의존, 오프라인 시험과 공유)
│       │   ├── line_follower_node.py
│       │   ├── dock_evaluator_node.py   # 평가 전용: 정지 오차·라인 이탈 CSV 기록
│       │   ├── r1_check.py          # R1 자동 확인 시험
│       │   ├── params.py            # 카메라 투영 모델, 차동구동 변환
│       │   └── track.py             # 트랙 형상 (장면 생성·평가용)
│       ├── config/line_follower.yaml, track.yaml
│       ├── launch/partA.launch.py
│       └── scripts/run_test.sh      # 시험 1회 실행 (출발 조건 리셋 + 출발)
├── partB2/                          # Part B-2 실물 SO-101 ACT
│   └── B2_ACT_학습_Colab.ipynb      # Colab ACT 학습 노트북
└── tools/
    ├── isaac51_docker.sh            # Isaac Sim 5.1 Docker 로 isaac/*.py 실행 (4.0절)
    ├── fastdds_udp_only.xml         # 컨테이너↔호스트 ROS 2 통신용 FastDDS 설정 (UDP 만)
    ├── offline_sim.py               # GPU 없이 하는 SIL 시험 (합성 카메라 + 차동구동)
    └── fake_sim_node.py             # Isaac 대용 ROS 노드 (토픽 연결 시험용)
```

## 4. Isaac Sim 장면 준비

### 4.0 Isaac Sim 5.1 과 ROS 2 (먼저 읽기)

Isaac Sim 5.1 의 Python 은 3.11 이라 시스템 ROS 2 의 rclpy(Humble 3.10, Jazzy 3.12)를 쓸 수 없다. 대신 Isaac Sim 에 들어 있는 ROS 2 라이브러리를 쓴다.
**Isaac Sim 을 실행하는 터미널에서는 `/opt/ros/.../setup.bash` 를 source 하지 말고** 아래 환경변수만 설정한다 (ROS 노드를 실행하는 다른 터미널은 평소처럼 source).

```bash
export ISAAC_PY=~/isaacsim/python.sh          # Isaac Sim 5.1 설치 위치에 맞게
export ROS_DISTRO=humble                      # Jazzy 를 쓰면 jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$(dirname $ISAAC_PY)/exts/isaacsim.ros2.bridge/$ROS_DISTRO/lib
```

로그에 `Attempting to load internal rclpy for ROS Distro: humble` → `rclpy loaded` 가 나오면 정상이다. `ROS_DOMAIN_ID` 는 ROS 노드 터미널과 같아야 한다.

**Docker 로 실행 (Isaac Sim 5.1 을 설치하지 않은 PC)**: `tools/isaac51_docker.sh` 가 `nvcr.io/nvidia/isaac-sim:5.1.0` 컨테이너 안에서 같은 스크립트를 실행한다. 위 환경변수는 스크립트가 설정하므로 `$ISAAC_PY` 자리에 그대로 쓰면 된다.

```bash
docker pull nvcr.io/nvidia/isaac-sim:5.1.0                          # 처음 한 번 (약 8 GB)
tools/isaac51_docker.sh isaac/run_sim.py --cond A-01               # GUI
tools/isaac51_docker.sh isaac/run_sim.py --headless --cond A-01    # 화면 없이
```

컨테이너는 공유메모리 없이 UDP 로만 통신하도록 `tools/fastdds_udp_only.xml` 을 쓴다. 호스트에서 토픽 목록은 보이는데 데이터가 안 오면 ROS 노드 터미널에도 `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/tools/fastdds_udp_only.xml` 을 설정한다.

### 4.1 장면 생성

```bash
cd ~/robotics_final

# (1) xacro -> URDF (치수를 바꿨을 때만, ROS 터미널에서)
source /opt/ros/humble/setup.bash
cd ros2_ws/src/duckie_description && xacro urdf/duckiebot.urdf.xacro params:=$PWD/config/duckiebot_params.yaml > urdf/duckiebot.urdf && cd -

# (2) URDF -> USD, 장면 생성  (결과: isaac/assets/duckiebot.usda, partA_scene.usda)
$ISAAC_PY isaac/urdf_to_usd.py      # 마지막 줄에 전체 높이 5.00 cm, 질량 0.540 kg 출력
$ISAAC_PY isaac/build_scene.py
```

- Duckiebot 모델: `ros2_ws/src/duckie_description/urdf/duckiebot.urdf.xacro` → `isaac/assets/duckiebot.usda`
- 장면: `isaac/assets/partA_scene.usda`. GUI에서 열어 볼 수 있다(File → Open). 물리·ROS 연결은 `run_sim.py` 가 만든다.
- SO-101, 큐브 등 다른 팀원의 장면 요소는 별도 USD로 만들어 `--extra-usd` 로 덧붙인다(sublayer). Part A 파일은 수정하지 않는다.
- 통합 시 참고 좌표 (world, m): 도킹 목표(바퀴축 중심) (0.850, 0.696), 방향 +90°. 적재함 중심 (0.850, 0.711), 적재함 바닥 윗면 높이 z = 0.032, 테두리 z = 0.050. 적재 구역 중심 (1.06, 0.93). SO-101 베이스 제안 위치 (1.10, 0.70), 방향 180°.

## 5. Part A: Duckiebot 실행

### 5.1 빌드

```bash
cd ~/robotics_final/ros2_ws
source /opt/ros/humble/setup.bash   # 또는 jazzy
colcon build --symlink-install
source install/setup.bash
```

### 5.2 실행 (터미널 3개. T1 은 4.0절 환경변수만, T2·T3 은 `source /opt/ros/humble/setup.bash && source ~/robotics_final/ros2_ws/install/setup.bash`)

```bash
# T1: Isaac Sim (GUI). --cond 로 출발 조건 선택, --headless 로 화면 없이 실행
#     --chase-cam: 로봇을 뒤에서 따라가는 3인칭 카메라를 /sim/chase_cam/image_raw 로 발행 (LED 확인·시연 영상용)
$ISAAC_PY ~/robotics_final/isaac/run_sim.py --cond A-01      # Docker: tools/isaac51_docker.sh isaac/run_sim.py --cond A-01

# T2: Duckiebot 노드 (duckie_base + line_follower + dock_evaluator + robot_state_publisher)
ros2 launch duckie_control partA.launch.py
#   모터·LED만 시험할 때: ros2 launch duckie_control partA.launch.py follower:=false evaluator:=false

# T3: 상태 확인
ros2 topic echo /duckie/line_follower/state
ros2 run rqt_image_view rqt_image_view /duckie/line_follower/debug_image
```

### 5.3 R1 확인 (LED·모터·카메라)

자동 시험 (`follower:=false` 로 실행한 상태에서). 결과는 표로 `~/duckie_tests/r1_check_<시각>.md` 에 저장된다.

```bash
ros2 run duckie_control r1_check
```

수동 명령:

```bash
ros2 topic list                                   # 토픽 목록 (증빙)
ros2 service call /duckie_led_control duckie_interfaces/srv/SetLED "{color: red}"
ros2 service call /duckie_led_control duckie_interfaces/srv/SetLED "{color: green}"
ros2 service call /duckie_led_control duckie_interfaces/srv/SetLED "{color: blue}"
ros2 service call /duckie_led_control duckie_interfaces/srv/SetLED "{color: 'off'}"   # off 는 따옴표 필수(YAML에서 false로 읽힘)

ros2 topic pub -r 20 /duckie/wheel_left_cmd  std_msgs/msg/Float64 "{data: 5.0}"     # 왼쪽 바퀴만 -> 오른쪽(시계)으로 돎
ros2 topic pub -r 20 /duckie/wheel_right_cmd std_msgs/msg/Float64 "{data: 5.0}"     # 오른쪽 바퀴만 -> 왼쪽으로 돎
ros2 topic pub -r 20 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}}"  # 전진 0.10 m/s (바퀴 5 rad/s)
ros2 topic pub -r 20 /duckie/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 1.0}}"  # 제자리 왼쪽 회전 1 rad/s
ros2 topic pub --once /duckie/cmd_vel geometry_msgs/msg/Twist "{}"                  # 정지 (명령을 끊어도 0.5 s 뒤 정지)
ros2 topic echo /duckie/joint_states --field velocity                               # 측정 바퀴 각속도
ros2 topic hz /duckie/camera/image_raw                                              # 카메라 영상 수신
```

차동구동 변환 (r = 0.020 m, L = 0.100 m, ω 단위 rad/s, + = 왼쪽):
ω_L = (v − L·ω/2) / r, ω_R = (v + L·ω/2) / r. 바퀴 최대 10 rad/s를 넘으면 두 바퀴를 같은 비율로 줄여 회전 반경을 유지한다.

## 6. Part B-1: SO-101 시뮬레이션 실행
`partB1/SO-ARM100/Simulation/SO101/so101_new_calib/configuration/so101_new_calib_base.usd.zip`은 GitHub 업로드 용량 제한(25MB) 때문에 압축했다. 쓰기 전에 같은 폴더에서 압축을 풀어야 장면을 열었을 때 로봇이 보인다.

담당: 김미송. 관절 표, 경로점 표, 보정값, 시험 기록은 Part B-1 전달 문서 참고.

### 6.1 개발 환경과 파일

| 항목 | 값 |
|---|---|
| Isaac Sim | 5.1.0 (도커, `hiwonder-rospider/docker/isaaclab` compose의 `base` 서비스) |
| ROS 2 | **Jazzy**로 시험함 (2026-12-11, Isaac Sim 내장 Jazzy 라이브러리 + `ros:jazzy` 컨테이너). 개발 초기에는 Humble로도 시험함 |
| leader arm | LeRobot 0.6.0 (`SO101Leader`, `/dev/ttyACM0`) |

| 파일 | 내용 |
|---|---|
| `partB1/so101_scene.usd` | SO-101, 바닥, 빨간 큐브, ROS 2 관절 그래프 (테스트용 파란 상자 `FakeCargo` 포함) |
| `partB1/SO-ARM100/Simulation/SO101/` | 임포트한 URDF와 변환 USD (TheRobotStudio/SO-ARM100) |
| `partB1/waypoint_node.py` | R3 경로점 Pick-and-Place |
| `partB1/teleop_node.py` | R4 원격조작 (leader 값 → `/so101/joint_command`) |
| `partB1/leader_udp_sender.py` | 실물 leader arm 읽기 (호스트, LeRobot) |
| `partB1/teleop_calib.json` | R4 보정값 (관절별 0점, 방향) |
| `partB1/joint_log_*.csv` | R3 시험 관절 명령 로그 |

### 6.2 토픽

| 이름 | 타입 | 발행 | 구독 | 의미 |
|---|---|---|---|---|
| `/so101/joint_command` | `sensor_msgs/JointState` | `waypoint_node`, `teleop_node` | Isaac (ArticulationController) | 관절 목표 [rad] |
| `/so101/joint_states` | `sensor_msgs/JointState` | Isaac | `waypoint_node` | 현재 관절 [rad] |
| `/mission/load_start` | `std_msgs/Empty` | mission manager | `waypoint_node` | 적재 시작 |
| `/mission/loaded` | `std_msgs/Empty` | `waypoint_node` | mission manager | 경로점 실행 완료 (1회) |
| `/so101/mode` | `std_msgs/String` | 사용자, mission manager | 두 노드 | `waypoint`(기본) 또는 `teleop` |
| `/so101/reset` | `std_msgs/Empty` | 사용자 | `waypoint_node` | 다음 적재를 위해 IDLE로 |
| `/so101/teleop_zero` | `std_msgs/Empty` | 사용자 | `teleop_node` | leader를 L자로 잡고 0점 저장 |
| `/so101/teleop_flip` | `std_msgs/String` | 사용자 | `teleop_node` | 지정 관절 방향 반전 |

관절 순서: `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper` (그리퍼 1.2 rad = 열림, 0.0 = 닫힘).

중복 신호 처리: `waypoint_node`는 IDLE → RUNNING → DONE 상태를 가진다. `/mission/load_start`는 IDLE이면서 `waypoint` 모드일 때만 받고, 그 밖에는 무시한다. `/mission/loaded`는 DONE으로 바뀔 때 1회만 발행한다. 실행 중 모드가 바뀌면 즉시 멈춘다.

### 6.3 실행

```bash
# T1: Isaac Sim (도커, ROS 2 연결을 Jazzy로)
xhost +local:root
docker compose -f ~/hiwonder-rospider/docker/isaaclab/docker-compose.yml run --rm \
  -v ~/so101_project:/workspace/so101_project --name b1-isaac base
source /opt/isaaclab-scripts/isaac-env.sh
export OMNI_KIT_ALLOW_ROOT=1
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$(find /opt/conda -type d -path "*isaacsim.ros2.bridge/jazzy/lib" | head -1):$LD_LIBRARY_PATH
isaacsim --allow-root        # File -> Open: /workspace/so101_project/so101_scene.usd, ▶ Play

# T2: ROS 2 Jazzy 컨테이너 (Isaac Sim과 다른 컨테이너라 UDP로만 통신하게 설정)
docker run -it --rm --network host -e ROS_DOMAIN_ID=0 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 -v ~/so101_project:/ws ros:jazzy bash
source /opt/ros/jazzy/setup.bash
cd /ws
```

R3 경로점 Pick-and-Place:

```bash
python3 waypoint_node.py           # /mission/load_start 대기
python3 waypoint_node.py --now     # 단독 시험: 바로 1회 실행
ros2 topic pub -t 1 /mission/load_start std_msgs/msg/Empty "{}"
ros2 topic echo /mission/loaded
ros2 topic pub -t 1 /so101/reset std_msgs/msg/Empty "{}"
```

R4 원격조작 (leader arm USB를 노트북에 연결):

```bash
# 호스트
sudo chmod 666 /dev/ttyACM0
~/miniforge3/envs/lerobot_0.6/bin/python leader_udp_sender.py /dev/ttyACM0
# ROS 2 쉘
python3 teleop_node.py
ros2 topic pub -t 3 /so101/mode std_msgs/msg/String "{data: teleop}"     # 원격조작
ros2 topic pub -t 3 /so101/mode std_msgs/msg/String "{data: waypoint}"   # 경로점
```

### 6.4 시험 결과

| ID | 조건 | 큐브 최종 위치 (m, SO-101 기준) | 결과 |
|---|---|---|---|
| B-01~B-03 | 큐브 (0.20, 0, 0.0125), 바닥에 놓기 | (0.000, 0.207, 0.012) 3회 | 3/3 성공 |
| B-04 | 가짜 적재함(중심 (0, 0.20), 윗면 0.05 m) 위에 놓기 | (-0.001, 0.207, 0.062) | 성공 |

### 6.5 통합 배치

- SO-101 기준 좌표: 큐브 (0.20, 0, 0.0125), 적재함 중심 목표 (0, 0.20)
- Part A 적재함 중심 (0.850, 0.711)에 맞추려면 SO-101 베이스를 월드 (1.05, 0.711), 방향 +90°에 둔다. 이때 큐브는 월드 (1.05, 0.911)로, 적재 구역 판(중심 (1.06, 0.93)) 안에 놓인다.


## 7. Part B-2: 실물 SO-101 ACT
담당: 이주은. 손목 카메라 영상과 관절값으로 ACT 정책을 모방학습해 실물 SO-101이 큐브를 상자에 넣게 한다. 자세한 설계·평가는 Part B-2 보고서 참고.

### 7.1 장비와 환경
| 항목 | 값 |
|---|---|
| 로봇 | SO-101 follower `/dev/ttyACM1` (id `follower_g4`), leader `/dev/ttyACM0` (id `leader_g4`) |
| 제어 PC | Jetson (팀 g4), LeRobot **0.7.0** (Docker 컨테이너) |
| 카메라 | 손목 카메라 1대, OpenCV index 0, 640×480, 25 fps (`observation.images.wrist`) |
| 학습 | Google Colab T4 GPU, LeRobot 0.7.0 (`lerobot[training]==0.7.0`) |

### 7.2 파일
| 파일 | 내용 |
|---|---|
| `partB2/b2_rec.sh` | Jetson 녹화 스크립트 (아래 7.4 명령) |
| `partB2/B2_ACT_학습_Colab.ipynb` | Colab 학습 노트북 (0번부터 순서대로 실행, 출력 지움) |
| `docs/evidence/partB2_loss_curve.png` | 학습 손실 곡선 (loss, l1_loss, kld_loss) |

### 7.3 보정 (처음 한 번)
```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4
lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=leader_g4
```

### 7.4 시연 녹화 (Jetson)
시연 20개, 1개당 20 s, 리셋 15 s. 큐브 위치 A·B 각 10개, 상자 위치 고정.
```bash
lerobot-record \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25}}" \
  --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=leader_g4 \
  --dataset.repo_id=local/so101_b2_g4 --dataset.root=/root/so101_lab/data/so101_b2_g4 --dataset.fps=25 \
  --dataset.num_episodes=20 --dataset.episode_time_s=20 --dataset.reset_time_s=15 \
  --dataset.single_task="Pick up the cube and put it in the box" --dataset.push_to_hub=false
```
결과: 20 에피소드, 10,583 프레임, 25 fps.

### 7.5 학습 (Colab)
1. 데이터셋 폴더를 `so101_b2_g4.tar.gz` 로 압축해 Google Drive `내 드라이브/so101/` 에 올린다.
2. `partB2/B2_ACT_학습_Colab.ipynb` 를 Colab에서 열고 런타임을 T4 GPU로 바꾼 뒤 0번부터 순서대로 실행한다.
노트북 안의 학습 명령:
```bash
lerobot-train --dataset.repo_id=local/so101_b2_g4 --dataset.root=/content/data/so101_b2_g4 \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --batch_size=8 --steps=30000 --num_workers=2 --save_freq=1000 \
  --output_dir=/content/outputs/train/act_b2_g4 --job_name=act_b2_g4
```
설정: ACT 기본값 (chunk_size 100, n_action_steps 100, temporal ensembling 없음), AdamW lr 1e-5, seed 1000, 약 52M 파라미터. T4에서 30,000 step에 2시간 53분 (약 22.7 epoch). loss 6.809 (step 200) → 0.086 (step 30000). 1000 step마다 체크포인트를 저장했고, Drive에는 비교용 10000·20000 step 모델만 남아 있다.
![ACT 손실 곡선](docs/evidence/partB2_loss_curve.png)

### 7.6 실행 (학습한 정책으로 로봇 움직이기)
LeRobot 0.7.0에서는 정책 실행을 `lerobot-record`가 아니라 `lerobot-rollout`으로 한다 (`lerobot-record`는 데이터 수집 전용). Drive의 `models_act_b2_g4/020000` 폴더를 Jetson에 복사해 그 안의 `pretrained_model` 폴더를 지정한다. 평가에는 20000 step 모델을 쓰고, 10000 step 모델과 비교한다 (30000 step 모델은 Drive 용량 부족으로 저장되지 않음).
```bash
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=<모델 폴더>/020000/pretrained_model \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25}}" \
  --fps=25 \
  --dataset.repo_id=local/eval_so101_b2_g4 --dataset.root=/root/so101_lab/data/eval_so101_b2_g4 --dataset.fps=25 \
  --dataset.num_episodes=10 --dataset.episode_time_s=20 --dataset.reset_time_s=15 \
  --dataset.single_task="Pick up the cube and put it in the box" --dataset.push_to_hub=false
```
시도 사이(리셋 15 s)에 큐브를 다음 위치에 놓는다. 오른쪽 화살표(→) 키: 현재 시도 일찍 끝내기, Esc 키: 평가 중단. 10000 step 비교 때는 `--policy.path`를 `010000`으로, 저장 이름을 `eval_so101_b2_g4_10k`로 바꾼다.
 
### 7.7 데이터셋·모델 다운로드
모델(각 약 180 MB)과 데이터셋은 용량이 커서 저장소에 넣지 않고 링크로 둔다.
| 항목 | 링크 |
|---|---|
| 데이터셋 `so101_b2_g4.tar.gz` (20 에피소드) | https://drive.google.com/file/d/11GJ-Xb5Ai652BGj8AG3wef27xhxL_bkc/view?usp=sharing |
| 모델 `models_act_b2_g4/020000` (평가용) | https://drive.google.com/drive/folders/1rcE5bokMqjZs6E_5WTgrYweeQ-6ndpnW?usp=sharing |
| 모델 `models_act_b2_g4/010000` (비교용) | https://drive.google.com/drive/folders/1AUzSC8SUi19KIXwKHuUfwe1xrVQh9iT6?usp=sharing |

### 7.8 평가 결과
_(12/14 평가 후 기입: 시도 10회 성공 수, 실패 유형)_
 
## 8. 통합 미션 실행
_(통합 담당자 작성. Part A 쪽 순서: Isaac Sim (`run_sim.py --extra-usd <SO-101 장면>`) → `ros2 launch duckie_control partA.launch.py` → mission manager. mission manager는 `/mission/arrived` 를 구독한다.)_

## 9. 시험 방법

### 9.1 Part A 시험 (R2), 보고서 시험 기록표와 같은 ID

출발 조건은 `ros2_ws/src/duckie_control/config/track.yaml` 의 `start_conditions` 에 있다. 시험 1회 실행:

```bash
ros2 run duckie_control run_test.sh A-02     # 또는 ros2_ws/src/duckie_control/scripts/run_test.sh A-02
```

이 스크립트는 따라가기를 멈추고, 로봇을 출발 자세로 되돌리고, LED를 끈 뒤 다시 출발시킨다. 도착하거나 실패하면 `dock_evaluator` 가 `~/duckie_tests/partA_results.csv` 에 한 줄을 남긴다. 기록 항목은 시험 ID, 결과, 주행 시간, 최대 라인 편차, 라인 이탈 여부, 라인 놓침 횟수, 정지 오차(진행·좌우·방향), 허용 범위 만족 여부다.

| ID | 초기 조건 (트랙 거리 s, 좌우 오프셋, 방향 오차) | 기대 동작 |
|---|---|---|
| A-01 | s = 0, 0 cm, 0° | 직선 → 곡선(R 0.35 m) → 직선 추종, 정지선에서 도킹 허용 범위 안에 정지, `/mission/arrived` 1회, LED green |
| A-02 | s = 0.08 m, 왼쪽 1 cm, +10° | 오차를 바로잡은 뒤 A-01과 같음 |
| A-03 | s = 0.05 m, 오른쪽 1 cm, −12° | 오차를 바로잡은 뒤 A-01과 같음 |
| A-04 | s = 0.65 m (곡선 중간) | 곡선 추종부터 시작해 A-01과 같음 |
| A-05 | s = 0.10 m, +75° (라인이 화면 밖) | **전진하지 않고** 제자리 회전으로 라인을 다시 찾은 뒤 A-01과 같음 (라인 놓침 시험) |

판정 기준: 라인 이탈이 없을 것(바퀴축 중심이 라인 중심에서 3.25 cm 이내). 도킹 허용 범위: 진행 방향 ±1.5 cm, 좌우 ±1.5 cm, 방향 ±8° (근거는 `docs/partA_report.md` 3.6절). Ground truth는 이 판정에만 쓴다.

결과 (Isaac Sim 6.2, 2026-12-11, 조건마다 3회): **15/15 성공**, 라인 이탈 0회, 최대 정지 오차 |e_long| 0.20 cm, |e_lat| 0.08 cm, |e_yaw| 0.34°. 자세한 표는 `docs/partA_report.md` 4.1절, 원본은 `docs/evidence/partA_results_isaac_gpu.csv`.
Isaac Sim 5.1 (Docker, ROS 2 Humble, 2026-12-12) 에서 같은 시험을 다시 해도 **15/15 성공**, 라인 이탈 0회, |e_long| ≤ 0.11 cm, |e_lat| ≤ 0.08 cm, |e_yaw| ≤ 0.33°, 주행 시간 차이 0.1 s 이내 (`docs/evidence/partA_results_isaac51.csv`, 물리 자체 시험 `docs/evidence/selftest_physics_isaac51.json`).

5개 조건을 3회씩 한 번에 돌리기 (시뮬레이터와 `partA.launch.py` 가 켜진 상태에서):

```bash
for r in 1 2 3; do for id in A-01 A-02 A-03 A-04 A-05; do
  n=$(wc -l < ~/duckie_tests/partA_results.csv 2>/dev/null || echo 0)
  ros2 run duckie_control run_test.sh $id > /dev/null
  until [ "$(wc -l < ~/duckie_tests/partA_results.csv 2>/dev/null || echo 0)" -gt "$n" ]; do sleep 1; done
done; done
```

LED는 `led_state` 토픽에 직접 보낼 때 QoS를 맞춰야 한다 (보통은 서비스 `/duckie_led_control` 사용):
`ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /duckie/led_state std_msgs/msg/String "{data: red}"`

### 9.2 GPU 없이 하는 사전 시험 (개발용)

```bash
python3 tools/offline_sim.py --slip 0.98 --rot-slip 0.96 --plot docs/offline_sil_traj.png   # 합성 카메라 SIL, 5개 조건
python3 tools/fake_sim_node.py --cond A-01      # Isaac 대신 같은 토픽을 내는 노드 (ROS 연결 시험)
$ISAAC_PY isaac/run_sim.py --selftest           # Isaac 물리 자체 시험 (바퀴 명령 -> 실제 움직임)
$ISAAC_PY isaac/run_sim.py --headless --no-camera   # 렌더링 없이 ROS·물리 연결만 시험
```

### 9.3 ACT 평가 절차

- 정책: ACT 20000 step checkpoint (비교용 10000 step), Jetson에서 실행
- 학습 위치: 큐브 A, B (시연 각 10개) / 새 위치: N1, N2 (시연 녹화 안 함)
- 횟수: 총 10회 = 학습 위치 5회 + 새 위치 5회
- 시작 조건: 매 시도 같은 준비 자세, 상자 위치 고정, 조명 동일
- 제한 시간: 20 s (모든 시도에 동일 적용)
- 성공: 제한 시간 안에 큐브가 상자 안에 놓이고 그리퍼가 큐브에서 떨어진 상태
- 실패 유형: 접근 실패, 파지 실패, 낙하, 시간 초과, 안전 정지. 실행 중 사람이 개입한 시도는 실패
- 기록: 성공률을 학습 위치 / 새 위치 / 전체로 나눠 "성공/시도"로 적음 (결과는 7.8절)

## 10. 팀원 및 역할

| 팀원 | 담당 |
|---|---|
| _홍다경_ | Part A: Duckiebot 모델·ROS 2 제어·라인 추종·도킹 |
| _김미송_ | Part B-1 |
| _이주은_ | Part B-2 |
| _김송연_ | 통합 미션 |
