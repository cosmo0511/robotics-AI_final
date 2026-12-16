# Duckiebot × SO-101 물류 미션 (Robotics & AI 기말 프로젝트)

Isaac Sim 안에서 직접 만든 Duckiebot이 카메라 영상만으로 검은 라인을 따라가 빨간 정지선에서 도킹하고, SO-101이 큐브를 적재함에 싣는 통합 미션.

저장소: https://github.com/cosmo0511/robotics-AI_final  
Part A 시연 영상: [docs/evidence/isaac_demo_A01.mp4](docs/evidence/isaac_demo_A01.mp4) (34초, 배속 없음). 팀 1분 시연 영상: [docs/evidence/team_demo_1min.mp4](docs/evidence/team_demo_1min.mp4) (56.7초, 1배속, Part A·B-1·통합 미션 시뮬레이션 + Part B-2 실물)

> Part A(5절), Part B-1(6절), Part B-2(7절), 통합 미션(8절)을 모두 담았다. 통합 미션은 Part A·B-1 코드를 한 장면·한 launch 로 묶고 mission manager 가 1~5단계를 자동 진행한다.

---

## 1. 시스템 구성

| 항목 | 값 |
|---|---|
| 팀 공통 환경 | Ubuntu 24.04, Isaac Sim 5.1.0 (Python 3.11), PyTorch 2.7.0 + CUDA 12.8 (`cu128`), ROS 2 Jazzy |
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy (`/opt/ros/jazzy`) |
| Isaac Sim | **5.1.0 (팀 공통 환경)**. 설치 위치 예: `~/isaacsim` (아래 `ISAAC_PY=~/isaacsim/python.sh`) |
| Python | ROS 노드: 시스템 python3 (Jazzy 3.12) / Isaac 스크립트: Isaac `python.sh` (5.1 은 3.11) |
| PyTorch | 2.7.0 + cu128 (Part B-2 ACT 학습용. Part A 는 사용하지 않음) |
| 개발 PC | Part A 개발·시험: RTX 4060 Laptop GPU / 통합 미션 시험(6.6절): RTX 5060 Laptop GPU. Isaac RTX 렌더링·카메라에는 NVIDIA 드라이버가 정상 로딩돼 있어야 함 |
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

| 신호 | 종류 / 타입 | 발행 (서버) | 구독 (클라이언트) | 의미 |
|---|---|---|---|---|
| `/mission/arrived` | `std_msgs/Bool` (latched) | `line_follower` | `mission_manager` | `True` = 도킹 허용 범위 안에 정지 (미션당 1회) |
| `/mission/load_start` | `std_msgs/Empty` | `mission_manager` | `so101_waypoint` | 적재 시작 명령 (경로점 Pick-and-Place 실행) |
| `/mission/loaded` | `std_msgs/Empty` | `so101_waypoint` | `mission_manager` | 경로점 적재 실행이 끝남 (1회). 큐브가 실제로 들어갔는지는 `mission_evaluator` 기록으로 판정 |
| `/duckie_led_control` | 서비스 `duckie_interfaces/srv/SetLED` | `duckie_base` | `mission_manager` | 출발 `off`, 도착 `green`, 적재 완료 뒤에만 `blue`, 실패 `red` |
| `/duckie/line_follower/start` · `stop` | 서비스 `std_srvs/Trigger` | `line_follower` | `mission_manager` | 출발 / 실패 시 정지 |
| `/duckie/line_follower/state` | `std_msgs/String` (latched) | `line_follower` | `mission_manager` | 주행 세부 상태. `FAILED`(라인 재탐색 시간 초과) → 미션 STOP |
| `/so101/waypoint_state` | `std_msgs/String` (latched) | `so101_waypoint` | `mission_manager` | `IDLE` / `RUNNING` / `DONE`. 적재 시작 확인·중단 감지 |
| `/so101/mode` | `std_msgs/String` | `mission_manager`, 사용자 | `so101_waypoint`, `so101_teleop` | 미션 시작 시 `waypoint`, 적재 중 실패 시 `hold`(경로점 중단) |
| `/so101/reset` | `std_msgs/Empty` | `mission_manager`, 사용자 | `so101_waypoint` | 출발 시 SO-101 노드를 IDLE 로 |
| `/mission/state` | `std_msgs/String` (latched) | `mission_manager` | `mission_evaluator`, 사용자 | `WAIT_READY` `DRIVING` `LOADING` `DONE` `STOP:<원인>` |
| `/mission/restart` · `/mission/abort` | 서비스 `std_srvs/Trigger` | `mission_manager` | 사용자, 시험 도구 | DONE/STOP 에서 다시 출발 / 즉시 STOP |
| `/sim/cube/pose` | `geometry_msgs/PoseStamped` | Isaac `duckie_sim_bridge` (30 Hz) | **`mission_evaluator` 만** | 큐브 실제 위치. **평가 전용** (미션 진행에는 안 씀) |

### 2.3 신호 중복 수신·재실행 방지 (Part A)

- **`/mission/arrived` 는 한 번만 발행**: `line_follower` 가 `ARRIVED` 상태에 들어가 정지한 뒤 `arrive_settle_time`(0.5 s) 동안 정지를 유지하면 `True` 를 **1회** 발행하고 `arrived_sent` 플래그를 세운다. 이후 같은 미션에서는 다시 발행하지 않는다. latched QoS(`TRANSIENT_LOCAL`)라 mission manager가 늦게 켜져도 값을 받는다.
- **도착 후에는 움직이지 않음**: `ARRIVED`·`FAILED`·`IDLE` 상태에서는 영상이 계속 들어와도 명령이 항상 (0, 0) 이다. 다시 움직이려면 `/duckie/line_follower/reset` 또는 `start` 를 명시적으로 호출해야 한다. 이때 `/mission/arrived` 에 `False` 를 발행해 다음 미션의 `True` 와 구분한다.
- **상태와 맞지 않는 명령은 무시**: `start` 는 `IDLE`/`ARRIVED`/`FAILED` 에서만 받아들이고, 주행 중 `start` 는 `success=false` 로 거절한다.
- **LED**: `line_follower` 는 도착 시 `green` 을 1회 요청한다(`led_on_arrival`). `blue` 는 Part A 코드가 절대 요청하지 않고, mission manager가 `/mission/loaded` 를 받은 뒤에만 요청한다. 통합 미션에서 mission manager가 green도 직접 관리하면 `led_on_arrival:=false` 로 끈다. 같은 색을 다시 요청해도 결과가 같아서 무해하다.
- **명령 출처 중재·안전 정지** (`duckie_base`): 저수준과 고수준 명령 중 가장 최근에 받은 쪽을 쓴다. 0.5 s 동안 새 명령이 없으면 바퀴를 0으로 한다. 시뮬레이터가 다시 시작돼 시뮬레이션 시계가 뒤로 가면, 그 이전 명령은 오래된 것으로 보고 버린다.

### 2.4 신호 중복 수신·재실행 방지 (통합 미션: mission manager · SO-101)

상태 기계 코드: `ros2_ws/src/mission_control/mission_control/mission_core.py` (단위 시험 `test/test_mission_core.py`).

- **`/mission/arrived`**: `DRIVING` 상태이고 `line_follower` 상태가 `ARRIVED` 일 때만 처리한다. 처리하면 바로 `LOADING` 으로 넘어가므로 같은 미션에서 두 번째 `True` 는 무시된다. latched 라 manager 가 켜질 때 받는 이전 미션의 `True` 는 `WAIT_READY` 상태라 무시된다.
- **`/mission/load_start`**: manager 는 도착 1회당 한 번 보낸다. SO-101 이 2 s 안에 `RUNNING` 이 되지 않을 때만 다시 보낸다(최대 3회, 그래도 안 되면 STOP `arm_no_response`). `so101_waypoint` 는 `IDLE` 이면서 `waypoint` 모드일 때만 받아들이고 `RUNNING`·`DONE` 에서는 무시하므로, 다시 보내도 경로점이 두 번 실행되지 않는다.
- **`/mission/loaded`**: `LOADING` 상태이고, 이번 미션에서 SO-101 이 `RUNNING` 이었던 것을 본 뒤에만 처리한다 (이전 미션의 늦은 신호·사람이 보낸 신호 무시). `so101_waypoint` 는 `DONE` 으로 바뀔 때 1회만 발행한다.
- **LED blue**: `/mission/loaded` 를 처리해 `DONE` 으로 바뀔 때만 요청한다. 통합 미션에서는 `line_follower` 의 도착 green 요청을 끄고(`led_on_arrival:=false`) manager 가 green 을 요청한다.
- **`DONE`·`STOP` 이후**: 모든 미션 신호를 무시한다. 다시 하려면 `/mission/restart` (DONE/STOP 에서만 받아들임)를 호출한다.

## 3. 디렉터리 구조

```
robotics_final/
├── README.md
├── docs/
│   ├── partA_report.md              # 보고서 Part A 절 초안 (모델·물리·제어·영상처리·시험 기록)
│   ├── offline_sil_traj.png         # 오프라인 SIL 궤적
│   └── evidence/                    # 증빙: R1 결과(r1_check_*.md), Isaac 시험 CSV, LED·카메라 화면, 시연 영상(isaac_demo_A01.mp4), B-2 손실 곡선(partB2_loss_curve.png)
├── isaac/
│   ├── urdf_to_usd.py               # URDF -> Duckiebot USD 변환 (pxr, 직접 작성)
│   ├── build_scene.py               # 트랙(라인·정지선)·적재 구역·조명 장면 USD 생성
│   ├── run_sim.py                   # Isaac Sim 실행: ROS 2 bridge 그래프, LED, ground truth, 리셋, 자체 시험
│   ├── pxr_boot.py                  # Isaac Sim 5.1 에서 pxr import 준비 (urdf_to_usd·build_scene 공용)
│   ├── build_so101_layer.py         # 통합 장면 생성: B-1 SO-101 장면을 Part A 좌표에 배치 (4.2절)
│   └── assets/
│       ├── duckiebot.usda           # Duckiebot 로봇 (생성물)
│       ├── partA_scene.usda         # Part A 장면 (생성물, duckiebot.usda 참조)
│       ├── so101_layer.usda         # SO-101·큐브·SO-101 ROS 그래프 (생성물, partB1/so101_scene.usd 에서 복사)
│       └── mission_scene.usda       # 통합 미션 장면 = partA_scene + so101_layer (생성물)
├── ros2_ws/src/
│   ├── duckie_description/          # URDF/xacro, 단일 파라미터 파일, RViz 확인 launch
│   │   ├── config/duckiebot_params.yaml   # 치수·질량·바퀴·카메라 값의 유일한 출처
│   │   └── urdf/duckiebot.urdf.xacro
│   ├── duckie_interfaces/           # srv/SetLED.srv
│   ├── duckie_control/
│   │   ├── duckie_control/
│   │   │   ├── base_node.py         # duckie_base: LED 서비스 + 저수준/고수준 모터 제어
│   │   │   ├── line_detector.py     # HSV 이진화 + 연결요소 (검은 라인, 빨간 정지선)
│   │   │   ├── follower_core.py     # 조향 PD + 상태 기계 (ROS 비의존, 오프라인 시험과 공유)
│   │   │   ├── line_follower_node.py
│   │   │   ├── dock_evaluator_node.py   # 평가 전용: 정지 오차·라인 이탈 CSV 기록
│   │   │   ├── r1_check.py          # R1 자동 확인 시험
│   │   │   ├── params.py            # 카메라 투영 모델, 차동구동 변환
│   │   │   └── track.py             # 트랙 형상 (장면 생성·평가용)
│   │   ├── config/line_follower.yaml, track.yaml
│   │   ├── launch/partA.launch.py
│   │   └── scripts/run_test.sh      # 시험 1회 실행 (출발 조건 리셋 + 출발)
│   ├── so101_control/               # Part B-1 SO-101 노드 (ROS 2 패키지)
│   │   └── so101_control/
│   │       ├── waypoint_node.py     # R3 경로점 Pick-and-Place (/mission/load_start -> /mission/loaded)
│   │       └── teleop_node.py       # R4 leader arm 원격조작
│   └── mission_control/             # 통합 미션 (R6)
│       ├── mission_control/
│       │   ├── mission_core.py      # 상태 기계 (ROS 비의존, 단위 시험과 공유)
│       │   ├── mission_manager_node.py   # 1~5단계 자동 진행, LED, 실패·재시작 처리, 실행 로그
│       │   └── mission_evaluator_node.py # 평가 전용: 단계별 시간, 큐브가 적재함 안인지 (ground truth)
│       ├── config/mission.yaml
│       ├── launch/mission.launch.py # Part A + SO-101 + manager + evaluator
│       ├── scripts/mission_test.sh  # 통합 시험 1회 (9.4절)
│       └── test/test_mission_core.py
├── partB1/                          # Part B-1 SO-101 장면·자료
│   ├── so101_scene.usd              # B-1 단독 장면 (R3·R4 시험용)
│   ├── SO-ARM100/Simulation/SO101/  # SO-101 URDF·USD (TheRobotStudio). base USD 는 zip (4.2절)
│   ├── leader_udp_sender.py         # 실물 leader arm 읽기 (호스트, LeRobot)
│   ├── teleop_calib.json            # R4 보정값
│   └── joint_log_*.csv              # R3 시험 관절 명령 로그
├── partB2/                          # Part B-2 실물 SO-101 ACT
│   ├── b2_rec.sh                    # 시연 녹화 (lerobot-record, 1회 35 s)
│   ├── B2_ACT_학습_Colab.ipynb      # Colab ACT 학습 노트북
│   ├── b2_eval.sh                   # 평가 (lerobot-rollout, 40 s, 손목 영상 저장)
│   ├── b2_eval_novideo.sh           # 이전 평가 스크립트 (집계 제외 1차 E-01)
│   ├── 평가_rollout_명령.txt        # 평가에 실제 실행한 명령 전문
│   └── B2_평가기록표.csv            # 10회 평가 기록
└── tools/
    ├── isaac51_docker.sh            # Isaac Sim 5.1 Docker 로 isaac/*.py 실행 (4.0절)
    ├── fastdds_udp_only.xml         # 컨테이너↔호스트 ROS 2 통신용 FastDDS 설정 (UDP 만)
    ├── offline_sim.py               # GPU 없이 하는 SIL 시험 (합성 카메라 + 차동구동)
    ├── fake_sim_node.py             # Isaac 대용 ROS 노드 (토픽 연결 시험용)
    └── fake_so101_node.py           # Isaac SO-101·큐브 대용 ROS 노드 (통합 미션 신호 흐름 시험용, 물리 아님)
```

## 4. Isaac Sim 장면 준비

### 4.0 Isaac Sim 5.1 과 ROS 2 (먼저 읽기)

Isaac Sim 5.1 의 Python 은 3.11 이라 시스템 ROS 2 Jazzy 의 rclpy(Python 3.12)를 쓸 수 없다. 대신 Isaac Sim 에 들어 있는 ROS 2 라이브러리를 쓴다.
**Isaac Sim 을 실행하는 터미널에서는 `/opt/ros/.../setup.bash` 를 source 하지 말고** 아래 환경변수만 설정한다 (ROS 노드를 실행하는 다른 터미널은 평소처럼 source).

```bash
export ISAAC_PY=~/isaacsim/python.sh          # Isaac Sim 5.1 설치 위치에 맞게
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$(dirname $ISAAC_PY)/exts/isaacsim.ros2.bridge/$ROS_DISTRO/lib
```

로그에 `Attempting to load internal rclpy for ROS Distro: jazzy` → `rclpy loaded` 가 나오면 정상이다. `ROS_DOMAIN_ID` 는 ROS 노드 터미널과 같아야 한다.

**같은 네트워크(실습실 와이파이 등)에 다른 ROS 2 장비가 있으면** 기본 도메인 0 에서 그 장비의 `/tf`·`/robot_description`·`/cmd_vel` 등이 섞여 오작동할 수 있다. Isaac 터미널과 ROS 노드 터미널 모두에 같은 값을 설정한다 (예: `export ROS_DOMAIN_ID=37`). `ros2 topic list` 에 `/duckie/...`·`/so101/...`·`/sim/...`·`/clock` 외의 토픽이 보이면 다른 장비가 섞인 것이다.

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
source /opt/ros/jazzy/setup.bash
cd ros2_ws/src/duckie_description && xacro urdf/duckiebot.urdf.xacro params:=$PWD/config/duckiebot_params.yaml > urdf/duckiebot.urdf && cd -

# (2) URDF -> USD, 장면 생성  (결과: isaac/assets/duckiebot.usda, partA_scene.usda)
$ISAAC_PY isaac/urdf_to_usd.py      # 마지막 줄에 전체 높이 5.00 cm, 질량 0.540 kg 출력
$ISAAC_PY isaac/build_scene.py
```

- Duckiebot 모델: `ros2_ws/src/duckie_description/urdf/duckiebot.urdf.xacro` → `isaac/assets/duckiebot.usda`
- 장면: `isaac/assets/partA_scene.usda`. GUI에서 열어 볼 수 있다(File → Open). 물리·ROS 연결은 `run_sim.py` 가 만든다.
- SO-101, 큐브 등 다른 팀원의 장면 요소는 별도 USD 레이어로 만들어 덧붙인다(sublayer, 4.2절). Part A 파일은 수정하지 않는다.
- 통합 시 참고 좌표 (world, m): 도킹 목표(바퀴축 중심) (0.850, 0.696), 방향 +90°. 적재함 중심 (0.850, 0.711), 적재함 바닥 윗면 높이 z = 0.032, 테두리 z = 0.050. 적재 구역 중심 (1.06, 0.93).

### 4.2 통합 미션 장면 (Duckiebot + SO-101)

| 파일 | 내용 |
|---|---|
| `partB1/SO-ARM100/Simulation/SO101/so101_new_calib/so101_new_calib.usd` | SO-101 모델 (URDF `so101_new_calib.urdf` 임포트 결과) |
| `partB1/so101_scene.usd` | Part B-1 단독 장면 (R3·R4). 통합 장면은 여기서 SO-101·재질·큐브·ROS 그래프만 가져온다 |
| `isaac/assets/so101_layer.usda` | 위 요소를 월드 좌표로 옮긴 레이어 (생성물) |
| `isaac/assets/mission_scene.usda` | **통합 미션 장면** = `partA_scene.usda` + `so101_layer.usda` (생성물) |

```bash
# (1) SO-101 base USD 압축 풀기 (처음 한 번. GitHub 용량 제한 때문에 zip 으로 둠, 풀린 파일은 .gitignore)
cd partB1/SO-ARM100/Simulation/SO101/so101_new_calib/configuration && unzip -o so101_new_calib_base.usd.zip && cd -

# (2) 통합 장면 생성 (B-1 장면이나 track.yaml 의 so101_base 를 바꿨을 때만. 생성물은 저장소에 있음)
$ISAAC_PY isaac/build_so101_layer.py
```

배치 (`track.yaml` `so101_base`, Part B-1 6.5절 확정값):

| 요소 | SO-101 기준 (m) | 월드 (m) | 비고 |
|---|---|---|---|
| SO-101 베이스 | (0, 0, 0), 0° | (1.050, 0.711, 0), +90° | 고정 베이스 (`root_joint`) |
| 큐브 (2.5 cm, 20 g, 고마찰) | (0.20, 0, 0.0125) | (1.050, 0.911, 0.0125) | 적재 구역 판 (1.06, 0.93) 안 |
| 놓기 목표 (경로점 `place`) | (0, 0.20) | (0.850, 0.711) | 도킹 시 적재함 중심 |

- B-1 장면의 관절 damping·그리퍼 고마찰 재질·OmniGraph(`/so101/joint_states`, `/so101/joint_command`)는 바꾸지 않고 그대로 복사한다. B-1 의 바닥·테스트 상자(`FakeCargo`)·조명·physicsScene 은 가져오지 않는다 (Part A 장면 것을 씀).
- 경로점 정기구학 확인 (URDF, 월드 좌표): `place` 에서 gripper_frame (0.864, 0.711, 0.075). B-1 시험(B-04)에서 큐브는 이 자세에서 SO-101 기준 (−0.001, 0.207) 에 놓였다 → 월드 (0.843, 0.710), 적재함 중심에서 0.7 cm. 적재함 안쪽 여유는 ±2.45 cm (안쪽 7.4 cm − 큐브 2.5 cm). `lift`→`over_place` 이동 중 그리퍼는 z ≥ 0.10 m 로 Duckiebot(최고 0.05 m) 위를 지난다.
- 큐브·SO-101 이 Duckiebot 카메라 관심 영역(라인: 아래 45 %, 정지선: 아래 70 %)에 들어오지 않음을 카메라 투영식으로 확인했다 (큐브는 접근 중 영상 위쪽 22~34 행 → 정지선 관심 영역 시작 72 행보다 위, 이후 화면 오른쪽 밖).

## 5. Part A: Duckiebot 실행

### 5.1 빌드

```bash
cd ~/robotics_final/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install       # Part A(duckie_*), B-1(so101_control), 통합(mission_control) 패키지가 함께 빌드됨
source install/setup.bash
```

### 5.2 실행 (터미널 3개. T1 은 4.0절 환경변수만, T2·T3 은 `source /opt/ros/jazzy/setup.bash && source ~/robotics_final/ros2_ws/install/setup.bash`)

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
| `ros2_ws/src/so101_control/so101_control/waypoint_node.py` | R3 경로점 Pick-and-Place (통합 때 `partB1/` 에서 ROS 2 패키지로 옮김, 경로점·보간은 그대로) |
| `ros2_ws/src/so101_control/so101_control/teleop_node.py` | R4 원격조작 (leader 값 → `/so101/joint_command`) |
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
| `/so101/reset` | `std_msgs/Empty` | 사용자, mission manager | `waypoint_node` | 다음 적재를 위해 IDLE로 |
| `/so101/waypoint_state` | `std_msgs/String` (latched) | `waypoint_node` | mission manager | `IDLE` / `RUNNING` / `DONE` (통합 때 추가) |
| `/so101/teleop_zero` | `std_msgs/Empty` | 사용자 | `teleop_node` | leader를 L자로 잡고 0점 저장 |
| `/so101/teleop_flip` | `std_msgs/String` | 사용자 | `teleop_node` | 지정 관절 방향 반전 |

관절 순서: `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper` (그리퍼 1.2 rad = 열림, 0.0 = 닫힘).

중복 신호 처리: `waypoint_node`는 IDLE → RUNNING → DONE 상태를 가진다. `/mission/load_start`는 IDLE이면서 `waypoint` 모드일 때만 받고, 그 밖에는 무시한다. `/mission/loaded`는 DONE으로 바뀔 때 1회만 발행한다. 실행 중 모드가 바뀌면 즉시 멈춘다.

통합 때 바꾼 점 (경로점 값·보간식·상태 규칙은 그대로): ① 시간을 노드 시계로 잰다. 기본은 벽시계라 단독 실행은 전과 같고, 통합 미션은 `use_sim_time:=true` 로 실행해 Isaac 이 실시간보다 느려도 경로점 이동 시간이 시뮬레이션 시간 기준으로 같다. ② 상태를 `/so101/waypoint_state` 로 발행한다. ③ 관절 명령 로그 위치 파라미터 `log_dir` (기본: 현재 폴더). `teleop_node` 는 보정 파일 경로를 파라미터 `calib_file` 로 바꿀 수 있게만 했다.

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
# 저장소의 ros2_ws 를 빌드했으면 (5.1절) ros2 run, 아니면 파일을 직접 실행해도 된다 (rclpy 만 사용)
ros2 run so101_control waypoint_node          # /mission/load_start 대기  (= python3 ros2_ws/src/so101_control/so101_control/waypoint_node.py)
ros2 run so101_control waypoint_node --now    # 단독 시험: 바로 1회 실행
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
ros2 run so101_control teleop_node --ros-args -p calib_file:=$PWD/partB1/teleop_calib.json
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
- 이 배치로 만든 통합 장면과 실행 방법은 4.2절·8절.


### 6.6 통합 미션 시험 기록표 (R6)

팀 공통 환경(Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1.0, Python 3.11)에서 I-01~I-04 를 실행해 이 표에 적는다 (시험 방법 9.4절). 성공한 시도만이 아니라 모든 시도를 적는다.

| 시도 | ID | 출발 조건 | 결과 | 주행 / 적재 / 전체 (s) | 큐브 최종 위치 (m, 월드) | 적재함 안 | 도킹 오차 (e_long, e_lat cm, e_yaw °) | 실패 원인 |
|---|---|---|---|---|---|---|---|---|
| 1 | I-01 | A-01 | **성공** (Part A 수정 전 코드 a61eab2) | 13.95 / 19.50 / 33.45 | (0.846, 0.710, 0.045) | O (중심에서 1.14, 0.34 cm) | 0.24, 0.08, −0.31 | - |
| 2 | I-02 | A-02 | **성공** (a61eab2) | 13.45 / 19.50 / 32.95 | (0.846, 0.710, 0.045) | O (1.12, 0.33 cm) | 0.26, 0.07, −0.33 | - |
| 3 | I-03 | A-05 | **성공** (a61eab2, 제자리 회전 재탐색 1회) | 15.10 / 19.50 / 34.60 ※ | (0.846, 0.710, 0.045) | O (1.13, 0.35 cm) | 0.24, 0.07, −0.33 | - |
| 4 | I-04 | A-04 | **성공** (a61eab2) | 8.25 / 19.50 / 27.75 | (0.846, 0.710, 0.045) | O (1.17, 0.34 cm) | 0.21, 0.07, −0.30 | - |
| 5 | I-01 | A-01 | **성공** (Part A 수정 반영 51df23f) | 13.90 / 19.50 / 33.40 | (0.847, 0.711, 0.045) | O (1.02, 0.27 cm) | 0.39, 0.07, −0.33 | - |
| 6 | I-02 | A-02 | **성공** (51df23f) | 13.45 / 19.50 / 32.95 | (0.846, 0.710, 0.045) | O (1.02, 0.34 cm) | 0.35, 0.07, −0.35 | - |
| 7 | I-03 | A-05 | **성공** (51df23f, 제자리 회전 재탐색 1회) | 14.30 / 19.50 / 33.80 | (0.846, 0.710, 0.045) | O (1.25, 0.34 cm) | 0.14, 0.08, −0.32 | - |
| 8 | I-04 | A-04 | **성공** (51df23f) | 8.25 / 19.50 / 27.75 ※ | (0.846, 0.710, 0.045) | O (1.18, 0.35 cm) | 0.20, 0.07, −0.33 | - |
| 9 | I-04 | A-04 | **성공** (evaluator 수정 2eaacd3) | 8.30 / 19.50 / 27.80 | (0.846, 0.710, 0.045) | O (1.04, 0.34 cm) | 0.34, 0.07, −0.33 | - |

환경: ROS 노드 Ubuntu 24.04.5 + ROS 2 Jazzy (rclpy 7.1.13, Python 3.12, Docker), Isaac Sim 5.1.0 (pip, conda, Python 3.11) 내장 Jazzy 브리지, RTX 5060 Laptop, `ROS_DOMAIN_ID=37`, 2026-12-12. 시간은 시뮬레이션 시간. 시험마다 Isaac 을 새로 실행했고 사람 개입·순간이동 없음, 모든 성공 시도에서 놓은 뒤 이동량 0.0 mm. 증빙(시도 5~8): `docs/evidence/mission_r6_jazzy/` (결과·도킹·상태 CSV, launch 로그, 시험별 영상 `video/I-0x_jazzy_1x.mp4`, 단계별 화면 `screenshots/`). 시도 1~4 는 `docs/evidence/mission_r6_jazzy_a61eab2/`, 시도 9 는 `docs/evidence/mission_r6_jazzy/attempt9_2eaacd3/` 에 같은 구성으로 있다. 시험·녹화 스크립트는 `tools/jazzy_test/`. 영상은 녹화 전용 고정 카메라 2개(전경, 적재 구역)를 `--extra-usd` 로 덧붙여 Isaac 카메라 토픽 4개를 합성한 것이다 (배속·편집 없음).

※ 시도 3·8: `mission_results.csv` 에는 주행·전체 시간이 각각 33.71 / 53.21 s, 27.31 / 46.81 s 로 기록됐다. `mission_evaluator` 가 latched `/mission/state`(DRIVING) 를 `/clock` 을 받기 전에 받아 출발 시각이 0 으로 잡힌 측정 오류다 (t_drive 가 LOADING 의 시뮬레이션 시각과 같음). 표에는 `mission_log.csv` 의 상태 전이 시각(DRIVING → LOADING → DONE)으로 다시 계산한 값을 적었다. 성공 판정은 DONE 뒤 상대 시간으로 하므로 영향이 없다. 이 오류는 `mission_evaluator` 가 `/clock` 전에 받은 상태를 첫 `/clock` 뒤에 처리하도록 고쳤다: 같은 순서(latched DRIVING → `/clock`)를 일부러 만든 재현 시험에서 수정 전 108.05 s, 수정 후 8.05 s (기대 8.00 s), `docs/evidence/evaluator_clock_fix/`, 수정 후 Isaac 에서 다시 돌린 I-04 는 CSV 에 바로 8.30 / 19.50 / 27.80 s, 성공으로 기록됐다.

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
| `partB2/b2_eval.sh` | 평가 스크립트 (E-01~E-10, lerobot-rollout, 손목 영상 저장) |
| `partB2/b2_eval_novideo.sh` | 이전 평가 스크립트 (집계에서 뺀 1차 E-01에 사용) |
| `partB2/평가_rollout_명령.txt` | 평가에 실제로 실행한 lerobot-rollout 명령 전문 |
| `partB2/B2_평가기록표.csv` | 10회 평가 기록 |

### 7.3 보정 (처음 한 번)
```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4
lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=leader_g4
```

### 7.4 시연 녹화 (Jetson)
시연 20개, 1개당 최대 35 s(큐브를 넣으면 → 키로 일찍 저장, 평균 약 21 s), 리셋 15 s. 큐브 위치 A·B 각 10개, 상자 위치 고정.
```bash
lerobot-record \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25}}" \
  --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=leader_g4 \
  --dataset.repo_id=local/so101_b2_g4 --dataset.root=/root/so101_lab/data/so101_b2_g4 --dataset.fps=25 \
  --dataset.num_episodes=1 --dataset.episode_time_s=35 --dataset.reset_time_s=15 \
  --dataset.single_task="Pick up the cube and put it in the box" --dataset.push_to_hub=false
```
시연은 매번 시작 자세(팔을 오므린 자세)에서 출발해, 일어나서 카메라로 작업대를 훑기 위해 한 번 정지한 준비 자세를 거친 뒤 큐브로 접근했다.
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
설정: ACT 기본값 (chunk_size 100, n_action_steps 100, temporal ensembling 없음), AdamW lr 1e-5, seed 1000, 약 52M 파라미터. T4에서 30,000 step에 2시간 53분 (약 22.7 epoch). loss 6.809 (step 200) → 0.086 (step 30000). 1000 step마다 체크포인트를 저장했고, Drive에는 10000·20000 step 모델만 남아 있다(30000 step은 Drive 용량 부족으로 저장 실패).
![ACT 손실 곡선](docs/evidence/partB2_loss_curve.png)

### 7.6 실행 (학습한 정책으로 로봇 움직이기)
LeRobot 0.7.0에서는 정책 실행을 `lerobot-record`가 아니라 `lerobot-rollout`으로 한다 (`lerobot-record`는 데이터 수집 전용). Drive의 `models_act_b2_g4/020000` 폴더를 Jetson에 복사해 그 안의 `pretrained_model` 폴더를 지정한다. 평가에는 20000 step 모델을 쓴다.
```bash
lerobot-rollout --strategy.type=episodic \
  --policy.path=/root/so101_lab/outputs/train/act_b2_g4/checkpoints/020000/pretrained_model \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g4 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --dataset.repo_id=local/rollout_b2_g4_eval --dataset.root=/root/so101_lab/data/rollout_b2_g4_eval \
  --dataset.single_task="Pick up the cube and put it in the box" \
  --dataset.num_episodes=1 --dataset.episode_time_s=40 --dataset.reset_time_s=0 \
  --dataset.push_to_hub=false --dataset.fps=25 \
  --fps=25 --device=cuda --display_data=true
```
partB2/b2_eval.sh E-01 처럼 시도 ID를 붙여 한 번에 1회씩 실행하고, E-02부터는 같은 데이터셋에 이어 저장하도록 --resume=true가 자동으로 붙는다. 시도 사이에 큐브를 다음 위치에 놓고 팔을 시작 자세(오므린 자세)로 되돌린다. 실행 중 키는 맥 터미널에서 누른다: n = 현재 시도 저장하고 끝내기, q = 끝내기 (r은 시도가 지워지므로 누르지 않는다).
 
### 7.7 데이터셋·모델 다운로드
모델(각 약 180 MB)과 데이터셋은 용량이 커서 저장소에 넣지 않고 링크로 둔다.
| 항목 | 링크 |
|---|---|
| 데이터셋 `so101_b2_g4.tar.gz` (20 에피소드) | https://drive.google.com/file/d/11GJ-Xb5Ai652BGj8AG3wef27xhxL_bkc/view?usp=sharing |
| 모델 `models_act_b2_g4/020000` (평가용) | https://drive.google.com/drive/folders/1rcE5bokMqjZs6E_5WTgrYweeQ-6ndpnW?usp=sharing |
| 모델 `models_act_b2_g4/010000` (중간 checkpoint) | https://drive.google.com/drive/folders/1AUzSC8SUi19KIXwKHuUfwe1xrVQh9iT6?usp=sharing |

### 7.8 평가 결과
2026-12-14, checkpoint `020000`(20k step)으로 10회 평가했다. 학습 위치 4/5, 새 위치 0/5, 전체 4/10이다.

**평가 조건**

| 항목 | 값 |
| --- | --- |
| 실행 장치 | Jetson `lerobot` 컨테이너(LeRobot 0.7.0), follower arm + 손목 카메라 1대, 25 Hz |
| 실행 | `partB2/b2_eval.sh` → `lerobot-rollout` (E-02부터 `--resume=true`), 매 시도 손목 영상 저장 |
| 제한 시간 | 40 s (10회 동일) |
| 성공 | 40 s 종료 시점에 큐브가 상자 안 + 그리퍼가 큐브에서 떨어짐. 넣었다가 다시 꺼내 종료 시 상자 밖이면 실패 |
| 판정 시점 | 10회 중 9회는 40 s 종료 시점에 판정. E-03만 예외(아래) |
| 개입 | 실행 중 사람 개입 없음. 시도 사이에 큐브·팔만 초기 위치로 되돌림 |

**큐브 위치**

| 위치 | 종류 | 설명 | 평가 횟수 |
| --- | --- | --- | --- |
| A | 학습 | 시연 10개 녹화 | 3 |
| B | 학습 | 시연 10개 녹화 | 2 |
| N1 | 새 위치 | A와 B 사이. 학습 위치 사이를 메우는 일반화 확인용. 준비 자세에서 손목 카메라에 보임 | 3 |
| N2 | 새 위치 | A와 상자 사이. 학습 범위 밖. 준비 자세에서 손목 카메라에 보임 | 2 |

**시도 기록**

| 시도 | 위치 | 결과 | 실패 유형 | 놓은 시각(s) | 메모 |
| --- | --- | --- | --- | --- | --- |
| E-01 | A | 성공 | – | 15.7 | 키 입력이 안 되어 40 s까지 실행 |
| E-02 | B | 성공 | – | 16.6 | 놓은 뒤 빈 그리퍼를 다시 여닫음 |
| E-03 | A | 성공 | – | 15.2 | 판정 기준 확정 전 24.5 s에 종료, 그 시점 판정 |
| E-04 | B | 실패 | 놓은 뒤 다시 꺼냄 | 16.2 | 넣은 뒤 다시 집어 상자 밖으로 꺼냄 |
| E-05 | A | 성공 | – | 15.1 | 놓은 뒤 그리퍼를 여닫음(큐브는 그대로) |
| E-06 | N1 | 실패 | 접근 실패 | – | 큐브가 보였으나 B 위치 쪽 빈 곳을 집음 |
| E-07 | N2 | 실패 | 접근 실패 | – | 화면 가장자리에 잠깐 보였으나 빈 곳을 집음 |
| E-08 | N1 | 실패 | 접근 실패 | – | 4번 접근 모두 빗나감, 큐브를 밀어냄 |
| E-09 | N2 | 실패 | 접근 실패 | – | 0~10 s 동안 시작 자세에 머물러 큐브가 화면에 없음. 12~14 s에 팔을 들자 잠깐 보임(준비 자세까지 일어나지 못함) |
| E-10 | N1 | 실패 | 접근 실패 | – | 큐브가 화면 가운데 보였으나 3번 모두 빗나감 |

**성공률**

| 구분 | 성공 / 시도 |
| --- | --- |
| 학습 위치 (A·B) | 4 / 5 (80%) |
| 새 위치 (N1·N2) | 0 / 5 (0%) |
| 전체 | 4 / 10 (40%) |

**판정 기준을 정한 경위**: 처음에는 큐브를 상자에 넣으면 성공으로 보고 시도를 끝내려 했다. E-03을 그렇게 끝낸 바로 다음 시도인 E-04에서 넣었다가 다시 꺼내는 일이 생겨, E-05부터는 40 s 전체를 보고 종료 시점에 판정했다. E-01·E-02는 종료 키 입력이 안 되어 어차피 40 s까지 실행됐다. 그래서 E-03만 24.5 s에 키로 종료해 그 시점에 판정했고, 40 s까지 갔다면 결과가 달라졌을 수 있다. 다시 실행하지 않고 이 사실을 기록으로 남긴다.

**집계에서 뺀 시도**: 1차 E-01(A)은 영상 저장 없는 이전 스크립트(`partB2/b2_eval_novideo.sh`)로 실행해 성공했으나, 손목 영상을 남기려고 `b2_eval.sh`로 바꿔 E-01부터 다시 평가했다.

**요약**: 학습 위치에서는 접근·파지·배치가 되지만, 새 위치에서는 큐브가 보여도 접근하지 못했다. 시연을 두 위치에서만 녹화해 정책이 "배운 위치로 가기"를 익힌 것으로 보인다. 또 녹화 때 넣자마자 저장해 "넣은 뒤 멈추기"가 데이터에 없어, 놓은 뒤에도 계속 움직였다(E-04는 다시 꺼냄). 자세한 분석은 최종 보고서 4.5절.

평가 기록표(partB2/B2_평가기록표.csv) 메모의 "준비 자세"는 시작 자세(팔을 오므린 자세)를 뜻한다.
평가 명령 전문: `partB2/평가_rollout_명령.txt` · 평가 기록: `partB2/B2_평가기록표.csv`
 
## 8. 통합 미션 실행

Isaac Sim 한 장면(`isaac/assets/mission_scene.usda`)에서 Duckiebot 주행(Part A)과 SO-101 경로점 적재(Part B-1)를 `mission_manager` 가 이어 붙인다. 처음 실행한 뒤에는 사람 명령 없이 1~5단계가 진행된다.

### 8.1 실행 순서 (터미널 2개)

준비: 4.2절 (1) SO-101 base USD 압축 풀기, 5.1절 빌드 (`so101_control`, `mission_control` 패키지 포함).

```bash
# T1: Isaac Sim 통합 장면 (4.0절 환경변수만 설정, 시스템 ROS 는 source 하지 않음). ▶ 는 스크립트가 누른다
$ISAAC_PY isaac/run_sim.py --scene isaac/assets/mission_scene.usda --cond A-01
#   Docker: tools/isaac51_docker.sh isaac/run_sim.py --scene isaac/assets/mission_scene.usda --cond A-01
#   LED 를 잘 보려면 --chase-cam 추가 (/sim/chase_cam/image_raw)

# T2: ROS 노드 전부 (source /opt/ros/<distro>/setup.bash && source ros2_ws/install/setup.bash)
ros2 launch mission_control mission.launch.py test_id:=I-01
#   = Part A(duckie_base, line_follower[auto_start=false, led_on_arrival=false], dock_evaluator, robot_state_publisher)
#     + so101_waypoint(use_sim_time) + mission_manager + mission_evaluator
#   시험 기록까지 한 번에: ros2 run mission_control mission_test.sh I-01   (9.4절)

# (선택) 상태 보기
ros2 topic echo /mission/state
ros2 run rqt_image_view rqt_image_view /duckie/line_follower/debug_image
```

mission manager 는 line_follower 서비스·LED 서비스·`/so101/joint_states`·SO-101 노드가 모두 보이면 1 s 뒤 스스로 출발한다 (`WAIT_READY` → `DRIVING`). 다시 하려면 Isaac 을 다시 실행해 큐브를 처음 자리에 두고 T2 를 다시 실행한다 (큐브는 순간이동으로 되돌리지 않음). 큐브가 제자리에 있는 실패(주행 중 STOP 등) 뒤에는 Duckiebot 만 출발 자세로 돌리고 다시 출발할 수 있다:
`ros2 topic pub --once /sim/reset std_msgs/msg/String "{data: A-01}"` → `ros2 service call /mission/restart std_srvs/srv/Trigger`.

### 8.2 단계와 신호

| 단계 | 상태 (`/mission/state`) | 하는 일 | 다음 단계로 가는 조건 |
|---|---|---|---|
| 0 준비 | `WAIT_READY` | 구성 요소 확인 | 모두 준비 + 1 s |
| 1 출발 | `DRIVING` (`WAIT_LINE`) | LED off, `/so101/mode`=waypoint, `/so101/reset`, `line_follower/start` | 라인 검출 |
| 2 라인 추종·정지 | `DRIVING` (`FOLLOW`/`SEARCH`/`APPROACH`/`ARRIVED`) | 영상처리 주행. 라인을 놓치면 line_follower 가 제자리 회전으로 다시 찾음 | `/mission/arrived` True (도킹 허용 범위 정지 0.5 s 유지) |
| 3 도착 알림 | `LOADING` 진입 | LED **green**, `/mission/load_start` 발행 | SO-101 `RUNNING` |
| 4 적재 | `LOADING` | SO-101 경로점 9개 (19.5 s, 시뮬레이션 시간) | `/mission/loaded` |
| 5 완료 | `DONE` | LED **blue** (`/mission/loaded` 뒤에만) | — |

### 8.3 상태 전이 다이어그램 (실패 처리: **정지 후 재시작 대기**, 라인 놓침만 자동 재탐색)

```mermaid
stateDiagram-v2
    [*] --> WAIT_READY
    WAIT_READY --> DRIVING: 구성 요소 준비 + 1 s<br/>LED off, line_follower/start
    state DRIVING {
        [*] --> WAIT_LINE
        WAIT_LINE --> FOLLOW: 라인 검출
        FOLLOW --> SEARCH: 라인 놓침 (3 프레임)
        SEARCH --> FOLLOW: 라인 다시 찾음 (제자리 회전)
        FOLLOW --> APPROACH: 정지선 검출
        APPROACH --> ARRIVED: 정지선이 기준 행 도달 → 정지
    }
    DRIVING --> LOADING: /mission/arrived True<br/>LED green, /mission/load_start
    LOADING --> DONE: /mission/loaded<br/>LED blue
    DRIVING --> STOP: 라인 재탐색 10 s 초과 (FAILED)<br/>주행 120 s 초과
    LOADING --> STOP: SO-101 무응답 (load_start 3회)<br/>경로점 중단 · 적재 60 s 초과<br/>loaded 신호 없음
    STOP --> DRIVING: /mission/restart
    DONE --> DRIVING: /mission/restart
    note right of STOP: LED red, 원인 기록<br/>(mission_log.csv, /mission/state STOP:원인)
```

| STOP 원인 (`/mission/state` = `STOP:<원인>`) | 조건 | 처리 |
|---|---|---|
| `line_search_timeout` | line_follower `FAILED` (라인 재탐색 10 s 초과) | Duckiebot 정지, LED red |
| `drive_timeout` | 출발 후 120 s 안에 도착 못 함 | line_follower stop, LED red |
| `arm_no_response` | `load_start` 를 3번(2 s 간격) 보내도 SO-101 이 `RUNNING` 이 안 됨 | LED red |
| `arm_aborted` | 경로점 실행 중 SO-101 이 `IDLE` 로 바뀜 (모드 전환 등) | LED red |
| `load_timeout` | 적재 시작 후 60 s 안에 `/mission/loaded` 없음 | `/so101/mode`=hold (경로점 중단), LED red |
| `loaded_signal_missing` | SO-101 `DONE` 인데 3 s 안에 `/mission/loaded` 없음 | LED red |
| `aborted_by_user` | `/mission/abort` 호출 | 진행 중 단계 중단, LED red |

### 8.4 기록 (보고서 "전체 실행 로그")

| 파일 | 내용 |
|---|---|
| `~/duckie_tests/mission_log.csv` | mission manager: 상태 전이·신호 수신·LED 결과마다 한 줄 (벽시계, 시뮬레이션 시간, 시험 ID, 상태, 내용) |
| `~/duckie_tests/mission_results.csv` | mission evaluator: 시험마다 한 줄 (결과, 원인, 주행·적재·전체 시간, 큐브 위치, 적재함 안 여부, 놓은 뒤 이동량, 성공) |
| `~/duckie_tests/mission_dock.csv` | dock_evaluator: 도킹 정지 오차 (Part A 와 같은 형식) |
| `~/duckie_tests/so101_joint_logs/joint_log_*.csv` | SO-101 관절 명령 로그 (B-1 과 같은 형식) |
| `~/duckie_tests/logs/<ID>_<시각>.log` | `mission_test.sh` 로 실행할 때 launch 전체 출력 |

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

결과 (Isaac Sim 5.1, Docker, 2026-12-12, 조건마다 3회): **15/15 성공**, 라인 이탈 0회, 최대 정지 오차 |e_long| 0.11 cm, |e_lat| 0.08 cm, |e_yaw| 0.33°. 자세한 표는 `docs/partA_report.md` 4.1절, 원본은 `docs/evidence/partA_results_isaac51.csv` (물리 자체 시험 `docs/evidence/selftest_physics_isaac51.json`).

Ubuntu 24.04 / ROS 2 Jazzy 재시험 (Part A 수정 반영 코드 51df23f, Isaac Sim 5.1 내장 Jazzy 브리지, 2026-12-12, 조건마다 3회): **15/15 성공**, 라인 이탈 0회, 라인 놓침은 A-05 에서만 매번 1회(재탐색 성공), 최대 라인 편차 1.83 cm, 최대 정지 오차 |e_long| 0.28 cm, |e_lat| 0.08 cm, |e_yaw| 0.35°. 주행 시간은 위 결과와 0.1 s 안쪽으로 같다 (A-01 14.93~14.97 s, A-02 14.37~14.42 s, A-03 14.68~14.73 s, A-04 9.25~9.35 s, A-05 15.40~15.45 s). e_long 이 위 결과(≤ 0.11 cm)보다 0.1~0.2 cm 큰데, 녹화용 카메라 2개를 더 렌더링한 상태였다 (원인 확인은 안 함). 원본 `docs/evidence/partA_results_jazzy.csv`, 도착·재탐색 화면과 15회 연속 녹화 영상(`partA_jazzy_1x.mp4`, 8분 20초, 배속·편집 없음) `docs/evidence/partA_jazzy/`.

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

# 통합 미션 신호 흐름 (Isaac 없이): Duckiebot 대용 + SO-101·큐브 대용(물리 아님, 큐브는 정기구학으로 그리퍼를 따라감)
python3 tools/fake_sim_node.py --cond A-01 &  python3 tools/fake_so101_node.py &
ros2 launch mission_control mission.launch.py test_id:=SIL-01
python3 -m pytest ros2_ws/src/mission_control/test   # mission manager 상태 기계 단위 시험 (ROS 불필요)
```

가짜 노드 시험(ROS 2 Jazzy, 2026-12-12)으로 확인한 것: 출발 → 주행 → `/mission/arrived` → LED green·`load_start` → 경로점 9개 → `/mission/loaded` → LED blue 순서 (A-01, A-05), 주행 중 `/mission/loaded`·적재 중 `load_start` 중복·완료 뒤 `/mission/arrived` 무시, 적재 중 `/mission/restart` 거절, 완료 뒤 restart, abort → STOP·LED red, 결과 CSV 기록. **파지·적재 성공 여부는 Isaac 통합 장면에서만 판정한다 (9.4절).**

### 9.3 ACT 평가 절차

- 정책: ACT 20000 step checkpoint, Jetson에서 실행
- 학습 위치: 큐브 A, B (시연 각 10개) / 새 위치: N1, N2 (시연 녹화 안 함)
- 횟수: 총 10회 = 학습 위치 5회 + 새 위치 5회
- 시작 조건: 매 시도 같은 시작 자세(팔을 오므린 자세)에서 출발해 준비 자세(일어나 한 번 정지)를 거침, 상자 위치 고정, 조명 동일
- 제한 시간: 40 s (모든 시도에 동일 적용)
- 성공: 40 s 종료 시점에 큐브가 상자 안에 있고 그리퍼가 큐브에서 떨어진 상태
- 실패 유형: 접근 실패, 파지 실패, 낙하, 놓은 뒤 다시 꺼냄, 시간 초과, 안전 정지. 실행 중 사람이 개입한 시도는 실패
- 기록: 성공률을 학습 위치 / 새 위치 / 전체로 나눠 "성공/시도"로 적음 (결과는 7.8절)

### 9.4 통합 미션 시험 (R6), 보고서 시험 기록표와 같은 ID

시험마다 Isaac Sim 을 해당 출발 조건으로 새로 실행(큐브를 처음 자리에)한 뒤 T2 에서 `mission_test.sh` 를 실행한다.

```bash
# T1
$ISAAC_PY isaac/run_sim.py --scene isaac/assets/mission_scene.usda --cond A-02
# T2: 결과 한 줄이 기록되면 스스로 끝남. 전체 로그 ~/duckie_tests/logs/I-02_<시각>.log
ros2 run mission_control mission_test.sh I-02
```

| ID | Isaac 출발 조건 | 초기 조건 | 기대 동작 |
|---|---|---|---|
| I-01 | A-01 | 라인 시작점, 방향 정렬. 큐브 (1.050, 0.911), SO-101 (1.050, 0.711, +90°) 고정 | 사람 개입 없이 주행 → 정지선 도킹 → LED green → SO-101 적재 → LED blue. 큐브가 적재함 안에 있고 놓은 뒤 그대로 |
| I-02 | A-02 | 왼쪽 1 cm, +10° | 오차를 바로잡은 뒤 I-01 과 같음 |
| I-03 | A-05 | +75° (라인이 화면 밖) | 전진하지 않고 제자리 회전으로 라인을 찾은 뒤 I-01 과 같음 |
| I-04 (추가) | A-04 | 곡선 중간 | I-01 과 같음 |

성공 판정 (`mission_results.csv` `success`): mission manager 가 `DONE`(LED blue)이고, `DONE` 2 s·5 s 뒤 두 번 모두 큐브 중심이 적재함 안쪽(벽 두께·큐브 크기 반영, ±2.45 cm)이며 벽 윗면(z 0.05 m)보다 낮고, 두 시점 사이 이동이 5 mm 이하. 큐브 위치는 Isaac `/sim/cube/pose`(평가 전용)로 잰다. 보고서 기록표에는 결과, 단계별 시간(`t_drive_s`, `t_load_s`, `t_total_s`), 큐브 최종 위치, 도킹 오차(`mission_dock.csv`), 실패 원인을 옮긴다.

결과 (Ubuntu 24.04 / ROS 2 Jazzy, Isaac Sim 5.1, 2026-12-12): Part A 수정 반영 코드(51df23f)에서 I-01~I-04 **4/4 성공**, 수정 전 코드(a61eab2)에서도 4/4 성공. `mission_evaluator` 수정(2eaacd3) 뒤 다시 돌린 I-04 도 성공 (9회 중 9회). 큐브는 매번 적재함 중심에서 1.3 cm 안, 놓은 뒤 이동 0.0 mm. 전체 기록표 6.6절, 증빙 `docs/evidence/mission_r6_jazzy/`.

## 10. 팀원 및 역할

| 팀원 | 담당 (구체적 작업·산출물) | 기여도 (%) |
|---|---|---|
| 홍다경 | Part A: Duckiebot URDF·USD 모델과 물리 설정, duckie_base(LED 서비스·모터 제어), 영상처리 주행 노드(line_detector.py, follower_core.py, line_follower_node.py), dock_evaluator, R1·R2 시험 | 25 |
| 김미송 | Part B-1: SO-101 URDF 임포트와 관절 그래프(so101_scene.usd), 경로점 Pick-and-Place(waypoint_node.py), leader arm 원격조작(teleop_node.py, leader_udp_sender.py), R3·R4 시험 | 25 |
| 이주은 | Part B-2: 실물 SO-101 보정, 시연 20 에피소드 녹화(b2_rec.sh), Colab ACT 학습 노트북(B2_ACT_학습_Colab.ipynb), 실물 평가 10회(b2_eval.sh)와 실패 분석 | 25 |
| 김송연 | 통합 미션: 통합 장면(build_so101_layer.py, mission_scene.usda), mission_manager·mission_evaluator, mission.launch.py, R6 시험 | 25 |

기여도는 보고서 표 18과 같다 (합계 100 %).
