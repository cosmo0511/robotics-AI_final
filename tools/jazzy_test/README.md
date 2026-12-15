# Ubuntu 24.04 / ROS 2 Jazzy 시험·녹화 스크립트

README 6.6절(통합 미션 시도 1~9)과 9.1절(Part A Jazzy 재시험 15/15)의 기록과 영상은 이 스크립트로 만들었다.
ROS 노드는 Docker `duckie-jazzy:24.04`(ros:jazzy, Ubuntu 24.04), Isaac Sim 5.1 은 `rospider/isaaclab:base` 이미지와 conda 볼륨(`isaaclab_isaac-conda` 등)에서 내장 Jazzy 브리지로 실행한다.
결과는 `$OUT_ROOT`(기본 `~/duckie_jazzy_out`) 아래 `results/`(영상·화면·로그)와 `duckie_tests/`(CSV)에 쌓인다.

| 파일 | 용도 |
|---|---|
| `Dockerfile` | `docker build -t duckie-jazzy:24.04 .` (ROS 노드용 이미지) |
| `ros_jazzy.sh "<명령>"` | Jazzy 컨테이너에서 명령 실행 (`ros2_ws` 는 먼저 이 컨테이너에서 `colcon build`) |
| `isaac51_jazzy.sh <스크립트> [인자]` | Isaac Sim 5.1 컨테이너에서 `isaac/*.py` 실행 |
| `start_isaac.sh A-01 I-01` | 통합 장면 + 녹화용 카메라(`usd/rec_cams.usda`) 로 Isaac 시작 |
| `run_trial.sh I-01 A-01` | 녹화 노드 시작 → `mission_test.sh` → 녹화 종료 (Isaac 이 떠 있어야 함) |
| `run_all.sh I-01:A-01 I-02:A-02 I-03:A-05 I-04:A-04` | 시험마다 Isaac 을 새로 띄워 연속 실행 |
| `partA_all.sh` | Part A A-01~A-05 × 3 연속 실행·녹화 |
| `py/recorder.py` | Isaac 카메라 토픽 4개와 상태·LED·시뮬레이션 시간·큐브 위치를 한 화면으로 합성해 mp4/PNG 저장 (구독만 함) |
| `py/grab.py <토픽> <out.png>` | 이미지 토픽 한 장 저장 |
| `py/race_test.py <csv>` | `mission_evaluator` 의 `/clock` 경쟁 조건 재현 시험 (`docs/evidence/evaluator_clock_fix/`) |

예: `ROS_DOMAIN_ID=37 ./run_all.sh I-01:A-01 I-02:A-02 I-03:A-05 I-04:A-04`
