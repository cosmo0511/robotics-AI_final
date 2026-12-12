#!/usr/bin/env python3
"""Part A Isaac Sim 실행 스크립트 (standalone).

하는 일
  1) assets/partA_scene.usda 를 열고 Duckiebot 을 출발 조건(--cond) 자세에 놓는다.
  2) OmniGraph 로 ROS 2 인터페이스 구성 (교수님 예제 turtlebot_ros2_control.usd 와 같은 Action Graph 방식)
       /clock                          rosgraph_msgs/Clock        (시뮬레이션 시간)
       /duckie/camera/image_raw        sensor_msgs/Image (rgb8)   전방 카메라 320x240
       /duckie/camera/camera_info      sensor_msgs/CameraInfo
       /duckie/joint_states            sensor_msgs/JointState     바퀴 각도·각속도
       /duckie/joint_command  (구독)   sensor_msgs/JointState     바퀴 각속도 명령 [rad/s] -> Articulation
  3) rclpy 노드 (이 프로세스 안)
       /duckie/led_state      (구독)   std_msgs/String            LED 재질 색 변경 (red/green/blue/white/off)
       /duckie/ground_truth/pose       geometry_msgs/PoseStamped  ** 평가 전용 ** (주행 노드는 사용 금지)
       /sim/start_condition            std_msgs/String (latched)  현재 출발 조건 ID
       /sim/reset             (구독)   std_msgs/String            시험 반복용: 로봇을 출발 조건 ID 자세로 되돌림
       /sim/cube/pose                  geometry_msgs/PoseStamped  ** 평가 전용 ** 통합 장면의 큐브 위치 (mission_evaluator)
  4) --selftest : ROS 없이 바퀴 드라이브만으로 물리 동작(전진·회전·정지)을 측정 (GPU 없이 CPU 물리로도 실행 가능)

실행 (Isaac Sim 5.1, 팀 공통 환경. 6.x 용 경로도 유지):
  시스템 ROS 를 source 하지 말고 Isaac 내장 ROS 2 라이브러리를 쓴다 (README 4.0절).
  export ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:~/isaacsim/exts/isaacsim.ros2.bridge/humble/lib
  ~/isaacsim/python.sh isaac/run_sim.py --cond A-01
  (Docker:  tools/isaac51_docker.sh isaac/run_sim.py --cond A-01)
  통합 미션: --scene isaac/assets/mission_scene.usda  (SO-101·큐브·SO-101 ROS 그래프 포함, README 8절)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "duckie_control"))

parser = argparse.ArgumentParser()
parser.add_argument("--scene", default=os.path.join(HERE, "assets", "partA_scene.usda"))
parser.add_argument("--cond", default="A-01", help="출발 조건 ID (track.yaml start_conditions)")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--dt", type=float, default=1.0 / 240.0,
                    help="물리 시간 간격 [s]. 화면/ROS 갱신은 1/60 s 마다이고 물리는 그 사이 dt 로 나눠 계산(1/240 -> 4 회). "
                         "1/60 이면 바퀴가 명령보다 ~10 %% 느리고 제자리 회전은 ~25 %% 느림(자체 시험) -> 1/240 기본")
parser.add_argument("--device", default="cpu")
parser.add_argument("--camera-skip", type=int, default=1, help="카메라 프레임 건너뛰기 (60 Hz 에서 1 -> 30 Hz)")
parser.add_argument("--extra-usd", action="append", default=[],
                    help="통합 미션용 추가 USD (예: SO-101 장면). sublayer 로 붙인다")
parser.add_argument("--selftest", action="store_true", help="ROS 없이 물리 자체 시험 후 종료")
parser.add_argument("--no-camera", action="store_true", help="카메라 그래프 생략 (GPU 없는 PC에서 ROS 연결만 시험)")
parser.add_argument("--selftest-out", default=None, help="자체 시험 결과 JSON 경로")
parser.add_argument("--chase-cam", action="store_true",
                    help="로봇을 뒤쪽 위에서 따라가는 3인칭 카메라 발행 (/sim/chase_cam/image_raw, LED 확인·시연 영상용)")
parser.add_argument("--max-time", type=float, default=0.0, help="이 시뮬레이션 시간[s] 후 종료 (0 = 무한)")
args, _ = parser.parse_known_args()
args.scene = os.path.abspath(args.scene)  # 상대 경로로 열면 Isaac 5.1 이 sublayer 를 isaac/assets/isaac/assets/... 로 잘못 찾음
args.extra_usd = [os.path.abspath(p) for p in args.extra_usd]

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless or args.selftest, "renderer": "RaytracedLighting",
                                "width": 1280, "height": 720})

import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

from duckie_control.params import load_params  # noqa: E402
from duckie_control.track import Track, load_track_config  # noqa: E402

ROBOT = "/World/duckiebot"
CUBE = "/World/so101_cube"   # 통합 장면(mission_scene.usda)에만 있음. 위치는 평가 전용으로 발행
BASE = f"{ROBOT}/base_link"
CAMERA = f"{BASE}/camera_link/front_camera"
LED_SHADER = f"{ROBOT}/Looks/led_material/Shader"
LED_COLORS = {
    "red": (1.0, 0.0, 0.0), "green": (0.0, 1.0, 0.0), "blue": (0.0, 0.2, 1.0),
    "white": (1.0, 1.0, 1.0), "off": (0.25, 0.25, 0.25),
}
LED_EMISSIVE_GAIN = 8.0

P = load_params()
TCFG = load_track_config()
TRACK = Track.from_config(TCFG)


# ----------------------------------------------------------------------------- 앱 제어 (Isaac Sim 5.1 / 6.x 공통)
# isaacsim.core.experimental.utils.app 은 6.x 에만 있다 -> 두 버전 모두 있는 omni.timeline / 확장 관리자를 직접 쓴다.
class app_utils:  # noqa: N801  (기존 app_utils.* 호출 이름 유지)
    @staticmethod
    def enable_extension(name: str) -> None:
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(name, True)

    @staticmethod
    def play() -> None:
        omni.timeline.get_timeline_interface().play()

    @staticmethod
    def stop() -> None:
        omni.timeline.get_timeline_interface().stop()

    @staticmethod
    def is_playing() -> bool:
        return omni.timeline.get_timeline_interface().is_playing()


# ----------------------------------------------------------------------------- 장면
def open_scene() -> None:
    ok, _ = stage_utils.open_stage(args.scene)
    assert ok, f"장면을 열 수 없음: {args.scene}"
    stage = omni.usd.get_context().get_stage()
    for extra in args.extra_usd:
        stage.GetRootLayer().subLayerPaths.append(os.path.abspath(extra))
    simulation_app.update()


def start_pose(cond_id: str) -> tuple[float, float, float]:
    c = TCFG["start_conditions"][cond_id]
    return TRACK.start_pose(c["s"], c["lateral"], c["yaw_deg"])


def place_robot(cond_id: str) -> None:
    """정지 상태에서 로봇 루트 Xform 자세 지정 (시뮬레이션 시작 전/리셋 시에만 사용)."""
    x, y, yaw = start_pose(cond_id)
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(ROBOT)
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(x, y, 0.0005))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)).GetQuat()
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(q.GetReal(), *q.GetImaginary()))
    print(f"[run_sim] 출발 조건 {cond_id}: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}deg")


def set_led(color: str) -> bool:
    rgb = LED_COLORS.get(color)
    if rgb is None:
        return False
    stage = omni.usd.get_context().get_stage()
    sh = UsdShade.Shader(stage.GetPrimAtPath(LED_SHADER))
    sh.GetInput("diffuseColor").Set(Gf.Vec3f(*rgb))
    # 실내 조명 아래에서도 켜진 것이 분명히 보이도록 발광 세기를 키운다 (화면 증빙용, 로봇 카메라에는 안 보이는 위치)
    emis = (0, 0, 0) if color == "off" else tuple(LED_EMISSIVE_GAIN * c for c in rgb)
    sh.GetInput("emissiveColor").Set(Gf.Vec3f(*emis))
    return True


# ----------------------------------------------------------------------------- OmniGraph (ROS 2)
def build_ros_graphs() -> None:
    import omni.graph.core as og
    import usdrt.Sdf

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/DuckieROS", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("SubscribeJointCmd", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "SubscribeJointCmd.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ("Context.outputs:context", "PublishClock.inputs:context"),
                ("Context.outputs:context", "SubscribeJointCmd.inputs:context"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ("SubscribeJointCmd.outputs:jointNames", "ArticulationController.inputs:jointNames"),
                ("SubscribeJointCmd.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
            ],
            keys.SET_VALUES: [
                ("PublishClock.inputs:topicName", "clock"),
                ("SubscribeJointCmd.inputs:nodeNamespace", "duckie"),
                ("SubscribeJointCmd.inputs:topicName", "joint_command"),
                ("ArticulationController.inputs:robotPath", ROBOT),
            ],
        },
    )
    if args.no_camera:
        print("[run_sim] --no-camera: 카메라 발행 생략")
        return
    cam = P["camera"]
    cam_graph, _, _, _ = og.Controller.edit(
        {"graph_path": "/World/DuckieCamera", "evaluator_name": "push",
         "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND},
        {
            keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("CameraRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("CameraInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
            ],
            keys.CONNECT: [
                ("OnTick.outputs:tick", "RenderProduct.inputs:execIn"),
                ("RenderProduct.outputs:execOut", "CameraRgb.inputs:execIn"),
                ("RenderProduct.outputs:execOut", "CameraInfo.inputs:execIn"),
                ("RenderProduct.outputs:renderProductPath", "CameraRgb.inputs:renderProductPath"),
                ("RenderProduct.outputs:renderProductPath", "CameraInfo.inputs:renderProductPath"),
                ("Context.outputs:context", "CameraRgb.inputs:context"),
                ("Context.outputs:context", "CameraInfo.inputs:context"),
            ],
            keys.SET_VALUES: [
                ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(CAMERA)]),
                ("RenderProduct.inputs:width", int(cam["width"])),
                ("RenderProduct.inputs:height", int(cam["height"])),
                ("CameraRgb.inputs:nodeNamespace", "duckie"),
                ("CameraRgb.inputs:topicName", "camera/image_raw"),
                ("CameraRgb.inputs:type", "rgb"),
                ("CameraRgb.inputs:frameId", "camera_optical_link"),
                ("CameraRgb.inputs:frameSkipCount", int(args.camera_skip)),
                ("CameraInfo.inputs:nodeNamespace", "duckie"),
                ("CameraInfo.inputs:topicName", "camera/camera_info"),
                ("CameraInfo.inputs:frameId", "camera_optical_link"),
                ("CameraInfo.inputs:frameSkipCount", int(args.camera_skip)),
            ],
        },
    )
    og.Controller.evaluate_sync(cam_graph)
    simulation_app.update()


# ----------------------------------------------------------------------------- 물리 설정 (Isaac Sim 5.1 / 6.x 공통)
def _physics_scenes() -> list:
    scenes = [p for p in omni.usd.get_context().get_stage().Traverse() if p.IsA(UsdPhysics.Scene)]
    assert scenes, "장면에 PhysicsScene 이 없음"
    return scenes


def setup_physics(dt: float, device: str) -> None:
    """물리 dt 와 장치 설정. 6.x 는 setup_simulation 한 번, 5.1 은 개별 함수로 같은 일을 한다."""
    if hasattr(SimulationManager, "setup_simulation"):          # Isaac Sim 6.x
        SimulationManager.setup_simulation(dt=dt, device=device)
    else:                                                       # Isaac Sim 5.1 (팀 통일 환경)
        SimulationManager.set_physics_sim_device(device)
        # 5.1 의 SimulationManager.set_physics_dt() 는 파일로 연 장면의 PhysicsScene 에 적용되지 않는다
        # (play 전에는 추적 목록에 없어 조용히 무시 -> 기본 1/60 s 로 남아 자체 시험에서 전진 -9 %, 제자리 회전 -25 %).
        # 그래서 PhysxSceneAPI 의 timeStepsPerSecond 를 USD 에 직접 쓴다.
        for p in _physics_scenes():
            PhysxSchema.PhysxSceneAPI.Apply(p).CreateTimeStepsPerSecondAttr().Set(int(round(1.0 / dt)))
    # 실제로 적용됐는지 장면 값으로 확인 (버전에 따라 조용히 무시되는 일이 있었음)
    for p in _physics_scenes():
        hz = PhysxSchema.PhysxSceneAPI(p).GetTimeStepsPerSecondAttr().Get()
        if hz != round(1.0 / dt):
            print(f"[run_sim] 경고: 물리 dt 가 적용되지 않음 ({p.GetPath()} timeStepsPerSecond={hz})")
    print(f"[run_sim] 물리 dt = 1/{round(1.0 / dt)} s, 장치 = {device}")


# ----------------------------------------------------------------------------- GUI 첫 화면 시점
VIEW_EYE = (-0.45, -0.75, 0.85)     # 트랙 남서쪽 위 [m]
VIEW_TARGET = (0.45, 0.40, 0.0)     # 트랙 가운데


def frame_viewport() -> None:
    """GUI 모드에서 트랙 전체가 보이도록 기본 뷰포트 카메라를 옮긴다 (마우스로 자유롭게 바꿔도 됨)."""
    try:
        from omni.kit.viewport.utility import get_active_viewport
        from omni.kit.viewport.utility.camera_state import ViewportCameraState

        cs = ViewportCameraState("/OmniverseKit_Persp", get_active_viewport())
        cs.set_position_world(Gf.Vec3d(*VIEW_EYE), True)
        cs.set_target_world(Gf.Vec3d(*VIEW_TARGET), True)
    except Exception as exc:  # 뷰포트 확장이 없으면 시점만 기본값으로 둔다
        print(f"[run_sim] 뷰포트 시점 설정 생략: {exc}")


# ----------------------------------------------------------------------------- 3인칭 추적 카메라 (증빙용)
CHASE_CAM = "/World/ChaseCam"
CHASE_OFFSET = (-0.22, 0.10, 0.16)   # 로봇 기준 (뒤, 왼쪽, 위) [m]
CHASE_TARGET = (0.06, 0.0, 0.03)     # 로봇 기준 바라보는 점 [m]


def build_chase_cam() -> None:
    """로봇 밖의 카메라. 로봇 카메라·제어에는 쓰지 않고 LED 색·주행 장면 기록에만 쓴다."""
    import omni.graph.core as og
    import usdrt.Sdf

    stage = omni.usd.get_context().get_stage()
    cam = UsdGeom.Camera.Define(stage, CHASE_CAM)
    cam.GetFocalLengthAttr().Set(18.0)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 50.0))
    UsdGeom.Xformable(cam).AddTransformOp()
    keys = og.Controller.Keys
    g, _, _, _ = og.Controller.edit(
        {"graph_path": "/World/ChaseCamGraph", "evaluator_name": "push",
         "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND},
        {
            keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("CameraRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ],
            keys.CONNECT: [
                ("OnTick.outputs:tick", "RenderProduct.inputs:execIn"),
                ("RenderProduct.outputs:execOut", "CameraRgb.inputs:execIn"),
                ("RenderProduct.outputs:renderProductPath", "CameraRgb.inputs:renderProductPath"),
                ("Context.outputs:context", "CameraRgb.inputs:context"),
            ],
            keys.SET_VALUES: [
                ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(CHASE_CAM)]),
                ("RenderProduct.inputs:width", 640),
                ("RenderProduct.inputs:height", 480),
                ("CameraRgb.inputs:topicName", "sim/chase_cam/image_raw"),
                ("CameraRgb.inputs:type", "rgb"),
                ("CameraRgb.inputs:frameId", "world"),
                ("CameraRgb.inputs:frameSkipCount", 3),   # 60 Hz 갱신 -> 15 Hz
            ],
        },
    )
    og.Controller.evaluate_sync(g)


def update_chase_cam(x: float, y: float, yaw: float) -> None:
    c, s = math.cos(yaw), math.sin(yaw)

    def world(p):
        return Gf.Vec3d(x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], p[2])

    view = Gf.Matrix4d().SetLookAt(world(CHASE_OFFSET), world(CHASE_TARGET), Gf.Vec3d(0, 0, 1))
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(CHASE_CAM)
    UsdGeom.Xformable(prim).GetOrderedXformOps()[0].Set(view.GetInverse())


# ----------------------------------------------------------------------------- 물리 자체 시험
def yaw_from_quat_wxyz(q) -> float:
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def make_selftest_handles():
    """물리 핸들은 play 전에 만든다 (play 시 physics tensor view 가 초기화됨)."""
    from isaacsim.core.experimental.prims import Articulation, RigidPrim

    return Articulation(ROBOT), RigidPrim(BASE)


def selftest(art, body) -> dict:
    """바퀴 각속도 명령 -> 실제 움직임을 측정해 기구학 식(r, L)과 비교."""
    names = art.dof_names
    il, ir = names.index("left_wheel_joint"), names.index("right_wheel_joint")
    r, L = P["wheel"]["radius"], P["wheel"]["separation"]

    def pose():
        pos, ori = body.get_world_poses()
        pos, ori = pos.numpy()[0], ori.numpy()[0]
        return float(pos[0]), float(pos[1]), float(pos[2]), yaw_from_quat_wxyz(ori)

    def advance(sec: float) -> None:
        """시뮬레이션 시간 sec 만큼 진행 (앱 갱신 1 회에 물리 여러 스텝이 돌 수 있으므로 시간으로 판단)."""
        t_end = SimulationManager.get_simulation_time() + sec - 1e-6
        while SimulationManager.get_simulation_time() < t_end:
            simulation_app.update()

    def run(wl: float, wr: float, seconds: float) -> dict:
        tgt = np.zeros(len(names))
        tgt[il], tgt[ir] = wl, wr
        art.set_dof_velocity_targets(tgt.reshape(1, -1))
        advance(0.5)  # 가속 구간 제외
        x0, y0, z0, yaw0 = pose()
        t0 = SimulationManager.get_simulation_time()
        advance(seconds)
        x1, y1, z1, yaw1 = pose()
        seconds = SimulationManager.get_simulation_time() - t0  # 실제 경과 시뮬레이션 시간
        dist = math.hypot(x1 - x0, y1 - y0)
        dyaw = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
        v_meas, w_meas = dist / seconds * (1 if (wl + wr) >= 0 else -1), dyaw / seconds
        v_exp, w_exp = r * (wl + wr) / 2, r * (wr - wl) / L
        jv = art.get_dof_velocities().numpy()[0]
        return {"cmd_wl": wl, "cmd_wr": wr, "v_expected": round(v_exp, 4), "v_measured": round(v_meas, 4),
                "w_expected": round(w_exp, 4), "w_measured": round(w_meas, 4),
                "wheel_vel_meas": [round(float(jv[il]), 3), round(float(jv[ir]), 3)],
                "z_base": round(z1, 4)}

    out = {"dt": args.dt, "device": args.device}
    advance(1.0)  # 내려앉기
    out["rest_z_base_link"] = round(pose()[2], 4)
    out["forward_5rad_s"] = run(5.0, 5.0, 2.0)            # v = 0.10 m/s
    out["spin_left"] = run(-2.5, 2.5, 2.0)                # w = +1.0 rad/s
    out["arc"] = run(4.0, 6.0, 2.0)                       # v = 0.10, w = 0.40
    out["left_only"] = run(5.0, 0.0, 1.5)
    out["right_only"] = run(0.0, 5.0, 1.5)
    out["stop"] = run(0.0, 0.0, 1.0)
    out["idle_10s"] = run(0.0, 0.0, 10.0)                 # 명령 0 에서 미끄러짐(드리프트) 없는지
    return out


# ----------------------------------------------------------------------------- rclpy (LED · ground truth · 리셋)
class SimRosNode:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        from isaacsim.core.experimental.prims import RigidPrim

        if not rclpy.ok():  # Isaac Sim 5.1 ROS 2 bridge 는 시작할 때 rclpy 를 이미 init 해 둔다 (두 번 init 하면 RuntimeError)
            rclpy.init()
        self.rclpy = rclpy
        self.PoseStamped, self.String = PoseStamped, String
        self.node = Node("duckie_sim_bridge")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, "/duckie/led_state", self._on_led, latched)
        self.node.create_subscription(String, "/sim/reset", self._on_reset, 10)
        self.pub_gt = self.node.create_publisher(PoseStamped, "/duckie/ground_truth/pose", 10)
        self.pub_cond = self.node.create_publisher(String, "/sim/start_condition", latched)
        # 바퀴 joint state: OmniGraph IsaacReadJointState 가 이 환경(CPU physics)에서 빈 값만 내서
        # Articulation 핸들로 직접 읽어 발행한다 (바퀴 측정 각속도 = R1 저수준 제어 증빙).
        from sensor_msgs.msg import JointState

        self.JointState = JointState
        self.pub_js = self.node.create_publisher(JointState, "/duckie/joint_states", 10)
        from isaacsim.core.experimental.prims import Articulation

        self.RigidPrim = RigidPrim
        self.art = Articulation(ROBOT)
        self.body = RigidPrim(BASE)  # play 전에 생성 (play 후 생성 시 physics view 무효화 문제 — 자체 시험에서 확인)
        # 통합 장면: 큐브 ground truth (mission_evaluator 의 적재 성공 판정 전용, 미션 진행에는 쓰지 않음)
        self.cube = None
        if omni.usd.get_context().get_stage().GetPrimAtPath(CUBE).IsValid():
            self.cube = RigidPrim(CUBE)
            self.pub_cube = self.node.create_publisher(PoseStamped, "/sim/cube/pose", 10)
        self.pending_reset = None
        self.cond = args.cond
        self._publish_cond()

    def _publish_cond(self):
        self.pub_cond.publish(self.String(data=self.cond))

    def _on_led(self, msg):
        if set_led(msg.data.strip().lower()):
            self.node.get_logger().info(f"LED -> {msg.data}")

    def _on_reset(self, msg):
        cid = msg.data.strip() or self.cond
        if cid in TCFG["start_conditions"]:
            self.pending_reset = cid
        else:
            self.node.get_logger().warn(f"알 수 없는 출발 조건: {cid}")

    def spin_once(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.0)

    def publish_ground_truth(self):
        if not app_utils.is_playing():
            return
        pos, ori = self.body.get_world_poses()
        pos, ori = pos.numpy()[0], ori.numpy()[0]
        m = self.PoseStamped()
        t = SimulationManager.get_simulation_time()
        m.header.stamp.sec = int(t)
        m.header.stamp.nanosec = int((t - int(t)) * 1e9)
        m.header.frame_id = "world"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in pos)
        m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = (float(v) for v in ori)
        self.pub_gt.publish(m)
        if self.cube is not None:
            cpos, cori = self.cube.get_world_poses()
            cpos, cori = cpos.numpy()[0], cori.numpy()[0]
            c = self.PoseStamped()
            c.header = m.header
            c.pose.position.x, c.pose.position.y, c.pose.position.z = (float(v) for v in cpos)
            c.pose.orientation.w, c.pose.orientation.x, c.pose.orientation.y, c.pose.orientation.z = (
                float(v) for v in cori)
            self.pub_cube.publish(c)

    def follow_chase_cam(self):
        pos, ori = self.body.get_world_poses()
        pos, ori = pos.numpy()[0], ori.numpy()[0]
        update_chase_cam(float(pos[0]), float(pos[1]), yaw_from_quat_wxyz(ori))

    def publish_joint_states(self):
        if not app_utils.is_playing():
            return
        q = self.art.get_dof_positions().numpy()[0]
        qd = self.art.get_dof_velocities().numpy()[0]
        m = self.JointState()
        t = SimulationManager.get_simulation_time()
        m.header.stamp.sec = int(t)
        m.header.stamp.nanosec = int((t - int(t)) * 1e9)
        m.header.frame_id = "base_link"
        m.name = list(self.art.dof_names)
        m.position = [float(v) for v in q]
        m.velocity = [float(v) for v in qd]
        self.pub_js.publish(m)

    def handle_reset(self):
        """시험 반복용 리셋 (시험 도구 전용): 로봇 루트를 출발 조건 자세로 옮기고 속도 0.
        통합 미션의 큐브는 절대 이렇게 옮기지 않는다 (순간이동 불인정)."""
        if self.pending_reset is None:
            return
        cid, self.pending_reset = self.pending_reset, None
        x, y, yaw = start_pose(cid)
        z = float(P["wheel"]["radius"]) + 0.0005
        q = np.array([[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]])  # wxyz
        self.art.set_dof_velocity_targets(np.zeros((1, self.art.num_dofs)))
        self.art.set_world_poses(positions=np.array([[x, y, z]]), orientations=q)
        self.art.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
        self.art.set_dof_velocities(np.zeros((1, self.art.num_dofs)))
        set_led("off")
        self.cond = cid
        self._publish_cond()
        print(f"[run_sim] 리셋 -> {cid}: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}deg")

    def shutdown(self):
        try:
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:
            pass


# ----------------------------------------------------------------------------- main
def main() -> None:
    if not args.selftest:
        app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()
    open_scene()
    place_robot(args.cond)
    set_led("off")
    if not (args.headless or args.selftest):
        frame_viewport()
    if not args.selftest:
        build_ros_graphs()
        if args.chase_cam and not args.no_camera:
            build_chase_cam()
            x0, y0, yaw0 = start_pose(args.cond)
            update_chase_cam(x0, y0, yaw0)
    setup_physics(args.dt, args.device)
    handles = make_selftest_handles() if args.selftest else None
    ros = None if args.selftest else SimRosNode()
    app_utils.play()
    simulation_app.update()

    if args.selftest:
        res = selftest(*handles)
        print("[selftest] " + json.dumps(res, ensure_ascii=False, indent=1))
        if args.selftest_out:
            with open(args.selftest_out, "w", encoding="utf-8") as f:
                json.dump(res, f, ensure_ascii=False, indent=1)
        app_utils.stop()
        simulation_app.close()
        return

    gt_every = 2  # 앱 갱신 1 회 = 1/60 s (stage 60 time codes/s) -> 2 회마다 = 30 Hz
    k = 0
    while simulation_app.is_running():
        simulation_app.update()
        try:
            ros.spin_once()
        except Exception as exc:  # SIGINT/SIGTERM 으로 rclpy context 가 닫힌 경우
            print(f"[run_sim] ROS 종료: {exc}")
            break
        ros.handle_reset()
        ros.publish_joint_states()   # 매 물리 스텝 (60 Hz)
        if k % gt_every == 0:
            ros.publish_ground_truth()
        if args.chase_cam and not args.no_camera:
            ros.follow_chase_cam()
        k += 1
        if args.max_time > 0 and SimulationManager.get_simulation_time() > args.max_time:
            break
    ros.shutdown()
    app_utils.stop()
    simulation_app.close()


if __name__ == "__main__":
    main()
