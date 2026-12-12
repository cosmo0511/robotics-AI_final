#!/usr/bin/env python3
"""Part A Isaac Sim 장면(USD) 생성 — pxr 만 사용 (GPU 없이 실행 가능).

생성물: isaac/assets/partA_scene.usda
  /World/PhysicsScene      중력 -Z 9.81 m/s^2
  /World/Ground            충돌 있는 바닥 (밝은 회색, 마찰 재질)
  /World/Track/line_*      검은 라인 (시각 전용: 충돌 없음 — 바퀴가 걸리지 않도록, FAQ Q4)
  /World/Track/stop_line   빨간 정지선 (시각 전용)
  /World/LoadingZone       적재 구역 판 (시각 전용) — 큐브·SO-101 은 Part B-1 에서 추가
  /World/Markers/*         도킹 목표·SO-101 배치 제안 (guide: 렌더링 안 됨)
  /World/duckiebot         duckiebot.usda 참조, 출발 조건 A-01 자세
  /World/Cameras/top_view  시연 녹화용 위에서 본 카메라
실행:
  ~/isaacsim/python.sh isaac/build_scene.py [--gap s0 s1]
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr_boot import ensure_pxr  # noqa: E402

ensure_pxr()  # Isaac Sim 5.1: 앱을 띄워야 pxr import 가능
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "duckie_control"))
sys.path.insert(0, HERE)

from duckie_control.follower_core import ControlParams  # noqa: E402
from duckie_control.params import CameraModel, load_params  # noqa: E402
from duckie_control.track import Track, load_track_config  # noqa: E402
from urdf_to_usd import apply_physx, make_preview_material  # noqa: E402

ROBOT_PATH = "/World/duckiebot"
LINE_Z = 0.0004      # 바닥 위로 살짝 띄움 (z-fighting 방지)
STOP_Z = 0.0006
ZONE_Z = 0.0002


def set_pose_2d(prim, x: float, y: float, yaw: float, z: float = 0.0) -> None:
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(x, y, z))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)).GetQuat()
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(q.GetReal(), *q.GetImaginary()))


def strip_mesh(stage, path: str, strip: np.ndarray, z: float, mat) -> None:
    """(N, 2, 2) 좌/우 경계점 -> 사각형 띠 메시."""
    n = strip.shape[0]
    pts = []
    for k in range(n):
        for side in range(2):
            pts.append(Gf.Vec3f(float(strip[k, side, 0]), float(strip[k, side, 1]), z))
    counts, idx = [], []
    for k in range(n - 1):
        a, b, c, d = 2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2
        counts.append(4)
        idx += [a, b, c, d]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(idx)
    mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(0, 0, 1)] * len(pts)))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


def quad_mesh(stage, path: str, corners: np.ndarray, z: float, mat) -> None:
    strip = np.array([[corners[0], corners[3]], [corners[1], corners[2]]])
    strip_mesh(stage, path, strip, z, mat)


def build(out: str, gaps: list | None) -> str:
    P = load_params()
    tcfg = load_track_config()
    if gaps:
        tcfg["track"]["gaps"] = gaps
    track = Track.from_config(tcfg)
    cam = CameraModel.from_params(P)

    if os.path.exists(out):
        os.remove(out)
    stage = Usd.Stage.CreateNew(out)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(1000000)
    stage.SetTimeCodesPerSecond(60)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # ---- 물리 장면 ----
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)

    # ---- 재질 ----
    UsdGeom.Scope.Define(stage, "/World/Looks")
    m_floor = make_preview_material(stage, "/World/Looks/floor", (0.80, 0.80, 0.78), roughness=0.9)
    m_line = make_preview_material(stage, "/World/Looks/black_line", (0.02, 0.02, 0.02), roughness=1.0)
    m_red = make_preview_material(stage, "/World/Looks/red_stop", (0.85, 0.05, 0.05), roughness=0.9)
    m_zone = make_preview_material(stage, "/World/Looks/loading_zone", (0.85, 0.75, 0.58), roughness=0.9)
    pm_ground = UsdShade.Material.Define(stage, "/World/Looks/ground_physics")
    gapi = UsdPhysics.MaterialAPI.Apply(pm_ground.GetPrim())
    gapi.CreateStaticFrictionAttr(0.8)
    gapi.CreateDynamicFrictionAttr(0.6)
    gapi.CreateRestitutionAttr(0.0)

    # ---- 바닥 (충돌 있음) ----
    S = track.samples(0.01)
    cxw, cyw = float(S[:, 0].mean()), float(S[:, 1].mean())
    ground = UsdGeom.Cube.Define(stage, "/World/Ground")
    ground.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(ground)
    xf.AddTranslateOp().Set(Gf.Vec3d(cxw, cyw, -0.01))
    xf.AddScaleOp().Set(Gf.Vec3f(4.0, 4.0, 0.02))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(ground.GetPrim()).Bind(m_floor)
    UsdShade.MaterialBindingAPI(ground.GetPrim()).Bind(pm_ground, UsdShade.Tokens.weakerThanDescendants, "physics")

    # ---- 트랙 (시각 전용) ----
    UsdGeom.Xform.Define(stage, "/World/Track")
    for k, strip in enumerate(track.strip_polygons(0.004)):
        strip_mesh(stage, f"/World/Track/line_{k}", strip, LINE_Z, m_line)
    quad_mesh(stage, "/World/Track/stop_line", track.stop_line_corners(), STOP_Z, m_red)
    tp = stage.GetPrimAtPath("/World/Track")
    tp.SetCustomDataByKey("duckie:line_width_m", track.line_width)
    tp.SetCustomDataByKey("duckie:length_m", track.length)
    tp.SetCustomDataByKey("duckie:stop_s_m", track.stop_s)

    # ---- 적재 구역 판 (시각 전용) ----
    lz = tcfg["loading_zone"]
    zx, zy = lz["center"]
    hx, hy = lz["size"][0] / 2, lz["size"][1] / 2
    quad_mesh(stage, "/World/LoadingZone/plate",
              np.array([[zx - hx, zy - hy], [zx + hx, zy - hy], [zx + hx, zy + hy], [zx - hx, zy + hy]]), ZONE_Z, m_zone)

    # ---- 표시용 마커 (렌더링 안 됨) ----
    tx, ty, tyaw, _ = track.dock_target(cam, ControlParams().stop_row)
    mk = UsdGeom.Xform.Define(stage, "/World/Markers/dock_target_axle")
    set_pose_2d(mk.GetPrim(), tx, ty, tyaw)
    UsdGeom.Imageable(mk).CreatePurposeAttr(UsdGeom.Tokens.guide)
    cg = P["cargo"]
    bed = UsdGeom.Xform.Define(stage, "/World/Markers/dock_target_cargo_center")
    set_pose_2d(bed.GetPrim(), tx + cg["x"] * math.cos(tyaw), ty + cg["x"] * math.sin(tyaw), tyaw,
                z=P["chassis"]["ground_clearance"] + P["chassis"]["height"] + cg["floor_thickness"])
    UsdGeom.Imageable(bed).CreatePurposeAttr(UsdGeom.Tokens.guide)
    bx, by, byaw = tcfg["so101_base_suggestion"]
    so = UsdGeom.Xform.Define(stage, "/World/Markers/so101_base_suggestion")
    set_pose_2d(so.GetPrim(), bx, by, math.radians(byaw))
    UsdGeom.Imageable(so).CreatePurposeAttr(UsdGeom.Tokens.guide)

    # ---- 조명: 돔(부드러운 주변광) + 약한 방향광(앞쪽 위에서: 로봇 그림자가 뒤로 지도록) ----
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/dome")
    dome.CreateIntensityAttr(1000.0)
    dist = UsdLux.DistantLight.Define(stage, "/World/Lights/sun")
    dist.CreateIntensityAttr(1500.0)
    dist.CreateAngleAttr(2.0)
    UsdGeom.Xformable(dist).AddRotateXYZOp().Set(Gf.Vec3f(-20.0, 0.0, 0.0))

    # ---- Duckiebot ----
    rob = stage.DefinePrim(ROBOT_PATH, "Xform")
    rob.GetReferences().AddReference("./duckiebot.usda")
    c = tcfg["start_conditions"]["A-01"]
    sx, sy, syaw = track.start_pose(c["s"], c["lateral"], c["yaw_deg"])
    set_pose_2d(rob, sx, sy, syaw, z=0.0005)

    # ---- 시연용 카메라 (위에서 비스듬히) ----
    topcam = UsdGeom.Camera.Define(stage, "/World/Cameras/top_view")
    topcam.CreateFocalLengthAttr(18.0)
    topcam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(cxw - 0.35, cyw - 1.25, 1.35), Gf.Vec3d(cxw + 0.05, cyw, 0.0), Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(topcam).AddTransformOp().Set(m.GetInverse())

    stage.GetRootLayer().documentation = "Part A scene — generated by isaac/build_scene.py. Do not edit by hand."
    stage.GetRootLayer().Save()
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "assets", "partA_scene.usda"))
    ap.add_argument("--gap", type=float, nargs=2, action="append", default=None,
                    help="라인 끊김 구간 [s0 s1] (라인 놓침 시험용 장면)")
    a = ap.parse_args()
    print("장면 저장:", build(a.out, a.gap))
