#!/usr/bin/env python3
"""duckiebot.urdf -> duckiebot.usda 변환기 (pxr 만 사용, GPU 불필요. Isaac Sim 5.1 에서는 pxr 를 쓰려고 앱을 headless 로 잠깐 띄운다).

왜 직접 변환하나?
  Isaac Sim URDF Importer 도 사용할 수 있지만(README 4.3절), 출력이 variant·instanceable 구조라서
  LED 재질 색 변경·바퀴 드라이브·마찰 재질을 장면 쪽에서 다시 덮어써야 한다. 이 스크립트는 우리 URDF가 쓰는
  기본 도형(box·cylinder·sphere)만 지원하는 대신, 물리 설정을 한곳에서 명시적으로 정한다.

변환 규칙
  - fixed joint 로 이어진 링크(caster, cargo, camera, LED)는 부모 강체(base_link)에 합친다.
    질량·관성은 URDF <inertial> 을 평행축 정리로 합성해 base_link 의 MassAPI 에 직접 넣는다.
  - continuous joint(바퀴) -> PhysicsRevoluteJoint + 각속도 드라이브(stiffness 0, damping, maxForce)
  - ArticulationRootAPI 는 base_link 에 적용 (floating base 차동구동 로봇)
  - 바퀴: 고마찰 재질, 볼 캐스터: 마찰 0 재질 (실제 볼 캐스터처럼 구름 저항만 거의 없음)
  - LED 시각 형상은 하나의 재질(/duckiebot/Looks/led_material)을 공유 -> run_sim.py 가 색을 바꾼다
  - 전방 카메라: UsdGeom.Camera (해상도·화각은 duckiebot_params.yaml)

실행:  (Isaac Sim python 또는 pxr 가 설치된 python)
  ~/isaacsim/python.sh isaac/urdf_to_usd.py
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr_boot import ensure_pxr  # noqa: E402

ensure_pxr()  # Isaac Sim 5.1: 앱을 띄워야 pxr import 가능
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade



def apply_physx(prim, schema: str, attrs: dict) -> None:
    """PhysX 확장 스키마(PhysxArticulationAPI 등)를 플러그인 없이 기록.
    스키마 토큰과 속성 이름은 omni.usd.schema.physx 의 generatedSchema.usda 와 같다."""
    prim.AddAppliedSchema(schema)
    for name, (vtype, value) in attrs.items():
        prim.CreateAttribute(name, vtype, custom=False).Set(value)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
DESC = os.path.join(ROOT, "ros2_ws", "src", "duckie_description")
DEFAULT_URDF = os.path.join(DESC, "urdf", "duckiebot.urdf")
DEFAULT_PARAMS = os.path.join(DESC, "config", "duckiebot_params.yaml")
DEFAULT_OUT = os.path.join(HERE, "assets", "duckiebot.usda")

ROBOT = "/duckiebot"


# ----------------------------------------------------------------------------- 수학 유틸
def rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def origin_tf(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        T[:3, :3] = rpy_to_matrix(*rpy)
        T[:3, 3] = xyz
    return T


def to_gf_matrix(T: np.ndarray) -> Gf.Matrix4d:
    # USD 는 행벡터 규약 -> 전치
    return Gf.Matrix4d(*T.T.flatten().tolist())


def quat_from_R(R: np.ndarray) -> Gf.Quatf:
    q = Gf.Matrix4d(to_gf_matrix(np.block([[R, np.zeros((3, 1))], [np.zeros((1, 3)), np.ones((1, 1))]]))).ExtractRotationQuat()
    return Gf.Quatf(q.GetReal(), *q.GetImaginary())


def set_xform(prim, T: np.ndarray) -> None:
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    R = T[:3, :3]
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*T[:3, 3].tolist()))
    q = quat_from_R(R)
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q)


# ----------------------------------------------------------------------------- URDF 파싱
class Urdf:
    def __init__(self, path: str):
        self.root = ET.parse(path).getroot()
        self.links = {l.get("name"): l for l in self.root.findall("link")}
        self.joints = list(self.root.findall("joint"))
        self.materials = {}
        for m in self.root.iter("material"):
            c = m.find("color")
            if c is not None and m.get("name"):
                self.materials[m.get("name")] = [float(v) for v in c.get("rgba").split()]
        self.children: dict[str, list] = {}
        for j in self.joints:
            self.children.setdefault(j.find("parent").get("link"), []).append(j)

    def inertial(self, link: str):
        el = self.links[link].find("inertial")
        if el is None:
            return None
        m = float(el.find("mass").get("value"))
        I = el.find("inertia")
        g = lambda k: float(I.get(k, "0"))  # noqa: E731
        Ic = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]])
        return m, origin_tf(el), Ic


def combine_inertials(items):
    """[(m, T_link_in_body @ T_inertial, I_c)] -> (m, com, I_about_com(3x3)) — 평행축 정리."""
    M = sum(m for m, _, _ in items)
    com = sum(m * T[:3, 3] for m, T, _ in items) / M
    I = np.zeros((3, 3))
    for m, T, Ic in items:
        R = T[:3, :3]
        d = T[:3, 3] - com
        I += R @ Ic @ R.T + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return M, com, I


# ----------------------------------------------------------------------------- USD 생성
def make_preview_material(stage, path: str, rgb, emissive=None, roughness=0.6):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(emissive or (0, 0, 0))))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def make_physics_material(stage, path: str, mu_s: float, mu_d: float, combine: str):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(mu_s)
    api.CreateDynamicFrictionAttr(mu_d)
    api.CreateRestitutionAttr(0.0)
    apply_physx(mat.GetPrim(), "PhysxMaterialAPI", {
        "physxMaterial:frictionCombineMode": (Sdf.ValueTypeNames.Token, combine),
        "physxMaterial:restitutionCombineMode": (Sdf.ValueTypeNames.Token, "min"),
    })
    return mat


def add_geom(stage, parent_path: str, name: str, geom_el, T: np.ndarray, collision: bool):
    g = list(geom_el)[0]
    path = f"{parent_path}/{name}"
    if g.tag == "box":
        sx, sy, sz = (float(v) for v in g.get("size").split())
        prim = UsdGeom.Cube.Define(stage, path)
        prim.CreateSizeAttr(1.0)
        set_xform(prim.GetPrim(), T)
        UsdGeom.Xformable(prim).AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
        prim.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
    elif g.tag == "cylinder":
        r, h = float(g.get("radius")), float(g.get("length"))
        prim = UsdGeom.Cylinder.Define(stage, path)
        prim.CreateRadiusAttr(r)
        prim.CreateHeightAttr(h)
        prim.CreateAxisAttr("Z")
        prim.CreateExtentAttr([(-r, -r, -h / 2), (r, r, h / 2)])
        set_xform(prim.GetPrim(), T)
    elif g.tag == "sphere":
        r = float(g.get("radius"))
        prim = UsdGeom.Sphere.Define(stage, path)
        prim.CreateRadiusAttr(r)
        prim.CreateExtentAttr([(-r, -r, -r), (r, r, r)])
        set_xform(prim.GetPrim(), T)
    else:
        raise ValueError(f"지원하지 않는 형상: {g.tag}")
    if collision:
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)  # 보이지 않는 충돌 형상
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    return prim


def build(urdf_path: str, params_path: str, out_path: str) -> str:
    P = yaml.safe_load(open(params_path, encoding="utf-8"))
    U = Urdf(urdf_path)

    stage = Usd.Stage.CreateNew(out_path) if not os.path.exists(out_path) else Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(1000000)
    stage.SetTimeCodesPerSecond(60)
    root = UsdGeom.Xform.Define(stage, ROBOT)
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetMetadata("kind", "component")

    # ---- 재질 ----
    looks = f"{ROBOT}/Looks"
    UsdGeom.Scope.Define(stage, looks)
    vis_mats = {}
    for name, rgba in U.materials.items():
        mpath = f"{looks}/{name}"
        if name == "led_off":
            continue
        vis_mats[name] = make_preview_material(stage, mpath, rgba[:3])
    led_mat = make_preview_material(stage, f"{looks}/led_material", (0.25, 0.25, 0.25), emissive=(0, 0, 0), roughness=0.3)
    w = P["wheel"]
    wheel_pm = make_physics_material(stage, f"{looks}/wheel_physics", w["friction_static"], w["friction_dynamic"], "max")
    mu_c = float(P["caster"].get("friction", 0.1))
    caster_pm = make_physics_material(stage, f"{looks}/caster_physics", mu_c, mu_c, "min")

    # ---- 링크를 강체로 묶기 (fixed joint 병합) ----
    # body 이름 -> [(link, T_link_in_body)]
    bodies: dict[str, list] = {"base_link": [("base_link", np.eye(4))]}
    revolute = []

    def walk(link: str, body: str, T_body: np.ndarray):
        for j in U.children.get(link, []):
            child = j.find("child").get("link")
            Tj = T_body @ origin_tf(j)
            if j.get("type") == "fixed":
                bodies[body].append((child, Tj))
                walk(child, body, Tj)
            elif j.get("type") in ("continuous", "revolute"):
                bodies[child] = [(child, np.eye(4))]
                revolute.append((j, body, Tj))
                walk(child, child, np.eye(4))
            else:
                raise ValueError(j.get("type"))

    walk("base_link", "base_link", np.eye(4))
    r_wheel = float(P["wheel"]["radius"])
    T_root_base = np.eye(4)
    T_root_base[2, 3] = r_wheel  # base_footprint(지면) -> base_link
    body_world = {"base_link": T_root_base}
    for j, parent_body, Tj in revolute:
        body_world[j.find("child").get("link")] = body_world[parent_body] @ Tj

    for body, members in bodies.items():
        bpath = f"{ROBOT}/{body}"
        bprim = UsdGeom.Xform.Define(stage, bpath).GetPrim()
        set_xform(bprim, body_world[body])
        UsdPhysics.RigidBodyAPI.Apply(bprim)
        # 질량·관성 합성
        items = []
        for link, T in members:
            inn = U.inertial(link)
            if inn is not None:
                m, Ti, Ic = inn
                items.append((m, T @ Ti, Ic))
        M, com, I = combine_inertials(items)
        evals, evecs = np.linalg.eigh(I)
        if np.linalg.det(evecs) < 0:
            evecs[:, 0] *= -1
        mapi = UsdPhysics.MassAPI.Apply(bprim)
        mapi.CreateMassAttr(float(M))
        mapi.CreateCenterOfMassAttr(Gf.Vec3f(*com.tolist()))
        mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(*evals.tolist()))
        mapi.CreatePrincipalAxesAttr(quat_from_R(evecs))
        bprim.SetCustomDataByKey("duckie:mass_kg", float(M))
        # 형상
        for link, T in members:
            lel = U.links[link]
            lpath = bpath if link == body else f"{bpath}/{link}"
            if link != body:
                lprim = UsdGeom.Xform.Define(stage, lpath).GetPrim()
                set_xform(lprim, T)
            for k, v in enumerate(lel.findall("visual")):
                name = (v.get("name") or f"visual_{k}")
                gp = add_geom(stage, lpath, f"{name}_vis" if not name.endswith("_vis") else name, v.find("geometry"),
                              origin_tf(v), collision=False)
                mel = v.find("material")
                mname = mel.get("name") if mel is not None else None
                if mname == "led_off" or link.startswith("led_"):
                    UsdShade.MaterialBindingAPI.Apply(gp.GetPrim()).Bind(led_mat)
                    gp.GetPrim().SetCustomDataByKey("duckie:led", True)
                elif mname in vis_mats:
                    UsdShade.MaterialBindingAPI.Apply(gp.GetPrim()).Bind(vis_mats[mname])
            for k, c in enumerate(lel.findall("collision")):
                name = (c.get("name") or f"collision_{k}") + "_col"
                cp = add_geom(stage, lpath, name, c.find("geometry"), origin_tf(c), collision=True)
                pm = None
                if link.endswith("wheel_link"):
                    pm = wheel_pm
                elif link.startswith("caster"):
                    pm = caster_pm
                if pm is not None:
                    UsdShade.MaterialBindingAPI.Apply(cp.GetPrim()).Bind(
                        pm, UsdShade.Tokens.weakerThanDescendants, "physics")

    # ---- Articulation root ----
    base = stage.GetPrimAtPath(f"{ROBOT}/base_link")
    UsdPhysics.ArticulationRootAPI.Apply(base)
    apply_physx(base, "PhysxArticulationAPI", {
        "physxArticulation:enabledSelfCollisions": (Sdf.ValueTypeNames.Bool, False),
        "physxArticulation:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 16),
        "physxArticulation:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 1),
        "physxArticulation:sleepThreshold": (Sdf.ValueTypeNames.Float, 0.0),  # 정지 중 잠들어 명령을 무시하지 않도록
        "physxArticulation:stabilizationThreshold": (Sdf.ValueTypeNames.Float, 0.0),
    })

    # ---- 바퀴 관절 + 속도 드라이브 ----
    UsdGeom.Scope.Define(stage, f"{ROBOT}/joints")
    for j, parent_body, Tj in revolute:
        jname = j.get("name")
        child = j.find("child").get("link")
        jp = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/joints/{jname}")
        jp.CreateBody0Rel().SetTargets([f"{ROBOT}/{parent_body}"])
        jp.CreateBody1Rel().SetTargets([f"{ROBOT}/{child}"])
        jp.CreateLocalPos0Attr(Gf.Vec3f(*Tj[:3, 3].tolist()))
        jp.CreateLocalRot0Attr(quat_from_R(Tj[:3, :3]))
        jp.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        jp.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        axis = [float(v) for v in j.find("axis").get("xyz").split()]
        assert axis == [0.0, 1.0, 0.0], "바퀴 축은 +y 로 가정"
        jp.CreateAxisAttr("Y")
        drive = UsdPhysics.DriveAPI.Apply(jp.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(0.0)                       # 위치 제어 없음 -> 순수 속도 제어
        drive.CreateDampingAttr(float(w["drive_damping"]))   # N·m/(deg/s)
        drive.CreateMaxForceAttr(float(w["max_torque"]))     # N·m
        drive.CreateTargetVelocityAttr(0.0)                  # deg/s
        apply_physx(jp.GetPrim(), "PhysxJointAPI", {
            "physxJoint:maxJointVelocity": (Sdf.ValueTypeNames.Float, math.degrees(1.5 * float(w["max_speed"]))),
            "physxJoint:jointFriction": (Sdf.ValueTypeNames.Float, 0.0),
        })

    # ---- 전방 카메라 ----
    cam = P["camera"]
    cam_link_path = f"{ROBOT}/base_link/camera_link"
    cprim = UsdGeom.Camera.Define(stage, f"{cam_link_path}/front_camera")
    # camera_link(x 전방, z 위) 기준 USD 카메라(-Z 시선, +Y 위) 자세: 행 = 카메라 축의 부모 좌표
    R = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]], dtype=float).T  # 열 = 카메라 X, Y, Z 축
    T = np.eye(4)
    T[:3, :3] = R
    set_xform(cprim.GetPrim(), T)
    ha = 20.955
    f = (ha / 2.0) / math.tan(math.radians(cam["hfov_deg"]) / 2.0)
    cprim.CreateHorizontalApertureAttr(ha)
    cprim.CreateVerticalApertureAttr(ha * cam["height"] / cam["width"])
    cprim.CreateFocalLengthAttr(f)
    cprim.CreateProjectionAttr("perspective")
    cprim.CreateClippingRangeAttr(Gf.Vec2f(0.005, 50.0))
    cprim.GetPrim().SetCustomDataByKey("duckie:resolution", Gf.Vec2i(cam["width"], cam["height"]))

    # ---- 저장 ----
    stage.GetRootLayer().documentation = (
        "Duckiebot (Part A) — generated by isaac/urdf_to_usd.py from duckiebot.urdf. Do not edit by hand.")
    if os.path.exists(out_path):
        stage.GetRootLayer().Export(out_path)
    else:
        stage.GetRootLayer().Save()
    return out_path


def report(out_path: str) -> None:
    st = Usd.Stage.Open(out_path)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    bb = cache.ComputeWorldBound(st.GetPrimAtPath(ROBOT)).ComputeAlignedRange()
    mn, mx = bb.GetMin(), bb.GetMax()
    total = 0.0
    for p in st.Traverse():
        if p.HasAPI(UsdPhysics.MassAPI) and p.HasAPI(UsdPhysics.RigidBodyAPI):
            m = UsdPhysics.MassAPI(p).GetMassAttr().Get()
            total += m
            print(f"  강체 {p.GetPath()}: mass={m:.4f} kg, com={UsdPhysics.MassAPI(p).GetCenterOfMassAttr().Get()}")
    print(f"  전체 질량 {total:.3f} kg")
    print(f"  시각 형상 경계: x[{mn[0]:.3f}, {mx[0]:.3f}] y[{mn[1]:.3f}, {mx[1]:.3f}] z[{mn[2]:.4f}, {mx[2]:.4f}] m"
          f"  -> 높이 {100 * (mx[2] - mn[2]):.2f} cm")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--params", default=DEFAULT_PARAMS)
    ap.add_argument("--out", default=DEFAULT_OUT)
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    print("변환:", build(a.urdf, a.params, a.out))
    report(a.out)
