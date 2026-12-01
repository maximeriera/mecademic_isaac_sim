"""Scene helpers shared by the GPU runner and its CPU dry run (pxr + numpy only, no Isaac Sim imports).

Inside Isaac Sim, import this module only after SimulationApp has started (pxr comes from Kit).
Everything authored here goes on the scene's root layer; the asset files are never modified.
"""

from __future__ import annotations

import math
import struct
import zlib

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from fk import UsdChain, gf_to_np, rot_err_deg

ROBOT = "/World/Robot"
CAMERA = "/World/Camera"


# ------------------------------------------------------------------ stage

def setup_stage(stage: Usd.Stage, asset_usd: str) -> Usd.Prim:
    """Z-up metre stage with the asset referenced (default prim) at /World/Robot, identity pose."""
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    robot = stage.DefinePrim(ROBOT, "Xform")
    robot.GetReferences().AddReference(asset_usd)
    return robot


def add_physics_scene(stage: Usd.Stage, hz: float, gravity: float) -> Usd.Prim:
    """CPU PhysX scene (the numpy tensor frontend needs CPU simulation), fixed step 1/hz."""
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(float(gravity))
    p = scene.GetPrim()
    p.AddAppliedSchema("PhysxSceneAPI")
    p.CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(int(hz))
    p.CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(False)
    p.CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token).Set("MBP")
    return p


def robot_prims(stage: Usd.Stage):
    return [p for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT))]


def root_schemas(prim: Usd.Prim) -> list[str]:
    """Articulation-root API names on the prim, read from the composed apiSchemas list itself.

    Prim.GetAppliedSchemas()/HasAPI only know schemas registered in this process: plain pxr drops
    NewtonArticulationRootAPI, while Isaac Sim 6.2 registers it and counts the prim as an articulation root
    (GPU session 1: two roots, every physics task failed). Reading the raw names makes both agree."""
    op = prim.GetMetadata("apiSchemas")
    return [n for n in (op.ApplyOperations([]) if op else []) if n.endswith("ArticulationRootAPI")]


def articulation_root(stage: Usd.Stage) -> Usd.Prim:
    roots = [p for p in robot_prims(stage) if root_schemas(p)]
    if len(roots) != 1:
        found = {str(p.GetPath()): root_schemas(p) for p in roots}
        raise RuntimeError(f"expected one articulation root under {ROBOT}, found {len(roots)}: {found}")
    return roots[0]


def fixed_base_by_layout(stage: Usd.Stage) -> bool:
    """True if the USD layout makes a fixed-base articulation in PhysX: the root API is on a non-body ancestor
    and a FixedJoint ties a body under it to the world (see build_asset.fix_base_articulation)."""
    root = articulation_root(stage)
    if root.HasAPI(UsdPhysics.RigidBodyAPI):
        return False
    prefix = str(root.GetPath()) + "/"
    for p in robot_prims(stage):
        if p.IsA(UsdPhysics.FixedJoint):
            j = UsdPhysics.Joint(p)
            b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
            world0 = not b0 or not stage.GetPrimAtPath(b0[0]).HasAPI(UsdPhysics.RigidBodyAPI)
            if world0 and b1 and str(b1[0]).startswith(prefix):
                return True
    return False


def set_self_collisions(stage: Usd.Stage, enabled: bool):
    root = articulation_root(stage)
    root.AddAppliedSchema("PhysxArticulationAPI")
    root.CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(bool(enabled))


def disable_physics(stage: Usd.Stage):
    """Make the robot inert for render-only scenes: static bodies, disabled joints, no articulation."""
    for p in robot_prims(stage):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
        for name in root_schemas(p):
            p.RemoveAppliedSchema(name)
        if p.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(p).CreateJointEnabledAttr(False)


def joint_attr(stage: Usd.Stage, joint: str, attr: str):
    hits = [p for p in robot_prims(stage) if p.GetName() == joint and p.IsA(UsdPhysics.Joint)]
    if len(hits) != 1:
        raise RuntimeError(f"expected one joint {joint}, found {len(hits)}")
    a = hits[0].GetAttribute(attr)
    return hits[0], (a.Get() if a and a.HasAuthoredValue() else None)


def bodies_without_mass(stage: Usd.Stage) -> list[str]:
    return [p.GetName() for p in robot_prims(stage)
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and not p.HasAPI(UsdPhysics.MassAPI)]


def drive_count(stage: Usd.Stage) -> int:
    return sum(1 for p in robot_prims(stage) for s in p.GetAppliedSchemas() if s.startswith("PhysicsDriveAPI"))


# ------------------------------------------------------------------ joint configurations

def limits(chain: UsdChain):
    return [(name, lo, hi) for name, *_, lo, hi in chain.movable]


def sample_configs(chain: UsdChain, n: int, seed: int, margin: float) -> list[dict]:
    """q = 0 first, then uniform samples in the inner (1 - 2*margin) of each range (rad)."""
    rng = np.random.default_rng(seed)
    out = [{name: 0.0 for name, _, _ in limits(chain)}]
    for _ in range(n - 1):
        q = {}
        for name, lo, hi in limits(chain):
            pad = (hi - lo) * margin
            q[name] = float(rng.uniform(lo + pad, hi - pad))
        out.append(q)
    return out


def sweep_configs(chain: UsdChain, fps: float, seconds_per_joint: float, amplitude_frac: float) -> list[dict]:
    """Each joint in turn: 0 -> +a -> -a -> 0 (one sine period), others at 0."""
    n = max(2, int(round(fps * seconds_per_joint)))
    zero = {name: 0.0 for name, _, _ in limits(chain)}
    frames = []
    for name, lo, hi in limits(chain):
        a = amplitude_frac * min(abs(lo), abs(hi))
        for k in range(n):
            q = dict(zero)
            q[name] = a * math.sin(2 * math.pi * k / n)
            frames.append(q)
    return frames


def outside_limits(chain: UsdChain, q: dict, tol=1e-9) -> list[str]:
    return [f"{n}={math.degrees(q[n]):.2f} deg not in [{math.degrees(lo):.2f}, {math.degrees(hi):.2f}]"
            for n, lo, hi in limits(chain) if not (lo - tol <= q.get(n, 0.0) <= hi + tol)]


# ------------------------------------------------------------------ kinematic posing (render scenes)

def pose_robot(stage: Usd.Stage, chain: UsdChain, q: dict) -> dict:
    """Author every rigid body's local transform so the bodies sit at the FK pose for q.

    Bodies are nested in the asset (link_n under link_n-1), so each local transform is taken
    relative to the parent's posed world transform. Returns {body path: world 4x4}.
    """
    W = {path: M for path, M in chain.body_poses(q).items()
         if stage.GetPrimAtPath(path).HasAPI(UsdPhysics.RigidBodyAPI)}
    cache = UsdGeom.XformCache()
    for path in sorted(W, key=lambda p: p.pathElementCount):
        prim = stage.GetPrimAtPath(path)
        parent = prim.GetParent()
        Pw = W.get(parent.GetPath())
        if Pw is None:
            Pw = gf_to_np(cache.GetLocalToWorldTransform(parent))
        local = np.linalg.inv(Pw) @ W[path]
        UsdGeom.Xformable(prim).MakeMatrixXform().Set(Gf.Matrix4d(local.T.tolist()))
    return W


def pose_error(stage: Usd.Stage, W: dict) -> tuple[float, float]:
    """Max position (m) / rotation (deg) error between the composed body transforms and W."""
    cache = UsdGeom.XformCache()
    ep = er = 0.0
    for path, M in W.items():
        A = gf_to_np(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)))
        ep = max(ep, float(np.linalg.norm(A[:3, 3] - M[:3, 3])))
        er = max(er, rot_err_deg(A[:3, :3], M[:3, :3]))
    return ep, er


# ------------------------------------------------------------------ render scene

def robot_bbox(stage: Usd.Stage):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(ROBOT)).ComputeAlignedRange()
    return np.array(r.GetMin()), np.array(r.GetMax())


def add_render_scene(stage: Usd.Stage):
    """Ground, dome + key light. Scene choices for a neutral look, not data about the robot."""
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(600.0)
    key = UsdLux.DistantLight.Define(stage, "/World/Lights/Key")
    key.CreateIntensityAttr(2500.0)
    key.CreateAngleAttr(2.0)
    UsdGeom.Xformable(key).AddRotateXYZOp().Set(Gf.Vec3f(-45.0, 0.0, 35.0))

    s, z = 1.5, -1e-4                               # 3 x 3 m ground, just under the base
    ground = UsdGeom.Mesh.Define(stage, "/World/Ground")
    ground.CreatePointsAttr([(-s, -s, z), (s, -s, z), (s, s, z), (-s, s, z)])
    ground.CreateFaceVertexCountsAttr([4])
    ground.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    ground.CreateNormalsAttr([(0, 0, 1)] * 4)
    ground.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    ground.CreateExtentAttr([(-s, -s, z), (s, s, z)])
    mat = UsdShade.Material.Define(stage, "/World/Looks/Ground")
    sh = UsdShade.Shader.Define(stage, "/World/Looks/Ground/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.35, 0.35, 0.37))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(ground.GetPrim()).Bind(mat)


def frame_camera(stage: Usd.Stage, chain: UsdChain, configs: list[dict], resolution, direction=(1.0, -1.4, 0.7)):
    """Fixed camera that keeps the robot in view for every config (union of posed bounding boxes)."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for q in configs:
        pose_robot(stage, chain, q)
        a, b = robot_bbox(stage)
        lo, hi = np.minimum(lo, a), np.maximum(hi, b)
    center = (lo + hi) / 2
    radius = float(np.linalg.norm(hi - lo)) / 2
    w, h = resolution
    focal, hap = 24.0, 20.955                        # mm, USD camera defaults for the aperture
    vap = hap * h / w
    half_fov = min(math.atan(hap / 2 / focal), math.atan(vap / 2 / focal))
    dist = radius / math.sin(half_fov) * 1.05
    d = np.asarray(direction, float)
    eye = center + dist * d / np.linalg.norm(d)
    cam = UsdGeom.Camera.Define(stage, CAMERA)
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(hap)
    cam.CreateVerticalApertureAttr(vap)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*center), Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(cam).MakeMatrixXform().Set(view.GetInverse())
    return {"eye_m": [round(float(x), 4) for x in eye], "target_m": [round(float(x), 4) for x in center],
            "radius_m": round(radius, 4), "bbox_min_m": lo.round(4).tolist(), "bbox_max_m": hi.round(4).tolist()}


# ------------------------------------------------------------------ images

def write_png(path, rgb: np.ndarray):
    """Minimal RGB8 PNG writer (no PIL dependency inside the container)."""
    rgb = np.ascontiguousarray(rgb[..., :3], dtype=np.uint8)
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def set_robot_visible(stage: Usd.Stage, visible: bool):
    img = UsdGeom.Imageable(stage.GetPrimAtPath(ROBOT))
    img.MakeVisible() if visible else img.MakeInvisible()


def image_stats(rgb: np.ndarray, background: np.ndarray) -> dict:
    """Robot-visibility check: share of pixels that differ from the same view rendered without the robot."""
    img = rgb[..., :3].astype(np.float32)
    fg = float((np.abs(img - background[..., :3].astype(np.float32)).sum(axis=2) > 30).mean())
    std = float(img.std())
    return {"mean": round(float(img.mean()), 2), "std": round(std, 2), "robot_frac": round(fg, 4),
            "ok": bool(std > 3.0 and 0.005 < fg < 0.95)}
