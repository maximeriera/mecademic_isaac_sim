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


def working_range(chain: UsdChain, cap=math.pi):
    """Joint ranges for sampling and sweeps, capped at +-cap: joint_6 spans +-36,000 deg (100 turns), and
    beyond one turn a sample shows nothing new."""
    return [(name, max(lo, -cap), min(hi, cap)) for name, lo, hi in limits(chain)]


def sample_configs(chain: UsdChain, n: int, seed: int, margin: float) -> list[dict]:
    """q = 0 first, then uniform samples in the inner (1 - 2*margin) of each range (rad)."""
    rng = np.random.default_rng(seed)
    out = [{name: 0.0 for name, _, _ in limits(chain)}]
    for _ in range(n - 1):
        q = {}
        for name, lo, hi in working_range(chain):
            pad = (hi - lo) * margin
            q[name] = float(rng.uniform(lo + pad, hi - pad))
        out.append(q)
    return out


def sweep_configs(chain: UsdChain, fps: float, seconds_per_joint: float, amplitude_frac: float) -> list[dict]:
    """Each joint in turn: 0 -> +a -> -a -> 0 (one sine period), others at 0."""
    n = max(2, int(round(fps * seconds_per_joint)))
    zero = {name: 0.0 for name, _, _ in limits(chain)}
    frames = []
    for name, lo, hi in working_range(chain):
        a = amplitude_frac * min(abs(lo), abs(hi))
        for k in range(n):
            q = dict(zero)
            q[name] = a * math.sin(2 * math.pi * k / n)
            frames.append(q)
    return frames


def outside_limits(chain: UsdChain, q: dict, tol=1e-9) -> list[str]:
    return [f"{n}={math.degrees(q[n]):.2f} deg not in [{math.degrees(lo):.2f}, {math.degrees(hi):.2f}]"
            for n, lo, hi in limits(chain) if not (lo - tol <= q.get(n, 0.0) <= hi + tol)]


def quintic(q0: np.ndarray, q1: np.ndarray, duration: float, t: float):
    """Rest-to-rest quintic: position, velocity and acceleration at t. Peak velocity = 1.875 * |q1 - q0| / duration."""
    s = min(max(t / duration, 0.0), 1.0)
    p = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
    v = (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / duration
    a = (60 * s - 180 * s ** 2 + 120 * s ** 3) / duration ** 2
    return q0 + (q1 - q0) * p, (q1 - q0) * v, (q1 - q0) * a


# ------------------------------------------------------------------ rigid-body model (CPU reference for PhysX)

def body_inertials(stage: Usd.Stage) -> dict:
    """{body path: (mass kg, CoM in the body frame, 3x3 inertia about the CoM in the body frame)} from MassAPI."""
    out = {}
    for p in robot_prims(stage):
        if not (p.HasAPI(UsdPhysics.RigidBodyAPI) and p.HasAPI(UsdPhysics.MassAPI)):
            continue
        m = UsdPhysics.MassAPI(p)
        mass = m.GetMassAttr().Get()
        if not mass:
            continue
        com = np.array(m.GetCenterOfMassAttr().Get() or (0, 0, 0), float)
        d = np.array(m.GetDiagonalInertiaAttr().Get() or (0, 0, 0), float)
        qa = m.GetPrincipalAxesAttr().Get()
        R = (quat_matrix(qa.GetReal(), *qa.GetImaginary()) if qa is not None else np.eye(3))
        out[p.GetPath()] = (float(mass), com, R @ np.diag(d) @ R.T)
    return out


def quat_matrix(w, x, y, z) -> np.ndarray:
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def joint_dynamics(chain: UsdChain, inertials: dict, q: dict, g=9.81) -> dict:
    """Per movable joint at configuration q: the torque that holds the arm against gravity (N m, + about the joint
    axis) and the joint-space inertia diagonal (kg m^2: the subtree's inertia about the joint axis, the inertia a
    drive on that joint sees when the others are held). Revolute joints only; everything from the USD."""
    W = chain.body_poses(q)
    children: dict = {}
    for name, b0, b1, *_ in chain.joints:
        children.setdefault(b0, []).append(b1)

    def subtree(b):
        out, stack = [], [b]
        while stack:
            x = stack.pop()
            out.append(x)
            stack += children.get(x, [])
        return out

    gvec = np.array([0.0, 0.0, -g])
    res = {}
    for name, b0, b1, T0, _, axis, *_ in chain.movable:
        F = (W[b0] if b0 is not None else np.eye(4)) @ T0          # joint frame; the axis is fixed in it
        p, a = F[:3, 3], F[:3, :3] @ np.asarray(axis, float)
        hold, inertia = 0.0, 0.0
        for b in subtree(b1):
            if b not in inertials:
                continue
            m, com, I = inertials[b]
            Rb, c = W[b][:3, :3], W[b][:3, :3] @ com + W[b][:3, 3]
            r = c - p
            hold -= float(a @ np.cross(r, m * gvec))                 # gravity torque about the axis, negated
            inertia += float(a @ (Rb @ I @ Rb.T) @ a) + m * float(np.dot(np.cross(a, r), np.cross(a, r)))
        res[name] = {"hold_Nm": hold, "inertia_kgm2": inertia}
    return res


def add_drives(stage: Usd.Stage, max_force: dict | None = None, stiffness_per_deg: float = 0.0):
    """Angular position drives (force type) on every revolute joint; the runner sets the real gains through the
    tensor API. stiffness_per_deg: a known USD value to read back (tells the tensor API's units).
    max_force {joint: N m}: the drive torque limit (omitted: unlimited)."""
    names = []
    for p in robot_prims(stage):
        if p.IsA(UsdPhysics.RevoluteJoint):
            d = UsdPhysics.DriveAPI.Apply(p, "angular")
            d.CreateTypeAttr("force")
            d.CreateStiffnessAttr(float(stiffness_per_deg))
            d.CreateDampingAttr(0.0)
            d.CreateTargetPositionAttr(0.0)
            if max_force and p.GetName() in max_force:
                d.CreateMaxForceAttr(float(max_force[p.GetName()]))
            names.append(p.GetName())
    return names


def drive_gains(stage: Usd.Stage) -> dict:
    """{joint: (stiffness, damping)} per rad from the angular drives authored on the stage (USD is per degree)."""
    out = {}
    for p in robot_prims(stage):
        if p.IsA(UsdPhysics.RevoluteJoint) and p.HasAPI(UsdPhysics.DriveAPI, "angular"):
            d = UsdPhysics.DriveAPI(p, "angular")
            out[p.GetName()] = ((d.GetStiffnessAttr().Get() or 0.0) * 180 / math.pi,
                                (d.GetDampingAttr().Get() or 0.0) * 180 / math.pi)
    return out


def zero_drives(stage: Usd.Stage) -> int:
    """Stiffness and damping 0 on every authored drive: the joints move freely (passive tests)."""
    n = 0
    for p in robot_prims(stage):
        if p.IsA(UsdPhysics.Joint) and p.HasAPI(UsdPhysics.DriveAPI, "angular"):
            d = UsdPhysics.DriveAPI(p, "angular")
            d.CreateStiffnessAttr(0.0)
            d.CreateDampingAttr(0.0)
            n += 1
    return n


def rotation_quat_wxyz(R: np.ndarray) -> tuple:
    """Proper rotation matrix -> unit quaternion (w, x, y, z)."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    n = math.sqrt(sum(x * x for x in q))
    return tuple(float(x) / n for x in q)


def add_payload(stage: Usd.Stage, chain: UsdChain, mass: float, offset_m=(0.0, 0.0, 0.0), radius_m=0.0,
                height_m=0.0) -> dict:
    """Merge a payload into the flange body's MassAPI: a uniform solid cylinder of `mass` kg on the flange z axis,
    centred at `offset_m` in the flange frame (radius/height 0: a point mass). A test scenario, not robot data.
    Mass, centre of mass and the inertia about it (parallel axis) are recomputed and re-diagonalised. Returns the
    new body inertial for the record."""
    if mass <= 0:
        return {}
    body = stage.GetPrimAtPath(chain.frame_body)
    m0, c0, I0 = body_inertials(stage)[chain.frame_body]
    cp = (chain.T_body_frame @ np.array([*offset_m, 1.0]))[:3]          # payload position in the body frame
    M = m0 + mass
    c = (m0 * c0 + mass * cp) / M

    def shift(m, d):
        return m * (float(d @ d) * np.eye(3) - np.outer(d, d))

    Rb = chain.T_body_frame[:3, :3]
    r, h = float(radius_m), float(height_m)
    Ip = np.diag([mass * (3 * r * r + h * h) / 12, mass * (3 * r * r + h * h) / 12, mass * r * r / 2])
    I = I0 + shift(m0, c0 - c) + Rb @ Ip @ Rb.T + shift(mass, cp - c)
    w, V = np.linalg.eigh(I)
    if np.linalg.det(V) < 0:
        V[:, 2] *= -1
    qa = rotation_quat_wxyz(V)
    api = UsdPhysics.MassAPI(body)
    api.CreateMassAttr(float(M))
    api.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, c)))
    api.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, np.maximum(w, 0.0))))
    api.CreatePrincipalAxesAttr(Gf.Quatf(qa[0], Gf.Vec3f(*qa[1:])))
    return {"body": str(chain.frame_body), "payload_kg": mass, "payload_offset_m": list(map(float, offset_m)),
            "payload_radius_m": r, "payload_height_m": h,
            "mass_kg": float(M), "com_m": [round(float(x), 6) for x in c],
            "inertia_diag_kgm2": [float(f"{x:.6g}") for x in w]}


def add_payload_visual(stage: Usd.Stage, chain: UsdChain, offset_m, radius_m, height_m, path_name="Payload"):
    """A dark cylinder on the flange axis where add_payload puts the mass (render only; no physics)."""
    if not radius_m or not height_m:
        return None
    cyl = UsdGeom.Cylinder.Define(stage, chain.frame.GetPath().AppendChild(path_name))
    cyl.CreateAxisAttr("Z")
    cyl.CreateRadiusAttr(float(radius_m))
    cyl.CreateHeightAttr(float(height_m))
    cyl.CreateExtentAttr([(-radius_m, -radius_m, -height_m / 2), (radius_m, radius_m, height_m / 2)])
    UsdGeom.Xformable(cyl).AddTranslateOp().Set(Gf.Vec3d(*map(float, offset_m)))
    mat = UsdShade.Material.Define(stage, "/World/Looks/Payload")
    sh = UsdShade.Shader.Define(stage, "/World/Looks/Payload/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.08, 0.09, 0.1))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(cyl.GetPrim()).Bind(mat)
    return cyl.GetPrim()


def set_gravity_enabled(stage: Usd.Stage, enabled: bool):
    """Per-body gravity switch (PhysxRigidBodyAPI disableGravity) on every robot body."""
    for p in robot_prims(stage):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            p.AddAppliedSchema("PhysxRigidBodyAPI")
            p.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(not enabled)


def set_joint_limits_deg(stage: Usd.Stage, joint: str, lo: float, hi: float):
    prim, _ = joint_attr(stage, joint, "physics:lowerLimit")
    j = UsdPhysics.RevoluteJoint(prim)
    j.CreateLowerLimitAttr(float(lo))
    j.CreateUpperLimitAttr(float(hi))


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


LIGHTS = "/World/Lights"
LOOK_AT = (0.0, 0.0, 0.25)                          # softboxes aim here: roughly the middle of a desktop arm

# Scene lighting presets: look choices, not data about the robot. Metal (the aluminium links) shows what it
# reflects, so a uniform bright dome renders it flat white (GPU session 1); "studio" gives it softboxes to
# reflect against a dimmer dome. Each light: (kind, intensity, extra). Rect lights: (eye xyz, w, h).
LIGHTING = {
    "flat": [                                        # session 1 setup, kept for comparison
        ("dome", 600.0, None),
        ("distant", 2500.0, (-45.0, 0.0, 35.0)),
    ],
    "studio": [
        ("dome", 150.0, None),
        ("distant", 1200.0, (-45.0, 0.0, 35.0)),     # shadows on the ground
        ("rect", 4000.0, ((0.4, -1.3, 1.1), 1.0, 0.6)),     # key softbox, camera side
        ("rect", 2500.0, ((-1.1, 0.7, 0.9), 1.0, 0.6)),     # rim softbox, behind
        ("rect", 1500.0, ((0.0, 0.0, 1.5), 1.2, 1.2)),      # top panel
    ],
    "studio_dark": [                                 # same softboxes, darker surroundings: more contrast
        ("dome", 40.0, None),
        ("distant", 800.0, (-45.0, 0.0, 35.0)),
        ("rect", 4000.0, ((0.4, -1.3, 1.1), 1.0, 0.6)),
        ("rect", 2500.0, ((-1.1, 0.7, 0.9), 1.0, 0.6)),
        ("rect", 1500.0, ((0.0, 0.0, 1.5), 1.2, 1.2)),
    ],
}


def _look_at(xf: UsdGeom.Xformable, eye, target):
    """Point the prim's -Z axis (cameras and rect lights) from eye at target, Z up."""
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, target)), Gf.Vec3d(0, 0, 1))
    xf.MakeMatrixXform().Set(view.GetInverse())


def set_lighting(stage: Usd.Stage, preset: str):
    """Replace every light under /World/Lights with the preset's."""
    if preset not in LIGHTING:
        raise ValueError(f"unknown lighting preset {preset!r}; known: {sorted(LIGHTING)}")
    stage.RemovePrim(LIGHTS)
    UsdGeom.Scope.Define(stage, LIGHTS)
    for i, (kind, intensity, extra) in enumerate(LIGHTING[preset]):
        path = f"{LIGHTS}/{kind}_{i}"
        if kind == "dome":
            light = UsdLux.DomeLight.Define(stage, path)
        elif kind == "distant":
            light = UsdLux.DistantLight.Define(stage, path)
            light.CreateAngleAttr(2.0)
            UsdGeom.Xformable(light).AddRotateXYZOp().Set(Gf.Vec3f(*extra))
        else:
            eye, w, h = extra
            light = UsdLux.RectLight.Define(stage, path)
            light.CreateWidthAttr(float(w))
            light.CreateHeightAttr(float(h))
            _look_at(UsdGeom.Xformable(light), eye, LOOK_AT)
            # RTX: lit and reflected, but not drawn as a white card when one is in view
            light.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)
        light.CreateIntensityAttr(float(intensity))


def add_render_scene(stage: Usd.Stage, lighting: str = "studio"):
    """Ground plus a lighting preset (see LIGHTING)."""
    set_lighting(stage, lighting)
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


def visual_points(stage: Usd.Stage, per_mesh=4000):
    """(prim, local points) for the robot's visible geometry: mesh vertices (at most per_mesh each) and the extent
    corners of other gprims (e.g. the payload cylinder from add_payload_visual, which session 4 clipped)."""
    out = []
    for q in robot_prims(stage):
        if (not q.IsA(UsdGeom.Gprim) or UsdGeom.Imageable(q).ComputePurpose() == UsdGeom.Tokens.guide
                or q.HasAPI(UsdPhysics.CollisionAPI)):
            continue
        if q.IsA(UsdGeom.Mesh):
            P = np.asarray(UsdGeom.Mesh(q).GetPointsAttr().Get() or [], float).reshape(-1, 3)
            P = P[:: max(1, len(P) // per_mesh)]
        else:
            ext = UsdGeom.Boundable(q).GetExtentAttr().Get()
            P = (np.array([(x, y, z) for x in (ext[0][0], ext[1][0]) for y in (ext[0][1], ext[1][1])
                           for z in (ext[0][2], ext[1][2])], float) if ext else np.zeros((0, 3)))
        if len(P):
            out.append((q, P))
    return out


def frame_camera(stage: Usd.Stage, chain: UsdChain, configs: list[dict], resolution, direction=(1.0, -1.4, 0.7),
                 fill=0.85):
    """Fixed camera that keeps the robot in view for every config.

    Fits the visual mesh vertices of every posed config in perspective: the tighter image axis spans `fill`
    of the frame and the target is shifted so the robot is centred. (A bounding sphere left the robot at
    ~40% of the frame height in session 1.)"""
    meshes = visual_points(stage)
    pts, lo, hi = [], np.full(3, np.inf), np.full(3, -np.inf)
    for q in configs:
        pose_robot(stage, chain, q)
        cache = UsdGeom.XformCache()
        for prim, L in meshes:
            M = gf_to_np(cache.GetLocalToWorldTransform(prim))
            pts.append(L @ M[:3, :3].T + M[:3, 3])
        a, b = robot_bbox(stage)
        lo, hi = np.minimum(lo, a), np.maximum(hi, b)
    P = np.concatenate(pts) if pts else np.array([lo, hi])
    w, h = resolution
    focal, hap = 24.0, 20.955                        # mm, USD camera defaults for the aperture
    vap = hap * h / w
    tan_u, tan_v = hap / 2 / focal * fill, vap / 2 / focal * fill
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)                           # target -> eye
    right = np.cross(-d, (0.0, 0.0, 1.0))
    right /= np.linalg.norm(right)
    up = np.cross(right, -d)
    def fit(target):
        R = P - target
        u, v, s = R @ right, R @ up, R @ d           # s: how far each corner sits towards the camera
        dist = float(np.max(s + np.maximum(np.abs(u) / tan_u, np.abs(v) / tan_v)))
        xu, xv = u / (dist - s), v / (dist - s)      # tangent-plane image coordinates
        return dist, (xu.max() + xu.min()) / 2, (xv.max() + xv.min()) / 2

    target = (lo + hi) / 2
    for _ in range(8):                               # re-centre in perspective; converges in a few passes
        dist, mu, mv = fit(target)
        if abs(mu) < 1e-4 * tan_u and abs(mv) < 1e-4 * tan_v:
            break
        target = target + right * mu * dist + up * mv * dist
    dist = fit(target)[0]
    eye = target + dist * d
    cam = UsdGeom.Camera.Define(stage, CAMERA)
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(hap)
    cam.CreateVerticalApertureAttr(vap)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    _look_at(UsdGeom.Xformable(cam), eye, target)
    return {"eye_m": [round(float(x), 4) for x in eye], "target_m": [round(float(x), 4) for x in target],
            "distance_m": round(dist, 4), "fill": fill,
            "bbox_min_m": lo.round(4).tolist(), "bbox_max_m": hi.round(4).tolist()}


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
