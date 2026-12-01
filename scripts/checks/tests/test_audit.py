"""Synthetic-stage tests for audit.py (no external assets needed)."""

import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import audit  # noqa: E402


def _body(stage, path, mass=1.0, collider="cube"):
    xf = UsdGeom.Xform.Define(stage, path)
    UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
    if mass is not None:
        m = UsdPhysics.MassAPI.Apply(xf.GetPrim())
        m.CreateMassAttr(mass)
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(0.01, 0.01, 0.01))
        m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
        m.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
    vis = UsdGeom.Cube.Define(stage, f"{path}/visual")
    vis.CreateSizeAttr(0.1)
    if collider == "cube":
        c = UsdGeom.Cube.Define(stage, f"{path}/collider")
        c.CreatePurposeAttr("guide")
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    elif collider == "mesh":
        c = UsdGeom.Mesh.Define(stage, f"{path}/collider")
        c.CreatePointsAttr([(0, 0, 0), (1, 0, 0), (0, 1, 0)])
        c.CreatePurposeAttr("guide")
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return xf


def _make(tmp_path, *, mpu=1.0, mass1=1.0, limits=True, collider1="cube", name="joint_1", anchored_root=None,
          newton_on_base=False):
    """anchored_root: None (floating), "body" (root API on base_link + fixed joint to world, as converted)
    or "top" (root API on /robot, as build_asset.fix_base_articulation leaves it).
    newton_on_base: also apply NewtonArticulationRootAPI (unregistered in plain pxr) on base_link."""
    path = tmp_path / "robot.usda"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, mpu)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/robot")
    stage.SetDefaultPrim(root.GetPrim())
    base = _body(stage, "/robot/base_link")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim() if anchored_root == "top" else base.GetPrim())
    if newton_on_base:
        base.GetPrim().AddAppliedSchema("NewtonArticulationRootAPI")
    if anchored_root:
        fj = UsdPhysics.FixedJoint.Define(stage, "/robot/joints/world_to_base_link")
        fj.CreateBody0Rel().SetTargets(["/robot"])                # not a rigid body: the world
        fj.CreateBody1Rel().SetTargets(["/robot/base_link"])
    _body(stage, "/robot/base_link/link_1", mass=mass1, collider=collider1)
    UsdGeom.Xform.Define(stage, "/robot/base_link/link_1/flange")

    mat = UsdShade.Material.Define(stage, "/robot/Looks/grey")
    sh = UsdShade.Shader.Define(stage, "/robot/Looks/grey/surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(mat)

    j = UsdPhysics.RevoluteJoint.Define(stage, f"/robot/joints/{name}")
    j.CreateBody0Rel().SetTargets(["/robot/base_link"])
    j.CreateBody1Rel().SetTargets(["/robot/base_link/link_1"])
    j.CreateAxisAttr("Z")
    if limits:
        j.CreateLowerLimitAttr(-170.0)
        j.CreateUpperLimitAttr(170.0)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateMaxForceAttr(10.0)
    j.GetPrim().CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(150.0)
    stage.Save()
    return path


SPEC = {"datasheet": {"total_mass_kg": {"value": 2.0, "tolerance_rel": 0.05}},
        "expected": {"joints": ["joint_1"], "frames": ["base_link", "flange"]}}


def checks(rep, sev):
    return {(f.check, Path(f.prim).name) for f in rep.findings if f.severity == sev}


def test_clean_asset_has_no_errors(tmp_path):
    rep = audit.audit(_make(tmp_path), SPEC)
    assert rep.count("ERROR") == 0, rep.findings
    assert rep.summary["total_mass_kg"] == 2.0
    assert rep.summary["articulation_roots"] == {"/robot/base_link": ["PhysicsArticulationRootAPI"]}


def test_defects_are_flagged(tmp_path):
    rep = audit.audit(_make(tmp_path, mpu=0.01, mass1=None, limits=False, collider1="mesh", name="Axis1"), SPEC)
    errs = {c for c, _ in checks(rep, "ERROR")}
    assert {"units", "mass", "limits", "collision", "naming", "datasheet"} <= errs


def test_floating_root_on_anchored_base_is_an_error(tmp_path):
    rep = audit.audit(_make(tmp_path, anchored_root="body"), SPEC)
    assert ("articulation", "base_link") in checks(rep, "ERROR"), rep.findings


def test_root_on_common_ancestor_is_fixed_base(tmp_path):
    rep = audit.audit(_make(tmp_path, anchored_root="top"), SPEC)
    assert not any(f.check == "articulation" for f in rep.findings), rep.findings
    assert rep.summary["articulation_roots"] == {"/robot": ["PhysicsArticulationRootAPI"]}


def test_newton_root_left_on_base_counts_as_a_second_root(tmp_path):
    """GPU session 1 (Isaac Sim 6.2): Newton's root API stayed on base_link after the Physics one moved up,
    and Isaac found two articulation roots. Plain pxr HasAPI cannot see it; the audit must."""
    rep = audit.audit(_make(tmp_path, anchored_root="top", newton_on_base=True), SPEC)
    assert rep.summary["articulation_roots"] == {"/robot": ["PhysicsArticulationRootAPI"],
                                                 "/robot/base_link": ["NewtonArticulationRootAPI"]}
    assert ("articulation", "/") in {(f.check, f.prim) for f in rep.findings if f.severity == "ERROR"}, rep.findings


def test_missing_file(tmp_path):
    rep = audit.audit(tmp_path / "nope.usda")
    assert rep.count("ERROR") == 1


def test_unresolved_reference(tmp_path):
    p = _make(tmp_path)
    stage = Usd.Stage.Open(str(p))
    stage.GetPrimAtPath("/robot").GetReferences().AddReference("./missing.usda")
    stage.Save()
    rep = audit.audit(p, SPEC)
    assert any(f.check == "resolve" for f in rep.findings if f.severity == "ERROR")
