"""CPU audit of a robot/tool USD asset. No Isaac Sim, no GPU: usd-core only.

Checks
  1. Stage opens; every layer, payload, reference and texture resolves.
  2. Units: metersPerUnit == 1, kilogramsPerUnit == 1, upAxis == Z.
  3. Rigid bodies: mass > 0, diagonal inertia > 0 and physically valid, CoM authored.
  4. Joints: bodies resolve, axis authored, limits authored/finite/ordered, drive present.
  5. Articulation: exactly one articulation root (Physics, Newton or any other *ArticulationRootAPI).
  6. Collisions: every body has a collider; no mesh collider without approximation.
  7. Visual materials: every rendered gprim has a bound material, shader is UsdPreviewSurface.
  8. Total mass and bounding box vs datasheet (only when the spec provides sourced values).
  9. Naming: expected joints and frames (from the asset spec) exist.

Usage
  python scripts/checks/audit.py --spec sources/meca500/spec.yaml
  python scripts/checks/audit.py path/to/asset.usda [--spec spec.yaml] [--out results/checks/x]

Writes <out>/audit.md and <out>/audit.json. Exit code 1 if any ERROR, else 0.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdUtils

try:
    import yaml
except ImportError:  # spec is optional
    yaml = None

REPO = Path(__file__).resolve().parents[2]
ERROR, WARN, INFO = "ERROR", "WARN", "INFO"
LIMITED_JOINTS = (UsdPhysics.RevoluteJoint, UsdPhysics.PrismaticJoint)
VISUAL_POINT_BUDGET = 150_000  # default per asset (spec: visual_point_budget); repo-weight guideline


@dataclass
class Finding:
    severity: str
    check: str
    prim: str
    message: str


@dataclass
class Report:
    asset: str
    usd: str
    findings: list[Finding] = field(default_factory=list)
    bodies: list[dict] = field(default_factory=list)
    joints: list[dict] = field(default_factory=list)
    summary: dict = field(default_factory=dict)

    def add(self, severity, check, prim, message):
        self.findings.append(Finding(severity, check, str(prim), message))

    def count(self, severity):
        return sum(f.severity == severity for f in self.findings)


# ---------------------------------------------------------------- helpers

def all_prims(stage):
    """Every active prim, descending into instances."""
    return Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate))


def authored(attr):
    return bool(attr) and attr.HasAuthoredValue()


def owning_body(prim):
    p = prim
    while p and not p.IsPseudoRoot():
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            return p
        p = p.GetParent()
    return None


def custom_attr(prim, *names):
    for n in names:
        a = prim.GetAttribute(n)
        if authored(a):
            return n, a.Get()
    return None, None


# ---------------------------------------------------------------- checks

def check_dependencies(path: Path, rep: Report):
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(path)))
    rep.summary["layers"] = len(layers)
    rep.summary["external_assets"] = len(assets)
    for u in unresolved:
        rep.add(ERROR, "resolve", u, "unresolved asset path")
    for layer in layers:
        if not Path(layer.realPath or "").exists() and not layer.anonymous:
            rep.add(ERROR, "resolve", layer.identifier, "layer file missing on disk")


def check_stage_meta(stage, rep: Report):
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    up = UsdGeom.GetStageUpAxis(stage)
    kpu = UsdPhysics.GetStageKilogramsPerUnit(stage)
    rep.summary.update(metersPerUnit=mpu, kilogramsPerUnit=kpu, upAxis=up)
    if not math.isclose(mpu, 1.0):
        rep.add(ERROR, "units", "/", f"metersPerUnit = {mpu}, expected 1.0")
    if not math.isclose(kpu, 1.0):
        rep.add(ERROR, "units", "/", f"kilogramsPerUnit = {kpu}, expected 1.0")
    if up != UsdGeom.Tokens.z:
        rep.add(ERROR, "units", "/", f"upAxis = {up}, expected Z")
    if not stage.GetDefaultPrim():
        rep.add(ERROR, "stage", "/", "no defaultPrim")
    try:
        for err in stage.GetCompositionErrors():
            rep.add(ERROR, "compose", err.GetRootLayerStack() if hasattr(err, "GetRootLayerStack") else "/", str(err))
    except AttributeError:
        pass


def check_bodies(stage, rep: Report):
    total, mass_complete = 0.0, True
    for prim in all_prims(stage):
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        path = prim.GetPath()
        info = {"path": str(path), "name": prim.GetName()}
        if not prim.HasAPI(UsdPhysics.MassAPI):
            rep.add(ERROR, "mass", path, "rigid body has no MassAPI (mass/inertia left to PhysX density default)")
            info["mass"] = None
            mass_complete = False
            rep.bodies.append(info)
            continue
        m = UsdPhysics.MassAPI(prim)
        mass = m.GetMassAttr().Get() if authored(m.GetMassAttr()) else None
        dens = m.GetDensityAttr().Get() if authored(m.GetDensityAttr()) else None
        diag = m.GetDiagonalInertiaAttr().Get() if authored(m.GetDiagonalInertiaAttr()) else None
        com = m.GetCenterOfMassAttr().Get() if authored(m.GetCenterOfMassAttr()) else None
        axes = m.GetPrincipalAxesAttr().Get() if authored(m.GetPrincipalAxesAttr()) else None
        info.update(mass=mass, density=dens,
                    diagonal_inertia=list(diag) if diag is not None else None,
                    center_of_mass=list(com) if com is not None else None)
        rep.bodies.append(info)

        if mass is None or mass <= 0:
            mass_complete = False
            rep.add(ERROR, "mass", path, f"mass {'missing' if mass is None else f'= {mass}'}"
                    + (f" (density {dens} authored)" if dens else ""))
        else:
            total += mass
        if diag is None:
            rep.add(ERROR, "inertia", path, "diagonalInertia missing")
        else:
            d = sorted(float(x) for x in diag)
            if d[0] <= 0:
                rep.add(ERROR, "inertia", path, f"non-positive principal moment {tuple(diag)}")
            elif d[2] > d[0] + d[1] + 1e-12:
                rep.add(ERROR, "inertia", path, f"principal moments violate triangle inequality {tuple(diag)}")
        if com is None:
            rep.add(WARN, "inertia", path, "centerOfMass not authored (defaults to geometry centroid)")
        if diag is not None and axes is None:
            rep.add(WARN, "inertia", path, "principalAxes not authored (inertia assumed aligned with body frame)")
        elif axes is not None and not math.isclose(axes.GetLength(), 1.0, abs_tol=1e-3):
            rep.add(ERROR, "inertia", path, f"principalAxes not unit quaternion (|q| = {axes.GetLength():.4f})")
    rep.summary["rigid_bodies"] = len(rep.bodies)
    rep.summary["total_mass_kg"] = total
    rep.summary["mass_complete"] = mass_complete


def root_schemas(prim) -> list[str]:
    """Articulation-root API names from the composed apiSchemas list. HasAPI misses unregistered ones
    (NewtonArticulationRootAPI here), which Isaac Sim registers and counts as a second root."""
    op = prim.GetMetadata("apiSchemas")
    return [n for n in (op.ApplyOperations([]) if op else []) if n.endswith("ArticulationRootAPI")]


def check_joints(stage, rep: Report):
    roots = []
    for prim in all_prims(stage):
        if root_schemas(prim):
            roots.append(prim.GetPath())
        if not prim.IsA(UsdPhysics.Joint):
            continue
        path, j = prim.GetPath(), UsdPhysics.Joint(prim)
        jtype = prim.GetTypeName()
        info = {"path": str(path), "name": prim.GetName(), "type": jtype}
        for i, rel in enumerate((j.GetBody0Rel(), j.GetBody1Rel())):
            targets = rel.GetTargets()
            info[f"body{i}"] = str(targets[0]) if targets else None
            if not targets:
                if i == 1:
                    rep.add(ERROR, "joint", path, "body1 not set")
                continue
            tp = stage.GetPrimAtPath(targets[0])
            if not tp:
                rep.add(ERROR, "joint", path, f"body{i} target {targets[0]} does not exist")
            elif not tp.HasAPI(UsdPhysics.RigidBodyAPI):
                sev = INFO if i == 0 and jtype == "PhysicsFixedJoint" else WARN
                rep.add(sev, "joint", path, f"body{i} {targets[0]} is not a rigid body"
                        + (" (fixed to world)" if sev == INFO else ""))

        typed = next((T(prim) for T in LIMITED_JOINTS if prim.IsA(T)), None)
        if typed is not None:
            angular = prim.IsA(UsdPhysics.RevoluteJoint)
            unit = "deg" if angular else "m"
            axis_attr = typed.GetAxisAttr()
            info["axis"] = axis_attr.Get()
            if not authored(axis_attr):
                rep.add(ERROR, "joint", path, f"axis not authored (falls back to {axis_attr.Get()})")
            lo_a, hi_a = typed.GetLowerLimitAttr(), typed.GetUpperLimitAttr()
            lo = lo_a.Get() if authored(lo_a) else None
            hi = hi_a.Get() if authored(hi_a) else None
            info.update(lower=lo, upper=hi, unit=unit)
            if lo is None or hi is None:
                rep.add(ERROR, "limits", path, f"limits missing (lower={lo}, upper={hi})")
            elif not (math.isfinite(lo) and math.isfinite(hi)):
                rep.add(ERROR, "limits", path, f"non-finite limits ({lo}, {hi})")
            elif lo >= hi:
                rep.add(ERROR, "limits", path, f"lower >= upper ({lo}, {hi})")
            drive = "angular" if angular else "linear"
            info["drive"] = prim.HasAPI(UsdPhysics.DriveAPI, drive)
            if not info["drive"]:
                rep.add(WARN, "drive", path, f"no PhysicsDriveAPI:{drive} (stiffness/damping/maxForce untuned)")
            n, v = custom_attr(prim, "physxJoint:maxJointVelocity", "newton:velocityLimit", "urdf:limit:velocity")
            info["max_velocity"], info["max_velocity_attr"] = v, n
            if v is None:
                rep.add(WARN, "limits", path, "no velocity limit authored")
            elif n == "newton:velocityLimit":
                rep.add(WARN, "limits", path, f"velocity limit only as {n} = {v:.4g} "
                        f"{'deg/s' if angular else 'm/s'} (NewtonJointAPI); physxJoint:maxJointVelocity not set. "
                        "Verify in GPU session 1 which one Isaac Sim 6.2 applies")
            elif n.startswith("urdf:"):
                rep.add(WARN, "limits", path, f"velocity limit only as {n} = {v:.4g} (URDF metadata, "
                        f"{'rad/s' if angular else 'm/s'}); PhysX reads physxJoint:maxJointVelocity"
                        f"{' in deg/s' if angular else ''}")
            n, e = custom_attr(prim, f"drive:{drive}:physics:maxForce", "urdf:limit:effort")
            info["max_effort"], info["max_effort_attr"] = e, n
            if e is None:
                rep.add(WARN, "limits", path, "no effort limit authored")
            elif n.startswith("urdf:"):
                rep.add(WARN, "limits", path, f"effort limit only as {n} = {e:.4g}; not applied until a drive maxForce is set")
        rep.joints.append(info)
    rep.summary["joints"] = len(rep.joints)
    rep.summary["articulation_roots"] = {str(r): root_schemas(stage.GetPrimAtPath(r)) for r in roots}
    if any(j["type"] != "PhysicsFixedJoint" for j in rep.joints) and len(roots) != 1:
        rep.add(ERROR, "articulation", "/", f"expected 1 articulation root (any *ArticulationRootAPI), found "
                f"{len(roots)}: {rep.summary['articulation_roots']}")
    for r in roots:                                # see build_asset.fix_base_articulation
        root = stage.GetPrimAtPath(r)
        if root.HasAPI(UsdPhysics.RigidBodyAPI) and any(
                j["type"] == "PhysicsFixedJoint" and j["body1"] == str(r)
                and (j["body0"] is None or not stage.GetPrimAtPath(j["body0"]).HasAPI(UsdPhysics.RigidBodyAPI))
                for j in rep.joints):
            rep.add(ERROR, "articulation", r, "articulation root is the base rigid body, tied to the world by a "
                    "separate fixed joint: PhysX makes it floating-base and the base yields under load. Put "
                    "PhysicsArticulationRootAPI on a common ancestor of the body and the joint")


def check_collisions(stage, rep: Report):
    per_body: dict[str, int] = {b["path"]: 0 for b in rep.bodies}
    n = 0
    for prim in all_prims(stage):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        n += 1
        body = owning_body(prim)
        if body is None:
            rep.add(WARN, "collision", prim.GetPath(), "collider not under any rigid body (static)")
        else:
            per_body[str(body.GetPath())] = per_body.get(str(body.GetPath()), 0) + 1
        if prim.IsA(UsdGeom.Mesh):
            approx = "none"
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                approx = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
            if approx in ("none", None):
                pts = UsdGeom.Mesh(prim).GetPointsAttr().Get() or []
                rep.add(ERROR, "collision", prim.GetPath(),
                        f"triangle-mesh collider without approximation ({len(pts)} points); use primitive or convexHull")
    for body, c in per_body.items():
        if c == 0:
            rep.add(WARN, "collision", body, "rigid body has no collider")
    rep.summary["colliders"] = n


def subset_materials(prim) -> list:
    """Materials of a mesh bound only through materialBind GeomSubsets, if those subsets cover every
    face and each has a binding; else []. (A multi-material OBJ without a whole-mesh fallback.)"""
    if not prim.IsA(UsdGeom.Mesh):
        return []
    subsets = UsdShade.MaterialBindingAPI(prim).GetMaterialBindSubsets()
    n_faces = len(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or [])
    covered, mats = set(), []
    for s in subsets:
        m, _ = UsdShade.MaterialBindingAPI(s.GetPrim()).ComputeBoundMaterial()
        if not m:
            return []
        mats.append(m)
        covered.update(s.GetIndicesAttr().Get() or [])
    return mats if mats and len(covered) == n_faces else []


def check_materials(stage, rep: Report):
    unbound, non_preview, meshes, points = [], set(), 0, 0
    for prim in all_prims(stage):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        purpose = UsdGeom.Imageable(prim).ComputePurpose()
        if purpose not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        if prim.IsA(UsdGeom.Mesh):
            meshes += 1
            points += len(UsdGeom.Mesh(prim).GetPointsAttr().Get() or [])
        mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        mats = [mat] if mat else subset_materials(prim)
        if not mats:
            unbound.append(str(prim.GetPath()))
            continue
        for mat in mats:
            shader, _, _ = mat.ComputeSurfaceSource()
            sid = shader.GetIdAttr().Get() if shader else None
            if sid != "UsdPreviewSurface":
                non_preview.add(f"{mat.GetPath()} ({sid or 'no surface shader'})")
    for p in unbound:
        rep.add(WARN, "material", p, "visual gprim has no bound material")
    for m in sorted(non_preview):
        rep.add(WARN, "material", m, "surface shader is not UsdPreviewSurface")
    rep.summary.update(visual_meshes=meshes, visual_points=points,
                       unbound_visual_gprims=len(unbound))


def check_bbox(stage, rep: Report):
    root = stage.GetDefaultPrim()
    if not root:
        return None
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
                              useExtentsHint=False)
    rng = cache.ComputeWorldBound(root).ComputeAlignedRange()
    if rng.IsEmpty():
        rep.add(ERROR, "scale", root.GetPath(), "visual bounding box is empty")
        return None
    lo, hi = rng.GetMin(), rng.GetMax()
    size = [hi[i] - lo[i] for i in range(3)]
    rep.summary["bbox_min_m"] = [round(x, 5) for x in lo]
    rep.summary["bbox_max_m"] = [round(x, 5) for x in hi]
    rep.summary["bbox_size_m"] = [round(x, 5) for x in size]
    if max(size) > 5 or max(size) < 0.01:
        rep.add(ERROR, "scale", root.GetPath(), f"bbox size {size} m is implausible for a desktop robot/tool (mm/m mixup?)")
    return size


def check_datasheet(spec: dict, rep: Report, bbox_size):
    ds = (spec or {}).get("datasheet", {})
    mass_spec = ds.get("total_mass_kg") or {}
    if mass_spec.get("value") is None:
        rep.add(WARN, "datasheet", "total_mass_kg", f"no sourced datasheet mass; skipped. {mass_spec.get('source', '')}")
    else:
        ref, tol = float(mass_spec["value"]), float(mass_spec.get("tolerance_rel", 0.05))
        got = rep.summary.get("total_mass_kg", 0.0)
        err = abs(got - ref) / ref
        sev = ERROR if err > tol else INFO
        rep.add(sev, "datasheet", "total_mass_kg",
                f"model {got:.4f} kg vs datasheet {ref} kg: {err:.1%} (tolerance {tol:.0%})")
    bb_spec = ds.get("bbox_m") or {}
    if bb_spec.get("value") is None:
        rep.add(WARN, "datasheet", "bbox_m", f"no sourced datasheet size; skipped. {bb_spec.get('source', '')}")
    elif bbox_size is not None:
        tol = float(bb_spec.get("tolerance_abs_m", 0.005))
        diff = [abs(a - b) for a, b in zip(bbox_size, bb_spec["value"])]
        sev = ERROR if max(diff) > tol else INFO
        rep.add(sev, "datasheet", "bbox_m", f"model {[round(x, 4) for x in bbox_size]} vs datasheet "
                f"{bb_spec['value']} (max diff {max(diff) * 1000:.1f} mm, tolerance {tol * 1000:.1f} mm)")


def check_naming(stage, spec: dict, rep: Report):
    exp = (spec or {}).get("expected", {})
    joint_names = {j["name"] for j in rep.joints}
    prim_names = {p.GetName() for p in all_prims(stage)}
    for name in exp.get("joints", []):
        if name not in joint_names:
            rep.add(ERROR, "naming", name, "expected joint not found")
    for name in exp.get("frames", []):
        if name not in prim_names:
            rep.add(ERROR, "naming", name, "expected frame prim not found")
    pat = re.compile(r"^(joint_\d+|[a-z0-9]+_[a-z0-9_]+)$")
    for j in rep.joints:
        if j["type"] != "PhysicsFixedJoint" and not pat.match(j["name"]):
            rep.add(WARN, "naming", j["path"], "joint name does not follow joint_N / <tool>_<name> convention")


# ---------------------------------------------------------------- report

def write_report(rep: Report, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    (out / "audit.json").write_text(json.dumps(asdict(rep), indent=2, default=str))
    s = rep.summary
    lines = [f"# Audit: {rep.asset}", "", f"USD: `{rep.usd}`", "",
             f"**{rep.count(ERROR)} errors, {rep.count(WARN)} warnings, {rep.count(INFO)} info**", "",
             "## Summary", "", "| Key | Value |", "|---|---|"]
    lines += [f"| {k} | {v} |" for k, v in s.items()]
    lines += ["", "## Rigid bodies", "", "| Body | Mass (kg) | Diagonal inertia (kg m²) | CoM (m) |", "|---|---|---|---|"]
    fmt = lambda v: "—" if v is None else (", ".join(f"{x:.3g}" for x in v) if isinstance(v, list) else f"{v:.4g}")
    lines += [f"| {b['name']} | {fmt(b.get('mass'))} | {fmt(b.get('diagonal_inertia'))} | {fmt(b.get('center_of_mass'))} |"
              for b in rep.bodies]
    lines += ["", "## Joints", "", "| Joint | Type | Axis | Lower | Upper | Unit | Max vel | Max effort | Drive |",
              "|---|---|---|---|---|---|---|---|---|"]
    for j in rep.joints:
        lines.append(f"| {j['name']} | {j['type'].replace('Physics', '')} | {j.get('axis', '—')} | "
                     f"{fmt(j.get('lower'))} | {fmt(j.get('upper'))} | {j.get('unit', '—')} | "
                     f"{fmt(j.get('max_velocity'))} | {fmt(j.get('max_effort'))} | "
                     f"{'yes' if j.get('drive') else ('no' if 'drive' in j else '—')} |")
    for sev in (ERROR, WARN, INFO):
        items = [f for f in rep.findings if f.severity == sev]
        if items:
            lines += ["", f"## {sev} ({len(items)})", ""]
            lines += [f"- **{f.check}** `{f.prim}`: {f.message}" for f in items]
    (out / "audit.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def audit(usd_path: Path, spec: dict | None = None, asset: str | None = None) -> Report:
    rep = Report(asset=asset or usd_path.stem, usd=str(usd_path))
    if not usd_path.exists():
        rep.add(ERROR, "stage", usd_path, "file not found")
        return rep
    check_dependencies(usd_path, rep)
    stage = Usd.Stage.Open(str(usd_path), Usd.Stage.LoadAll)
    if stage is None:
        rep.add(ERROR, "stage", usd_path, "Usd.Stage.Open failed")
        return rep
    check_stage_meta(stage, rep)
    check_bodies(stage, rep)
    check_joints(stage, rep)
    check_collisions(stage, rep)
    check_materials(stage, rep)
    budget = (spec or {}).get("visual_point_budget", VISUAL_POINT_BUDGET)
    if rep.summary["visual_points"] > budget:
        rep.add(WARN, "weight", "/", f"{rep.summary['visual_points']} visual mesh points across "
                f"{rep.summary['visual_meshes']} meshes (budget {budget}); coarser tessellation needed")
    size = check_bbox(stage, rep)
    check_datasheet(spec, rep, size)
    check_naming(stage, spec, rep)
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("usd", nargs="?", help="root USD layer (default: `usd` from --spec)")
    ap.add_argument("--spec", help="asset spec yaml (datasheet values + expected names)")
    ap.add_argument("--out", help="report directory (default results/checks/<asset>)")
    args = ap.parse_args(argv)

    spec = {}
    if args.spec:
        if yaml is None:
            sys.exit("pyyaml required for --spec")
        spec = yaml.safe_load(Path(args.spec).read_text()) or {}
    usd = args.usd or spec.get("usd")
    if not usd:
        ap.error("give a USD path or a --spec with a `usd` key")
    usd_path = Path(usd) if Path(usd).is_absolute() else (REPO / usd)
    asset = spec.get("asset") or usd_path.stem
    rep = audit(usd_path.resolve(), spec, asset)
    out = Path(args.out) if args.out else REPO / "results" / "checks" / asset
    write_report(rep, out)
    print(f"{asset}: {rep.count(ERROR)} errors, {rep.count(WARN)} warnings -> {out / 'audit.md'}")
    return 1 if rep.count(ERROR) else 0


if __name__ == "__main__":
    sys.exit(main())
