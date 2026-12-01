"""Build usd/<asset>/ end to end (CPU only). Per-asset settings: `build:` in sources/<asset>/spec.yaml.

Steps
  1. urdf/<asset>.urdf             <- build.urdf_script
  2. meshes/<asset>/visual/*.obj   <- scripts/convert/step_to_mesh.py (skipped if present; --meshes forces)
  3. usd/<asset>/converted/        <- urdf-usd-converter (wiped and regenerated; never edit by hand)
  4. usd/<asset>/overrides/        generated layers, rewritten every build:
       frames.usda     flange Xform under build.flange.parent_link
       materials.usda  appearance overrides from sources/<asset>/materials.yaml (non-null fields only)
       physics.usda    joint limits whose `apply` is set in build.joint_limits_table (if any);
                       blocks the converter's default effort when build.unknown_effort;
                       collision filtering for build.filtered_pairs
     plus manual.usda  hand edits; created once, never overwritten
  5. usd/<asset>/<asset>.usda      entry layer: manual > physics > materials > frames > converted

Fails loudly (exit 1) if the converter reports any mesh failure.

Usage: python scripts/convert/build_asset.py --asset meca500|mcs500 [--meshes]
"""

import argparse
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

import yaml
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

REPO = Path(__file__).resolve().parents[2]
PY = sys.executable
CONVERTER = Path(PY).with_name("urdf_usd_converter.exe" if sys.platform == "win32" else "urdf_usd_converter")


class Asset:
    def __init__(self, name: str):
        self.name = name
        self.src = REPO / "sources" / name
        self.spec = yaml.safe_load((self.src / "spec.yaml").read_text(encoding="utf-8"))
        self.b = self.spec["build"]
        self.robot = self.b["robot"]
        self.urdf = REPO / self.b["urdf"]
        self.meshes = REPO / "meshes" / name / "visual"
        self.out = REPO / "usd" / name
        self.conv = self.out / "converted"
        self.ovr = self.out / "overrides"
        self.entry = REPO / self.spec["usd"]


def run(cmd):
    print("+", " ".join(str(c) for c in cmd))
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, cwd=REPO)
    log = r.stdout + r.stderr
    if r.returncode != 0:
        sys.exit(f"FAILED ({r.returncode}): {cmd[0]}\n{log}")
    return log


def step_urdf_and_meshes(a: Asset, force_meshes):
    run([PY, REPO / a.b["urdf_script"]])
    if force_meshes or not any(a.meshes.glob("*.obj")):
        run([PY, REPO / "scripts/convert/step_to_mesh.py", "--asset", a.name])


def step_convert(a: Asset):
    if a.conv.exists():
        shutil.rmtree(a.conv)
    log = run([CONVERTER, a.urdf, a.conv, "--no-openpbr"])
    bad = [l for l in log.splitlines() if "Failed" in l or "Runtime Error" in l]
    if bad:
        sys.exit("converter reported failures:\n" + "\n".join(bad))
    root = a.conv / f"{a.robot}.usda"
    if not root.exists():
        sys.exit(f"converter did not produce {root}")
    return root


def new_layer(path: Path, doc: str):
    if path.exists():
        path.unlink()
    layer = Sdf.Layer.CreateNew(str(path))
    layer.documentation = doc
    return layer


def find_prim(stage, name, pred=lambda p: True):
    hits = [p for p in stage.Traverse() if p.GetName() == name and pred(p)]
    if len(hits) != 1:
        sys.exit(f"expected exactly one prim named {name}, found {len(hits)}")
    return hits[0]


def is_body(p):
    return p.HasAPI(UsdPhysics.RigidBodyAPI)


def author_frames(a: Asset, stage, layer):
    f = a.b["flange"]
    stage.SetEditTarget(Usd.EditTarget(layer))
    parent = find_prim(stage, f["parent_link"], is_body)
    flange = UsdGeom.Xform.Define(stage, parent.GetPath().AppendChild("flange"))
    flange.GetPrim().SetDocumentation(f["doc"])
    flange.GetPrim().SetCustomDataByKey("source", f["source"])


def author_materials(a: Asset, stage, layer):
    cfg_path = a.src / "materials.yaml"
    mats = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdShade.Material)}
    cfg = yaml.safe_load(cfg_path.read_text()) if cfg_path.exists() else {}
    entries = cfg.get("materials") or {}
    report = json.loads((a.meshes / "mesh_report.json").read_text())
    used_on = {}
    for row in report["links"]:
        for mname in row["materials"]:
            used_on.setdefault(mname, []).append(row["link"])
    groups = {}                                      # converter duplicates materials per OBJ: cad_x, cad_x_1, ...
    for name, prim in sorted(mats.items()):
        m = re.fullmatch(r"(cad_[0-9a-f]{6}|cad_uncolored)(_\d+)?", name)
        groups.setdefault(m.group(1) if m else name, []).append(prim)
    for base, prims in groups.items():              # keep the yaml in sync with the converted asset
        kd = UsdShade.Material(prims[0]).GetInput("diffuseColor").Get()
        e = entries.setdefault(base, {"label": None, "diffuseColor": None, "roughness": None, "metallic": None,
                                      "ior": None})
        e.setdefault("ior", None)
        e["cad_rgb_linear"] = [round(abs(float(x)), 4) for x in kd] if kd is not None else None  # derived
        e["used_on"] = used_on.get(base, [])                                                   # derived
        e.pop("cad_rgb", None)
    for stale in [k for k in entries if k not in groups and not any(entries[k].get(f) is not None
                                                                     for f in ("label", "diffuseColor", "roughness", "metallic", "ior"))]:
        entries.pop(stale)                          # colour no longer in the CAD and never edited
    cfg = {"note": "Visual-only overrides on the CAD colours, keyed by base material name (applies to the per-mesh duplicates cad_x_1, cad_x_2...). Colours are linear RGB. null = keep the CAD value. "
                   "Fill from an appearance reference; record it in `reference`.",
           "reference": cfg.get("reference"), "materials": dict(sorted(entries.items()))}
    cfg_path.write_text(yaml.safe_dump(cfg, sort_keys=False))

    stage.SetEditTarget(Usd.EditTarget(layer))
    n = 0
    for base, e in entries.items():
        if base not in groups:
            print(f"WARNING materials.yaml entry {base} has no material in the asset")
            continue
        for prim in groups[base]:
            m = UsdShade.Material(prim)
            for key, typ in (("diffuseColor", Sdf.ValueTypeNames.Color3f), ("roughness", Sdf.ValueTypeNames.Float),
                             ("metallic", Sdf.ValueTypeNames.Float), ("ior", Sdf.ValueTypeNames.Float)):
                if e.get(key) is not None:
                    v = Gf.Vec3f(*e[key]) if key == "diffuseColor" else float(e[key])
                    m.CreateInput(key, typ).Set(v)
                    n += 1
    return n


def author_physics(a: Asset, stage, layer):
    stage.SetEditTarget(Usd.EditTarget(layer))
    n = 0
    efforts = {}                                     # joint -> (N m, source): the drives' maxForce
    table = a.b.get("joint_limits_table")
    if table:
        lim = yaml.safe_load((REPO / table).read_text())["joints"]
        for jname, row in lim.items():
            prim = find_prim(stage, jname, lambda p: p.IsA(UsdPhysics.Joint))
            rj = UsdPhysics.RevoluteJoint(prim)
            pos = row["position_rad"]
            if pos.get("apply"):
                lo, hi = pos["values"][pos["apply"]]
                rj.CreateLowerLimitAttr(math.degrees(lo))
                rj.CreateUpperLimitAttr(math.degrees(hi))
                prim.SetCustomDataByKey("limits:position:source", pos["apply"])
                n += 1
            vel = row["velocity_rad_s"]
            if vel.get("apply"):
                v_deg = math.degrees(vel["values"][vel["apply"]])       # both schemas: deg/s for revolute joints
                prim.AddAppliedSchema("PhysxJointAPI")
                prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(v_deg)
                prim.CreateAttribute("newton:velocityLimit", Sdf.ValueTypeNames.Float).Set(v_deg)
                prim.SetCustomDataByKey("limits:velocity:source", vel["apply"])
                n += 1
            eff = row.get("effort_Nm") or {}
            if eff.get("apply"):
                efforts[jname] = (float(eff["values"][eff["apply"]]), eff["apply"])
    n += author_drives(a, stage, efforts)
    if a.b.get("unknown_effort"):
        for prim in stage.Traverse():
            attr = prim.GetAttribute("urdf:limit:effort")
            if prim.IsA(UsdPhysics.Joint) and attr and attr.Get() == 0:
                attr.Block()                         # converter default, not data (MISSING: effort limits)
                n += 1
    n += fix_base_articulation(a, stage)
    for b0, b1 in a.b.get("filtered_pairs") or []:
        p0, p1 = find_prim(stage, b0, is_body), find_prim(stage, b1, is_body)
        UsdPhysics.FilteredPairsAPI.Apply(p0).CreateFilteredPairsRel().AddTarget(p1.GetPath())
        n += 1
    return n


def author_drives(a: Asset, stage, efforts: dict) -> int:
    """PhysicsDriveAPI:angular (force type, target 0) on every joint in build.drives, with the gains given per
    rad in that file converted to USD's per-degree units, and maxForce from the limits table's applied effort."""
    path = a.b.get("drives")
    if not path:
        return 0
    spec = yaml.safe_load((REPO / path).read_text(encoding="utf-8"))
    n = 0
    for jname, g in spec["joints"].items():
        prim = find_prim(stage, jname, lambda p: p.IsA(UsdPhysics.RevoluteJoint))
        d = UsdPhysics.DriveAPI.Apply(prim, "angular")
        d.CreateTypeAttr("force")
        d.CreateTargetPositionAttr(0.0)
        d.CreateStiffnessAttr(float(g["stiffness_Nm_per_rad"]) * math.pi / 180)   # USD: N m / deg
        d.CreateDampingAttr(float(g["damping_Nms_per_rad"]) * math.pi / 180)       # USD: N m s / deg
        prim.SetCustomDataByKey("drive:gains:source", f"{path} ({spec['source']})")
        if jname in efforts:
            d.CreateMaxForceAttr(efforts[jname][0])
            prim.SetCustomDataByKey("drive:maxForce:source", efforts[jname][1])
        n += 1
    return n


def world_anchor_joint(stage, body_path):
    """The FixedJoint that ties body_path to the world (body0 unset or not a rigid body), if any."""
    for p in stage.Traverse():
        if not p.IsA(UsdPhysics.FixedJoint):
            continue
        j = UsdPhysics.Joint(p)
        b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
        world0 = not b0 or not stage.GetPrimAtPath(b0[0]).HasAPI(UsdPhysics.RigidBodyAPI)
        if world0 and b1 and b1[0] == body_path:
            return p
    return None


def root_schemas(prim) -> list[str]:
    """Articulation-root API names from the composed apiSchemas list (HasAPI misses unregistered ones)."""
    op = prim.GetMetadata("apiSchemas")
    return [n for n in (op.ApplyOperations([]) if op else []) if n.endswith("ArticulationRootAPI")]


def fix_base_articulation(a: Asset, stage) -> int:
    """Make the articulation fixed-base in PhysX.

    urdf-usd-converter puts PhysicsArticulationRootAPI on the base rigid body and ties that body to the world
    with a separate FixedJoint. PhysX then builds a floating-base articulation held by a maximal-coordinate
    joint, which yields under load (GPU session 1: base_link drifted ~1 mm in 2 s under gravity). With the
    root API on a common ancestor of the base body and that joint, PhysX includes the joint in the
    articulation as a fixed base. Every *ArticulationRootAPI moves (the converter also writes
    NewtonArticulationRootAPI, which Isaac Sim 6.2 counts as a root: leaving it made two roots)."""
    top = stage.GetPrimAtPath(f"/{a.robot}")
    roots = [p for p in stage.Traverse() if root_schemas(p)]
    if len(roots) != 1 or roots[0] == top or not roots[0].HasAPI(UsdPhysics.RigidBodyAPI):
        return 0
    anchor = world_anchor_joint(stage, roots[0].GetPath())
    if anchor is None:
        return 0                                   # floating-base robot by design: leave it
    names = root_schemas(roots[0])
    for name in names:
        roots[0].RemoveAppliedSchema(name)
        top.AddAppliedSchema(name)
    top.SetCustomDataByKey("physics:articulationRoot:note",
                           f"moved from {roots[0].GetPath()} so {anchor.GetPath()} makes it fixed-base")
    return 1


def step_layers(a: Asset, conv_root: Path):
    a.ovr.mkdir(parents=True, exist_ok=True)
    manual = a.ovr / "manual.usda"
    if not manual.exists():
        new_layer(manual, f"Hand edits for the {a.robot} asset. Never written by build scripts. "
                          "Every physical value added here needs a source (see sources/MISSING.md).").Save()
    gen = "GENERATED by scripts/convert/build_asset.py. Do not edit; edit manual.usda or the yaml sources."
    frames = new_layer(a.ovr / "frames.usda", gen)
    materials = new_layer(a.ovr / "materials.usda", gen)
    physics = new_layer(a.ovr / "physics.usda", gen)

    entry = new_layer(a.entry, f"{a.robot} asset entry point. Strongest first: manual, physics, materials, "
                               "frames, converted (urdf-usd-converter output).")
    entry.subLayerPaths = ["./overrides/manual.usda", "./overrides/physics.usda", "./overrides/materials.usda",
                           "./overrides/frames.usda", f"./converted/{conv_root.name}"]
    entry.defaultPrim = a.robot
    entry.Save()

    stage = Usd.Stage.Open(str(a.entry))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    author_frames(a, stage, frames)
    nm = author_materials(a, stage, materials)
    npx = author_physics(a, stage, physics)
    for layer in (frames, materials, physics):
        layer.Save()
    stage.GetRootLayer().Save()
    print(f"overrides: frames=flange, materials={nm} values, physics={npx} values")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--asset", required=True)
    ap.add_argument("--meshes", action="store_true", help="regenerate OBJ meshes from STEP")
    args = ap.parse_args(argv)
    a = Asset(args.asset)
    step_urdf_and_meshes(a, args.meshes)
    step_layers(a, step_convert(a))
    print(f"built {a.entry.relative_to(REPO)}")


if __name__ == "__main__":
    main()
