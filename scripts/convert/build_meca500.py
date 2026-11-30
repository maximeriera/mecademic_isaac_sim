"""Build usd/meca500/ end to end (CPU only).

Steps
  1. urdf/meca500.urdf            <- scripts/convert/meca500_urdf.py
  2. meshes/meca500/visual/*.obj  <- scripts/convert/step_to_mesh.py (skipped if present; --meshes forces)
  3. usd/meca500/converted/       <- urdf-usd-converter (wiped and regenerated; never edit by hand)
  4. usd/meca500/overrides/       generated layers, rewritten every build:
       frames.usda     flange Xform under link_6
       materials.usda  appearance overrides from sources/meca500/materials.yaml (non-null fields only)
       physics.usda    joint limits whose `apply` is set in sources/meca500/joint_limits.yaml
     plus manual.usda  hand edits; created once, never overwritten
  5. usd/meca500/meca500.usda     entry layer: manual > physics > materials > frames > converted

Fails loudly (exit 1) if the converter reports any mesh failure.

Usage: python scripts/convert/build_meca500.py [--meshes]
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
URDF = REPO / "urdf/meca500.urdf"
MESHES = REPO / "meshes/meca500/visual"
OUT = REPO / "usd/meca500"
CONV = OUT / "converted"
OVR = OUT / "overrides"
SRC = REPO / "sources/meca500"
ROBOT = "Meca500"
CONVERTER = Path(PY).with_name("urdf_usd_converter.exe" if sys.platform == "win32" else "urdf_usd_converter")


def run(cmd):
    print("+", " ".join(str(c) for c in cmd))
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, cwd=REPO)
    log = r.stdout + r.stderr
    if r.returncode != 0:
        sys.exit(f"FAILED ({r.returncode}): {cmd[0]}\n{log}")
    return log


def step_urdf_and_meshes(force_meshes):
    run([PY, REPO / "scripts/convert/meca500_urdf.py"])
    if force_meshes or not any(MESHES.glob("*.obj")):
        run([PY, REPO / "scripts/convert/step_to_mesh.py", "--asset", "meca500"])


def step_convert():
    if CONV.exists():
        shutil.rmtree(CONV)
    log = run([CONVERTER, URDF, CONV, "--no-openpbr"])
    bad = [l for l in log.splitlines() if "Failed" in l or "Runtime Error" in l]
    if bad:
        sys.exit("converter reported failures:\n" + "\n".join(bad))
    root = CONV / f"{ROBOT}.usda"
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


def author_frames(stage, layer):
    stage.SetEditTarget(Usd.EditTarget(layer))
    link6 = find_prim(stage, "link_6", lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI))
    flange = UsdGeom.Xform.Define(stage, link6.GetPath().AppendChild("flange"))
    flange.GetPrim().SetDocumentation(
        "FRF (flange reference frame). Placed at the link_6 origin: the link_6 CAD flange face is a planar "
        "annulus at z=0 (r 5-10 mm) in this frame, z along joint_6. Position measured from CAD; FRF axis "
        "convention to confirm against the Meca500 manual (sources/MISSING.md M13).")
    flange.GetPrim().SetCustomDataByKey("source", "CAD: sources/meca500/step/Link_6.stp via step_frames.yaml")


def author_materials(stage, layer):
    cfg_path = SRC / "materials.yaml"
    mats = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdShade.Material)}
    cfg = yaml.safe_load(cfg_path.read_text()) if cfg_path.exists() else {}
    entries = cfg.get("materials") or {}
    report = json.loads((MESHES / "mesh_report.json").read_text())
    used_on = {}
    for row in report["links"]:
        for mname in row["materials"]:
            used_on.setdefault(mname, []).append(row["link"])
    groups = {}                                      # converter duplicates materials per OBJ: cad_x, cad_x_1, ...
    for name, prim in sorted(mats.items()):
        m = re.fullmatch(r"(cad_[0-9a-f]{6})(_\d+)?", name)
        groups.setdefault(m.group(1) if m else name, []).append(prim)
    for base, prims in groups.items():              # keep the yaml in sync with the converted asset
        kd = UsdShade.Material(prims[0]).GetInput("diffuseColor").Get()
        e = entries.setdefault(base, {"label": None, "diffuseColor": None, "roughness": None, "metallic": None})
        e["cad_rgb_linear"] = [round(abs(float(x)), 4) for x in kd] if kd is not None else None  # derived
        e["used_on"] = used_on.get(base, [])                                                   # derived
        e.pop("cad_rgb", None)
    cfg = {"note": "Visual-only overrides on the CAD colours, keyed by base material name (applies to the per-mesh duplicates cad_x_1, cad_x_2...). Colours are linear RGB. null = keep the CAD value. "
                   "Fill from an appearance reference (sources/MISSING.md M15); record it in `reference`.",
           "reference": cfg.get("reference"), "materials": entries}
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
                             ("metallic", Sdf.ValueTypeNames.Float)):
                if e.get(key) is not None:
                    v = Gf.Vec3f(*e[key]) if key == "diffuseColor" else float(e[key])
                    m.CreateInput(key, typ).Set(v)
                    n += 1
    return n


def author_physics(stage, layer):
    lim = yaml.safe_load((SRC / "joint_limits.yaml").read_text())["joints"]
    stage.SetEditTarget(Usd.EditTarget(layer))
    n = 0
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
        # effort is applied with the drives (maxForce), which are set up for GPU session 1.
    return n


def step_layers(conv_root: Path):
    OVR.mkdir(parents=True, exist_ok=True)
    manual = OVR / "manual.usda"
    if not manual.exists():
        new_layer(manual, "Hand edits for the Meca500 asset. Never written by build scripts. "
                          "Every physical value added here needs a source (see sources/MISSING.md).").Save()
    gen = "GENERATED by scripts/convert/build_meca500.py. Do not edit; edit manual.usda or the yaml sources."
    frames = new_layer(OVR / "frames.usda", gen)
    materials = new_layer(OVR / "materials.usda", gen)
    physics = new_layer(OVR / "physics.usda", gen)

    entry_path = OUT / "meca500.usda"
    entry = new_layer(entry_path, "Meca500 asset entry point. Strongest first: manual, physics, materials, "
                                  "frames, converted (urdf-usd-converter output).")
    entry.subLayerPaths = ["./overrides/manual.usda", "./overrides/physics.usda", "./overrides/materials.usda",
                           "./overrides/frames.usda", f"./converted/{conv_root.name}"]
    entry.defaultPrim = ROBOT
    entry.Save()

    stage = Usd.Stage.Open(str(entry_path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    author_frames(stage, frames)
    nm = author_materials(stage, materials)
    npx = author_physics(stage, physics)
    for layer in (frames, materials, physics):
        layer.Save()
    stage.GetRootLayer().Save()
    print(f"overrides: frames=flange, materials={nm} values, physics={npx} values")
    return entry_path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--meshes", action="store_true", help="regenerate OBJ meshes from STEP")
    a = ap.parse_args()
    step_urdf_and_meshes(a.meshes)
    entry = step_layers(step_convert())
    print(f"built {entry.relative_to(REPO)}")


if __name__ == "__main__":
    main()
