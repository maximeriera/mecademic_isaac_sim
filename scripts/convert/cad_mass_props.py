"""CAD mass properties per link from the STEP solids: volume, centroid and unit-density inertia in the link frame.

Writes sources/<asset>/cad_mass_props.yaml (GENERATED). A STEP solid gives geometry, not mass: a value becomes
a mass only with a density, and the solids are external envelopes (motors, cables and hollows inside are not
modelled). So the file also compares every link that already has a sourced inertial in the source URDF:
the implied density (URDF mass / CAD volume) and the centroid offset tell how far the geometry alone can be
trusted. sources/<asset>/inertials.yaml decides how each missing link uses these numbers.

Frames: sources/<asset>/step_frames.yaml maps STEP -> the visual mesh frame; the URDF <visual> origin then
places that mesh in the link frame (link_4 on the Meca500 has a non-identity one).

Usage: python scripts/convert/cad_mass_props.py --asset meca500
"""

import argparse
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

REPO = Path(__file__).resolve().parents[2]
MM = 1e-3
SOURCE_URDF = {"meca500": "sources/meca500/ros2_description/meca500.urdf"}


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin(el):
    o = el.find("origin") if el is not None else None
    xyz = np.array((o.get("xyz") if o is not None else None or "0 0 0").split(), float)
    rpy = np.array((o.get("rpy") if o is not None else None or "0 0 0").split(), float)
    return rpy_matrix(*rpy), xyz


def step_props(path: Path):
    """Volume (m^3), centroid (m) and inertia about the centroid for density 1 (kg m^2 per kg/m^3), STEP axes."""
    r = STEPControl_Reader()
    if r.ReadFile(str(path)) != 1:
        raise RuntimeError(f"cannot read {path}")
    r.TransferRoots()
    shape = r.OneShape()
    ex, solids = TopExp_Explorer(shape, TopAbs_SOLID), 0
    while ex.More():
        solids += 1
        ex.Next()
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    c, M = g.CentreOfMass(), g.MatrixOfInertia()                 # about the centroid, STEP length units (mm)
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * MM ** 5
    return solids, g.Mass() * MM ** 3, np.array([c.X(), c.Y(), c.Z()]) * MM, I


def urdf_inertials(urdf: Path):
    """{link: (mass, com in link frame, inertia 3x3 in link frame)} for links with a nonzero inertial."""
    out, visuals = {}, {}
    for link in ET.parse(urdf).getroot().iter("link"):
        name = link.get("name")
        visuals[name] = origin(link.find("visual"))
        i = link.find("inertial")
        if i is None or float(i.find("mass").get("value")) == 0.0:
            continue
        R, xyz = origin(i)
        t = i.find("inertia").attrib
        Ii = np.array([[t["ixx"], t["ixy"], t["ixz"]], [t["ixy"], t["iyy"], t["iyz"]],
                       [t["ixz"], t["iyz"], t["izz"]]], float)
        out[name] = (float(i.find("mass").get("value")), xyz, R @ Ii @ R.T)
    return out, visuals


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--asset", required=True)
    a = ap.parse_args()
    src = REPO / "sources" / a.asset
    frames = yaml.safe_load((src / "step_frames.yaml").read_text())["links"]
    ref, visuals = urdf_inertials(REPO / SOURCE_URDF[a.asset])
    links = {}
    for link, f in frames.items():
        n = int(re.fullmatch(r"link_(\d+)", link).group(1))
        name = "base_link" if n == 0 else link
        step = src / "step" / f"Link_{n}.stp"
        solids, vol, c, I = step_props(step)
        T = np.array(f["T_link_step"], float)
        Rv, tv = visuals.get(name, (np.eye(3), np.zeros(3)))
        R = Rv @ T[:3, :3]
        com = Rv @ (T[:3, :3] @ c + T[:3, 3]) + tv
        I_link = R @ I @ R.T
        row = {"step": str(step.relative_to(REPO)).replace("\\", "/"), "solids": solids,
               "volume_m3": float(f"{vol:.6e}"), "com_m": [round(float(x), 6) for x in com],
               "inertia_per_density_m5": [[float(f"{x:.6e}") for x in r] for r in I_link]}
        if name in ref:
            m, rcom, rI = ref[name]
            rho = m / vol
            row["vs_source_urdf"] = {
                "mass_kg": m, "implied_density_kg_m3": round(rho, 1),
                "com_offset_mm": round(float(np.linalg.norm(com - rcom)) / MM, 2),
                "principal_moments_ratio": [round(float(x), 3) for x in
                                            np.linalg.eigvalsh(I_link * rho) / np.linalg.eigvalsh(rI)]}
        links[name] = row
    known = [r["vs_source_urdf"] for r in links.values() if "vs_source_urdf" in r]
    vols = sum(r["volume_m3"] for r in links.values() if "vs_source_urdf" in r)
    summary = {"links_with_source_inertial": len(known),
               "pooled_density_kg_m3": round(sum(k["mass_kg"] for k in known) / vols, 1) if known else None,
               "density_range_kg_m3": [min(k["implied_density_kg_m3"] for k in known),
                                       max(k["implied_density_kg_m3"] for k in known)] if known else None,
               "max_com_offset_mm": max(k["com_offset_mm"] for k in known) if known else None}
    out = src / "cad_mass_props.yaml"
    head = (f"# GENERATED by scripts/convert/cad_mass_props.py --asset {a.asset}. Do not edit.\n"
            "# Geometry of the STEP solids in each URDF link frame. inertia_per_density_m5 x density = inertia\n"
            "# about the centroid (kg m^2). vs_source_urdf: how the geometry compares where a source mass exists.\n")
    out.write_text(head + yaml.safe_dump({"summary": summary, "links": links}, sort_keys=False, width=120),
                   encoding="utf-8")
    print(yaml.safe_dump(summary, sort_keys=False).strip())
    for name, r in links.items():
        v = r.get("vs_source_urdf")
        print(f"{name:10s} {r['volume_m3'] * 1e6:8.2f} cm3  com {np.round(np.array(r['com_m']) / MM, 2)} mm"
              + (f"  density {v['implied_density_kg_m3']:.0f}  dCoM {v['com_offset_mm']} mm  "
                 f"moments ratio {v['principal_moments_ratio']}" if v else ""))
    print(f"wrote {out.relative_to(REPO)}")


if __name__ == "__main__":
    main()
