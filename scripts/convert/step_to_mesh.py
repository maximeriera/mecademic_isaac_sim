"""STEP -> coloured visual mesh (OBJ + MTL, metres) in the URDF link frame.

Why STEP and not the vendor DAE: the DAE is a dense CAD soup that cannot be decimated without
multi-mm error, and some of its colours (pure green / dark red on link_6) are not in the CAD.
Tessellating the B-rep gives a bounded chordal error and the CAD face colours.

Frames: the STEP files are not in the URDF link frame. `--register` finds, per link, the rigid
transform STEP -> link frame by matching the tessellation to the reference DAE (axis-permutation
search + ICP), checks the residual, and stores it in sources/<asset>/step_frames.yaml. Without
`--register` the stored transforms are used, so mesh export is reproducible without the DAE.

Usage:
  python scripts/convert/step_to_mesh.py --asset meca500 --register --ref-dir <dir with link_N.dae>
  python scripts/convert/step_to_mesh.py --asset meca500 [--lin-defl-mm 0.1] [--ang-defl-deg 30]
"""

import argparse
import itertools
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
import trimesh
import yaml
from OCP.BRep import BRep_Tool
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

REPO = Path(__file__).resolve().parents[2]
MM = 1e-3
UNCOLORED = None
MAX_RESIDUAL_MM = 0.25  # both sides are tessellations; a wrong axis match gives mm-scale error


# ------------------------------------------------------------------ STEP reading

def _explore(shape, kind):
    ex = TopExp_Explorer(shape, kind)
    while ex.More():
        yield ex.Current()
        ex.Next()


def _color(ct, shape):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if ct.GetInstanceColor(shape, t, c) or ct.GetColor(shape, t, c):
            return (round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4))
    return None


def read_step(path: Path, lin_defl_mm: float, ang_defl_rad: float):
    """Return {color: (V[m], N, F)} in the STEP frame; colour None = not coloured in CAD."""
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    if rd.ReadFile(str(path)) != 1 or not rd.Transfer(doc):
        raise RuntimeError(f"failed to read {path}")
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    labels = TDF_LabelSequence()
    st.GetFreeShapes(labels)
    if labels.Length() != 1:
        raise RuntimeError(f"{path}: expected 1 free shape, got {labels.Length()}")
    shape = st.GetShape_s(labels.Value(1))
    shape_color = _color(ct, shape)
    BRepMesh_IncrementalMesh(shape, lin_defl_mm, False, ang_defl_rad, True)

    groups = defaultdict(lambda: ([], [], [], [0]))
    solids = list(_explore(shape, TopAbs_SOLID)) or [shape]
    for solid in solids:
        solid_color = _color(ct, solid) or shape_color
        for f_shape in _explore(solid, TopAbs_FACE):
            face = TopoDS.Face_s(f_shape)
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is None:
                continue
            if not tri.HasNormals():
                BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, tri)
            trsf = loc.Transformation()
            rev = face.Orientation() == TopAbs_REVERSED
            n = tri.NbNodes()
            v = np.array([tri.Node(i).Transformed(trsf).Coord() for i in range(1, n + 1)])
            nr = np.array([tri.Normal(i).Transformed(trsf).Coord() for i in range(1, n + 1)])
            f = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
            if rev:
                nr, f = -nr, f[:, [0, 2, 1]]
            V, N, F, off = groups[_color(ct, face) or solid_color]
            V.append(v * MM)
            N.append(nr)
            F.append(f + off[0])
            off[0] += n
    return {c: (np.vstack(V), np.vstack(N), np.vstack(F)) for c, (V, N, F, _) in groups.items()}


# ------------------------------------------------------------------ registration

def proper_rotations():
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            R = np.zeros((3, 3))
            for r, (c, s) in enumerate(zip(perm, signs)):
                R[r, c] = s
            if np.isclose(np.linalg.det(R), 1):
                yield R


def register(step_pts: np.ndarray, ref: trimesh.Trimesh):
    """Rigid T (4x4) mapping STEP points onto the reference mesh, and residuals in mm."""
    rng = np.random.default_rng(0)
    sample = step_pts[rng.choice(len(step_pts), min(4000, len(step_pts)), replace=False)]
    ref_c = ref.bounds.mean(axis=0)
    best = None
    for R in proper_rotations():
        p = sample @ R.T
        t = ref_c - (p.min(0) + p.max(0)) / 2
        _, d, _ = trimesh.proximity.closest_point(ref, p[:800] + t)
        if best is None or d.mean() < best[0]:
            best = (d.mean(), R, t)
    T0 = np.eye(4)
    T0[:3, :3], T0[:3, 3] = best[1], best[2]
    T, _, _ = trimesh.registration.icp(sample, ref, initial=T0, threshold=1e-9, max_iterations=60)
    _, d, _ = trimesh.proximity.closest_point(ref, trimesh.transform_points(sample, T))
    return T, float(np.mean(d) / MM), float(np.percentile(d, 99) / MM)


def snap(T, tol=1e-6):
    T = T.copy()
    T[:3, :3] = np.where(np.abs(np.abs(T[:3, :3]) - 1) < 1e-4, np.sign(T[:3, :3]), T[:3, :3])
    T[:3, :3] = np.where(np.abs(T[:3, :3]) < 1e-4, 0.0, T[:3, :3])
    T[:3, 3] = np.round(T[:3, 3] / tol) * tol
    return T


# ------------------------------------------------------------------ export

def merge_coincident(V, N, F, pos_tol=1e-6, nrm_tol=1e-3):
    """Merge vertices that share position (1 um) and normal (~0.06 deg): seams between B-rep faces
    that are tangent-continuous. Sharp edges keep split vertices."""
    key = np.hstack([np.round(V / pos_tol), np.round(N / nrm_tol)]).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    F = inv.reshape(-1)[F]
    keep = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])
    V, N, F = V[first], N[first], F[keep]
    used = np.unique(F)                       # drop points no face references (USD rejects them)
    remap = np.full(len(V), -1)
    remap[used] = np.arange(len(used))
    return V[used], N[used], remap[F]


def write_obj(path: Path, groups: dict, T: np.ndarray, names: dict):
    lines_v, lines_n, lines_f = [], [], []
    mtl = []
    off = 0
    R = T[:3, :3]
    for col, (V, N, F) in groups.items():
        V = trimesh.transform_points(V, T)
        N = N @ R.T
        N /= np.linalg.norm(N, axis=1, keepdims=True).clip(1e-12)
        V, N, F = merge_coincident(V, N, F)
        name = names[col]
        lines_v += [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in V]
        lines_n += [f"vn {x:.3f} {y:.3f} {z:.3f}" for x, y, z in N]
        lines_f.append(f"usemtl {name}")
        lines_f += [f"f {a}//{a} {b}//{b} {c}//{c}" for a, b, c in (F + off + 1)]
        off += len(V)
    for col, name in names.items():
        if col in groups:
            kd = col if col is not None else (0.5, 0.5, 0.5)
            mtl += [f"newmtl {name}", f"Kd {kd[0]} {kd[1]} {kd[2]}", "Ks 0 0 0", "d 1", ""]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.with_suffix(".mtl").write_text("\n".join(mtl))
    path.write_text("\n".join([f"mtllib {path.with_suffix('.mtl').name}"] + lines_v + lines_n + lines_f) + "\n")
    return off


def color_names(all_colors):
    names = {}
    for c in sorted({c for c in all_colors if c is not None}):
        names[c] = "cad_%02x%02x%02x" % tuple(int(round(x * 255)) for x in c)
    names[None] = "cad_uncolored"
    return names


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--asset", default="meca500")
    ap.add_argument("--register", action="store_true")
    ap.add_argument("--ref-dir", type=Path, help="reference DAE dir (needed with --register)")
    ap.add_argument("--lin-defl-mm", type=float, default=0.1)
    ap.add_argument("--ang-defl-deg", type=float, default=30.0)
    a = ap.parse_args()

    src = REPO / "sources" / a.asset / "step"
    out = REPO / "meshes" / a.asset / "visual"
    frames_file = REPO / "sources" / a.asset / "step_frames.yaml"
    frames = yaml.safe_load(frames_file.read_text()) if frames_file.exists() else {"links": {}}

    steps = sorted(src.glob("Link_*.stp"))
    meshes = {p: read_step(p, a.lin_defl_mm, np.radians(a.ang_defl_deg)) for p in steps}
    names = color_names(c for g in meshes.values() for c in g)
    report = []
    for p, groups in meshes.items():
        link = p.stem.lower()
        if a.register:
            ref = trimesh.load(a.ref_dir / f"{link}.dae", force="mesh")
            pts = np.vstack([V for V, _, _ in groups.values()])
            T, mean_mm, p99_mm = register(pts, ref)
            T = snap(T)
            if p99_mm > MAX_RESIDUAL_MM:
                raise SystemExit(f"{link}: registration residual p99 {p99_mm:.3f} mm > {MAX_RESIDUAL_MM} mm")
            frames["links"][link] = {"T_link_step": T.round(9).tolist(),
                                     "residual_mean_mm": round(mean_mm, 4), "residual_p99_mm": round(p99_mm, 4),
                                     "reference": f"{link}.dae (mecademic-ros meca500_description/meshes)"}
        if link not in frames["links"]:
            raise SystemExit(f"{link}: no stored STEP->link transform; run with --register")
        T = np.array(frames["links"][link]["T_link_step"])
        npts = write_obj(out / f"{link}.obj", groups, T, names)
        ntri = sum(len(F) for _, _, F in groups.values())
        uncol = len(groups[None][2]) if None in groups else 0
        report.append({"link": link, "points": npts, "triangles": ntri, "uncolored_triangles": uncol,
                       "materials": sorted(names[c] for c in groups)})
        print(report[-1])
    if a.register:
        frames["note"] = ("T_link_step maps STEP coordinates (scaled to metres) to the URDF link frame. "
                          "Found by scripts/convert/step_to_mesh.py --register against the reference DAE.")
        frames_file.write_text(yaml.safe_dump(frames, sort_keys=False))
    (out / "mesh_report.json").write_text(json.dumps(
        {"lin_defl_mm": a.lin_defl_mm, "ang_defl_deg": a.ang_defl_deg,
         "total_points": sum(r["points"] for r in report), "links": report,
         "materials": {v: list(k) if k else None for k, v in names.items()}}, indent=2))
    print("total points", sum(r["points"] for r in report))


if __name__ == "__main__":
    main()
