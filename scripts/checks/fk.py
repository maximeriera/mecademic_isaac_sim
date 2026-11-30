"""Forward-kinematics checks for a robot USD (CPU only, usd-core + numpy).

  1. consistency  USD joint frames vs authored body transforms at q = 0. A mismatch makes PhysX
                  snap the bodies at the first step. Tolerance 1 um / 0.001 deg.
  0. cad_zero_pose FK frame position at q = 0 vs an independent measurement (spec fk.expected_zero_pose_mm,
                  e.g. from the CAD assembly). Tolerance 0.01 mm. SKIPPED when the spec has none.
  2. urdf         USD joint-chain FK vs an independent FK of the source URDF at random joint
                  configurations within limits (validates conversion + this FK). Tolerance 1 um.
  3. logs         USD FK of the flange vs poses logged on the real robot (data/<asset>/*.csv,
                  written by scripts/data/log_meca500_poses.py). Pass: position error < 1 mm.
                  Orientation error is reported, not gated (Euler convention: see EULER below).

Usage:
  python scripts/checks/fk.py --spec sources/meca500/spec.yaml
Writes results/checks/<asset>/fk.md and fk.json. Exit 1 on any failed check; a check with no input
data is reported SKIPPED (exit 0) so it stays visible without blocking.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

REPO = Path(__file__).resolve().parents[2]
POS_TOL_MODEL = 1e-6      # m, model-vs-model
ROT_TOL_MODEL = 1e-3      # deg
POS_TOL_REAL = 1e-3       # m, model-vs-robot (brief: < 1 mm)
POS_TOL_ZERO = 1e-5       # m, model-vs-CAD measurement of the zero pose
# Mecademic poses: [x, y, z] mm + [alpha, beta, gamma] deg, "mobile XYZ" Euler angles,
# R = Rx(alpha) @ Ry(beta) @ Rz(gamma). TODO(source): confirm convention in the Meca500 manual.
EULER = "mobile XYZ"


# ------------------------------------------------------------------ math

def rot_axis(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def quat_wxyz(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy(r, p, y):
    return rot_axis([0, 0, 1], y) @ rot_axis([0, 1, 0], p) @ rot_axis([1, 0, 0], r)


def euler_mobile_xyz(a, b, c):
    return rot_axis([1, 0, 0], a) @ rot_axis([0, 1, 0], b) @ rot_axis([0, 0, 1], c)


def T(R=None, p=None):
    M = np.eye(4)
    if R is not None:
        M[:3, :3] = R
    if p is not None:
        M[:3, 3] = p
    return M


def joint_motion(axis, q, prismatic):
    """Transform of a 1-DOF joint at position q (rad, or m if prismatic) about/along `axis`."""
    if prismatic:
        a = np.asarray(axis, float)
        return T(p=q * a / np.linalg.norm(a))
    return T(rot_axis(axis, q))


def gf_to_np(m):
    """Gf.Matrix4d (row-vector convention) -> 4x4 column-vector numpy."""
    return np.array(m, dtype=float).T


def rot_err_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


# ------------------------------------------------------------------ USD model

class UsdChain:
    AXES = {"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}

    def __init__(self, usd_path: Path | None, frame: str, stage: Usd.Stage | None = None):
        """Open usd_path, or use an already composed `stage` (e.g. the asset referenced into a scene)."""
        self.stage = stage if stage is not None else Usd.Stage.Open(str(usd_path))
        if self.stage is None:
            raise RuntimeError(f"cannot open {usd_path}")
        self.cache = UsdGeom.XformCache()
        self.joints = []      # (name, body0, body1, T0, T1, axis or None, lo, hi); lo/hi in rad or m
        self.prismatic = set()
        for p in self.stage.Traverse():
            if not p.IsA(UsdPhysics.Joint):
                continue
            j = UsdPhysics.Joint(p)
            b0 = j.GetBody0Rel().GetTargets()
            b1 = j.GetBody1Rel().GetTargets()
            lp0, lr0 = j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get()
            lp1, lr1 = j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get()
            T0 = T(quat_wxyz(lr0.GetReal(), *lr0.GetImaginary()), list(lp0))
            T1 = T(quat_wxyz(lr1.GetReal(), *lr1.GetImaginary()), list(lp1))
            axis = lo = hi = None
            if p.IsA(UsdPhysics.RevoluteJoint):
                rj = UsdPhysics.RevoluteJoint(p)
                axis = self.AXES[rj.GetAxisAttr().Get()]
                lo, hi = math.radians(rj.GetLowerLimitAttr().Get()), math.radians(rj.GetUpperLimitAttr().Get())
            elif p.IsA(UsdPhysics.PrismaticJoint):
                pj = UsdPhysics.PrismaticJoint(p)
                axis = self.AXES[pj.GetAxisAttr().Get()]
                lo, hi = pj.GetLowerLimitAttr().Get(), pj.GetUpperLimitAttr().Get()
                self.prismatic.add(p.GetName())
            elif not p.IsA(UsdPhysics.FixedJoint):
                raise RuntimeError(f"unsupported joint type {p.GetTypeName()} at {p.GetPath()}")
            self.joints.append((p.GetName(), b0[0] if b0 else None, b1[0], T0, T1, axis, lo, hi))
        self.movable = [j for j in self.joints if j[5] is not None]
        frames = [p for p in self.stage.Traverse() if p.GetName() == frame and p.IsA(UsdGeom.Xform)
                  and not p.HasAPI(UsdPhysics.RigidBodyAPI)]
        if len(frames) != 1:
            raise RuntimeError(f"expected one Xform named {frame}, found {len(frames)}")
        self.frame = frames[0]
        p = self.frame.GetParent()
        while p and not p.HasAPI(UsdPhysics.RigidBodyAPI):
            p = p.GetParent()
        if not p:
            raise RuntimeError(f"{self.frame.GetPath()} is not under a rigid body")
        self.frame_body = p.GetPath()
        self.T_body_frame = np.linalg.inv(self.authored(self.frame_body)) @ self.authored(self.frame.GetPath())

    def authored(self, path):
        return gf_to_np(self.cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(path)))

    def body_poses(self, q: dict):
        """World pose of every body from the joint chain. Root bodies take their authored pose."""
        W = {}
        pending = list(self.joints)
        while pending:
            progressed = False
            for jt in list(pending):
                name, b0, b1, T0, T1, axis, _, _ = jt
                if b0 is not None and b0 not in W:
                    if any(x[2] == b0 for x in pending):
                        continue
                    W[b0] = self.authored(b0)
                parent = W[b0] if b0 is not None else np.eye(4)
                Rq = joint_motion(axis, q.get(name, 0.0), name in self.prismatic) if axis is not None else np.eye(4)
                W[b1] = parent @ T0 @ Rq @ np.linalg.inv(T1)
                pending.remove(jt)
                progressed = True
            if not progressed:
                raise RuntimeError("joint graph has a cycle or a disconnected body")
        return W

    def frame_pose(self, q: dict):
        return self.body_poses(q)[self.frame_body] @ self.T_body_frame


# ------------------------------------------------------------------ URDF model (independent)

class UrdfChain:
    def __init__(self, path: Path, rename=lambda n: n):
        root = ET.parse(path).getroot()
        self.joints = {}
        for j in root.findall("joint"):          # top-level only (ros2_control also has <joint>)
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            r = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            ax = j.find("axis")
            self.joints[j.find("child").get("link")] = dict(
                name=rename(j.get("name")), parent=j.find("parent").get("link"), type=j.get("type"),
                T=T(rpy(*r), xyz), axis=[float(v) for v in ax.get("xyz").split()] if ax is not None else None)

    def link_pose(self, link, q: dict, base="base_link"):
        M = np.eye(4)
        while link != base:
            j = self.joints[link]
            Rq = (joint_motion(j["axis"], q.get(j["name"], 0.0), j["type"] == "prismatic")
                  if j["type"] in ("revolute", "continuous", "prismatic") else np.eye(4))
            M = j["T"] @ Rq @ M
            link = j["parent"]
        return M


# ------------------------------------------------------------------ checks

def check_consistency(chain: UsdChain):
    W = chain.body_poses({})
    rows = []
    for body, M in W.items():
        A = chain.authored(body)
        rows.append({"body": str(body).rsplit("/", 1)[-1], "pos_err_m": float(np.linalg.norm(M[:3, 3] - A[:3, 3])),
                     "rot_err_deg": rot_err_deg(M[:3, :3], A[:3, :3])})
    worst_p = max(r["pos_err_m"] for r in rows)
    worst_r = max(r["rot_err_deg"] for r in rows)
    ok = worst_p <= POS_TOL_MODEL and worst_r <= ROT_TOL_MODEL
    return {"status": "PASS" if ok else "FAIL", "max_pos_err_m": worst_p, "max_rot_err_deg": worst_r, "bodies": rows}


def check_urdf(chain: UsdChain, urdf: UrdfChain, frame_link: str, n: int, seed=0):
    rng = np.random.default_rng(seed)
    worst_p = worst_r = 0.0
    for k in range(n):
        q = {name: (0.0 if k == 0 else float(rng.uniform(lo, hi))) for name, *_, lo, hi in chain.movable}
        base = chain.body_poses(q)
        base_link = next(b for b in base if str(b).endswith("/base_link"))
        A = np.linalg.inv(base[base_link]) @ chain.frame_pose(q)
        B = urdf.link_pose(frame_link, q)
        worst_p = max(worst_p, float(np.linalg.norm(A[:3, 3] - B[:3, 3])))
        worst_r = max(worst_r, rot_err_deg(A[:3, :3], B[:3, :3]))
    ok = worst_p <= POS_TOL_MODEL and worst_r <= ROT_TOL_MODEL
    return {"status": "PASS" if ok else "FAIL", "configs": n, "max_pos_err_m": worst_p, "max_rot_err_deg": worst_r}


def check_zero_pose(chain: UsdChain, expected_mm, source):
    if expected_mm is None:
        return {"status": "SKIPPED", "reason": "no fk.expected_zero_pose_mm in spec"}
    W = chain.body_poses({})
    base_link = next(b for b in W if str(b).endswith("/base_link"))
    M = np.linalg.inv(W[base_link]) @ chain.frame_pose({})
    err = float(np.linalg.norm(M[:3, 3] - np.asarray(expected_mm, float) * 1e-3))
    return {"status": "PASS" if err <= POS_TOL_ZERO else "FAIL", "err_mm": err * 1e3,
            "expected_mm": list(expected_mm), "source": source}


def read_logs(data_dir: Path):
    rows = []
    for f in sorted(data_dir.glob("*.csv")):
        with f.open(newline="") as fh:
            for r in csv.DictReader(line for line in fh if not line.startswith("#")):
                rows.append((f.name, r))
    return rows


def check_logs(chain: UsdChain, data_dir: Path):
    rows = read_logs(data_dir) if data_dir.exists() else []
    if not rows:
        return {"status": "SKIPPED", "reason": f"no CSV logs in {data_dir.relative_to(REPO)} (see sources/MISSING.md)"}
    names = [j[0] for j in chain.movable]
    out, worst_p, worst_r = [], 0.0, 0.0
    for fname, r in rows:
        q = {n: (float(r[f"j{i + 1}_mm"]) * 1e-3 if n in chain.prismatic else math.radians(float(r[f"j{i + 1}_deg"])))
             for i, n in enumerate(names)}
        W = chain.body_poses(q)
        base_link = next(b for b in W if str(b).endswith("/base_link"))
        M = np.linalg.inv(W[base_link]) @ chain.frame_pose(q)
        p_real = np.array([float(r[k]) for k in ("x_mm", "y_mm", "z_mm")]) * 1e-3
        R_real = euler_mobile_xyz(*(math.radians(float(r[k])) for k in ("alpha_deg", "beta_deg", "gamma_deg")))
        ep, er = float(np.linalg.norm(M[:3, 3] - p_real)), rot_err_deg(M[:3, :3], R_real)
        worst_p, worst_r = max(worst_p, ep), max(worst_r, er)
        out.append({"file": fname, "pos_err_mm": round(ep * 1e3, 4), "rot_err_deg": round(er, 4)})
    return {"status": "PASS" if worst_p < POS_TOL_REAL else "FAIL", "samples": len(out),
            "max_pos_err_mm": worst_p * 1e3, "max_rot_err_deg": worst_r, "euler": EULER, "rows": out}


def write(out: Path, asset, res, zero_pose):
    out.mkdir(parents=True, exist_ok=True)
    (out / "fk.json").write_text(json.dumps(res | {"zero_pose": zero_pose}, indent=2))
    L = [f"# FK checks: {asset}", "", "| Check | Status | Detail |", "|---|---|---|"]
    c, u, g, z = res["consistency"], res["urdf"], res["logs"], res["cad_zero_pose"]
    L.append(f"| Zero pose vs independent measurement | {z['status']} | " + (
        z.get("reason") or f"error {z['err_mm']:.4f} mm vs {z['expected_mm']} mm ({z['source']})") + " |")
    L.append(f"| USD joints vs body xforms (q=0) | {c['status']} | max {c['max_pos_err_m'] * 1e6:.3f} um, "
             f"{c['max_rot_err_deg']:.2e} deg |")
    L.append(f"| USD vs source URDF ({u['configs']} configs) | {u['status']} | max {u['max_pos_err_m'] * 1e6:.3f} um, "
             f"{u['max_rot_err_deg']:.2e} deg |")
    L.append(f"| USD vs real robot logs | {g['status']} | " + (
        g.get("reason") or f"{g['samples']} poses, max {g['max_pos_err_mm']:.3f} mm (< 1 mm), "
                           f"orientation max {g['max_rot_err_deg']:.3f} deg ({g['euler']})") + " |")
    L += ["", "Flange pose at q = 0 in base_link (model, for reference against the manual):", "",
          f"- position (mm): {zero_pose['position_mm']}", f"- rotation matrix: {zero_pose['R']}",
          f"- mobile-XYZ Euler (deg): {zero_pose['euler_mobile_xyz_deg']}"]
    (out / "fk.md").write_text("\n".join(L) + "\n", encoding="utf-8")


def euler_from_R(R):
    """Mobile XYZ (R = Rx(a) Ry(b) Rz(c)). At b = +-90 deg (gimbal lock) a is set to 0."""
    b = math.asin(max(-1.0, min(1.0, R[0, 2])))
    if abs(R[0, 2]) > 1 - 1e-8:
        a, c = 0.0, math.atan2(R[1, 0], R[1, 1])
    else:
        a = math.atan2(-R[1, 2], R[2, 2])
        c = math.atan2(-R[0, 1], R[0, 0])
    return [round(math.degrees(x), 4) for x in (a, b, c)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--spec", required=True)
    ap.add_argument("--configs", type=int, default=200)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    import yaml                        # here, not at module level: the GPU runner imports UsdChain without PyYAML
    spec = yaml.safe_load(Path(a.spec).read_text())
    fk = spec["fk"]
    chain = UsdChain(REPO / spec["usd"], fk["frame"])
    rename = {k: v for k, v in (fk.get("urdf_joint_rename") or {}).items()}
    urdf = UrdfChain(REPO / fk["source_urdf"], lambda n: rename.get(n, n))
    res = {"cad_zero_pose": check_zero_pose(chain, fk.get("expected_zero_pose_mm"), fk.get("expected_zero_pose_source")),
           "consistency": check_consistency(chain),
           "urdf": check_urdf(chain, urdf, fk["urdf_frame_link"], a.configs),
           "logs": check_logs(chain, REPO / fk["data_dir"])}
    W = chain.body_poses({})
    base_link = next(b for b in W if str(b).endswith("/base_link"))
    M0 = np.linalg.inv(W[base_link]) @ chain.frame_pose({})
    zero = {"position_mm": [round(float(x) * 1e3, 4) for x in M0[:3, 3]], "R": np.round(M0[:3, :3], 6).tolist(),
            "euler_mobile_xyz_deg": euler_from_R(M0[:3, :3])}
    out = Path(a.out) if a.out else REPO / "results/checks" / spec["asset"]
    write(out, spec["asset"], res, zero)
    for k, v in res.items():
        print(f"{k}: {v['status']}" + (f" ({v['reason']})" if "reason" in v else ""))
    print(f"zero pose flange: {zero['position_mm']} mm, euler {zero['euler_mobile_xyz_deg']} -> {out / 'fk.md'}")
    return 1 if any(v["status"] == "FAIL" for v in res.values()) else 0


if __name__ == "__main__":
    sys.exit(main())
