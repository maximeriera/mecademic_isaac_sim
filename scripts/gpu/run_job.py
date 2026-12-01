"""Headless GPU job runner (runs inside the Isaac Sim container; started by scripts/gpu/bootstrap.sh).

  /isaac-sim/python.sh scripts/gpu/run_job.py --job <job.resolved.json> --repo /work --out /out

Also runs on CPU with --dry-run (no Isaac Sim): the same tasks against a pxr-only backend, which checks
the job, the asset, sampling, kinematic posing and camera framing before any GPU time is spent:

  python scripts/gpu/run_job.py --job jobs/session_01.yaml --dry-run [--out DIR]

Never hangs: a watchdog thread enforces startup_timeout_s and each task's timeout_s, writes what it has,
and hard-exits. Every task runs even if an earlier one failed (except after a startup failure), and
results are written after each task so a hard kill still leaves a report.

Outputs in --out: run.json, summary.md, kit.log (tail), tasks/<id>/... (CSV, PNG, frames for the MP4).
Exit: 0 all tasks PASS/INFO/SKIPPED/DRY, 1 any FAIL/ERROR, 2 startup failed, 3 watchdog timeout.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import threading
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "checks"), str(HERE.parent / "connector")]

OK_STATUSES = {"PASS", "INFO", "SKIPPED", "DRY"}


def utc():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def jsonable(x):
    if isinstance(x, dict):
        return {str(k): jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return jsonable(x.tolist())
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    if isinstance(x, float) and not math.isfinite(x):
        return str(x)
    return x


# ------------------------------------------------------------------ report + watchdog

class Report:
    def __init__(self, out: Path, job: dict, dry: bool):
        self.out = out
        self.data = {"job": job["name"], "session": job["session"], "dry_run": dry, "started_utc": utc(),
                     "finished_utc": None, "exit_code": None, "startup": None, "tasks": []}
        self.lock = threading.Lock()

    def task(self, row):
        with self.lock:
            self.data["tasks"] = [t for t in self.data["tasks"] if t["id"] != row["id"]] + [row]
        self.write()

    def write(self):
        with self.lock:
            d = jsonable(self.data)
            (self.out / "run.json").write_text(json.dumps(d, indent=2) + "\n", encoding="utf-8")
            L = [f"# {d['job']} (session {d['session']}){' DRY RUN' if d['dry_run'] else ''}", "",
                 f"Started {d['started_utc']}, finished {d['finished_utc'] or '(not finished)'}, "
                 f"exit code {d['exit_code']}.", ""]
            if d["startup"]:
                L += [f"Startup: {d['startup'].get('status')} in {d['startup'].get('duration_s')} s", ""]
            L += ["| Task | Kind | Status | Time (s) | Result |", "|---|---|---|---|---|"]
            for t in d["tasks"]:
                L.append(f"| {t['id']} | {t['kind']} | {t['status']} | {t.get('duration_s', '')} | "
                         f"{(t.get('summary') or t.get('error', '')).splitlines()[0][:160] if (t.get('summary') or t.get('error')) else ''} |")
            notes = [(t["id"], t["notes"]) for t in d["tasks"] if t.get("notes")]
            if notes:
                L += ["", "## Notes", ""]
                for tid, ns in notes:
                    L += [f"- **{tid}**: {n}" for n in ns]
            (self.out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")


class Watchdog:
    """Hard deadline per phase. On expiry: record TIMEOUT, write the report, os._exit(3)."""

    def __init__(self, report: Report):
        self.report = report
        self.deadline = None
        self.label = None
        self.started = None
        self.shutdown_code = None
        threading.Thread(target=self._loop, daemon=True).start()

    def arm(self, label, seconds):
        self.label, self.started, self.deadline = label, time.monotonic(), time.monotonic() + seconds

    def disarm(self):
        self.deadline = None

    def _loop(self):
        while True:
            time.sleep(0.5)
            if self.deadline is not None and time.monotonic() > self.deadline:
                msg = f"watchdog: {self.label} exceeded its timeout after {time.monotonic() - self.started:.0f} s"
                print(msg, file=sys.stderr, flush=True)
                if self.label == "shutdown":                  # results already written; keep the run's exit code
                    os._exit(self.shutdown_code)
                try:
                    if self.label == "startup":
                        self.report.data["startup"] = {"status": "TIMEOUT", "error": msg}
                    else:
                        self.report.task({"id": self.label, "kind": "?", "status": "TIMEOUT", "error": msg})
                    self.report.data["finished_utc"] = utc()
                    self.report.data["exit_code"] = 3
                    self.report.write()
                finally:
                    os._exit(3)


# ------------------------------------------------------------------ backends

def _attr(obj, *names):
    for n in names:
        if hasattr(obj, n):
            return getattr(obj, n)
    raise AttributeError(f"{type(obj).__name__} has none of {names}")


class IsaacPhysics:
    """omni.physics.tensors articulation view, stepped manually at 1/hz."""

    def __init__(self, app, root_path: str, hz: float):
        import omni.physics.tensors as tensors
        import omni.timeline
        import omni.usd
        self.app, self.dt, self.t = app, 1.0 / hz, 0.0
        self.setup = []                    # how the simulation view was obtained; differs between Isaac Sim versions
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.play()
        app.update()
        app.update()
        # Isaac Sim 6.2: playing the timeline does not attach the stage to PhysX ("Failed to get a valid attached
        # USD stage id from PhysX simulation"), so attach, load and start it explicitly, as SimulationManager does.
        self.stage_id = omni.usd.get_context().get_stage_id()
        self._sim = self._try("physx simulation interface", lambda: __import__(
            "omni.physx", fromlist=["x"]).get_physx_simulation_interface())
        self._attached = False
        if self._sim is not None:
            was = self._try("get_attached_stage", lambda: self._sim.get_attached_stage())
            if was != self.stage_id:
                self._try(f"attach_stage({self.stage_id})", lambda: self._sim.attach_stage(self.stage_id))
                self._attached = self._ok
        try:
            from omni.physx import get_physx_interface
            self._physx = get_physx_interface()
        except Exception as e:
            self._physx = None
            self.setup.append(f"get_physx_interface: {e!r}")
        if self._physx is not None:
            self._try("force_load_physics_from_usd", self._physx.force_load_physics_from_usd)
            self._try("start_simulation", self._physx.start_simulation)
            self._try("update_simulation(dt, 0)", lambda: self._physx.update_simulation(self.dt, 0.0))
            if self._ok:
                self.t = self.dt
        self.view = self._try("create_simulation_view(numpy, stage_id)",
                              lambda: tensors.create_simulation_view("numpy", stage_id=self.stage_id))
        if self.view is None:
            self.view = self._try("create_simulation_view(numpy)", lambda: tensors.create_simulation_view("numpy"))
        if self.view is None:
            def via_manager():
                from isaacsim.core.simulation_manager import SimulationManager
                SimulationManager.initialize_physics()
                return SimulationManager.get_physics_sim_view()
            self.view = self._try("SimulationManager.initialize_physics", via_manager)
        if self.view is None:
            raise RuntimeError("no physics simulation view; setup: " + "; ".join(self.setup))
        try:
            self.view.set_subspace_roots("/")
        except Exception:
            pass
        self.art = self.view.create_articulation_view(root_path)
        count = getattr(self.art, "count", None)
        if self.art is None or count != 1:
            raise RuntimeError(f"articulation view on {root_path}: count={count} (expected 1)")
        meta = getattr(self.art, "shared_metatype", self.art)
        self.dof_names = list(_attr(meta, "dof_names"))
        self.link_names = list(_attr(meta, "link_names"))
        try:
            from omni.physx import get_physx_interface
            self._physx = get_physx_interface()
            self.step_method = "omni.physx update_simulation(1/hz)"
        except Exception:
            self._physx = None
            self.step_method = "app.update() (timeline-driven; dt not controlled)"
        self._idx = np.array([0], dtype=np.int32)

    def _try(self, label, fn):
        """Run one setup step; record its outcome in self.setup, set self._ok, return its result (None on error)."""
        try:
            out = fn()
            self._ok = True
            self.setup.append(f"{label}: ok" + ("" if out is None else f" -> {out!r}"[:80]))
            return out
        except Exception as e:
            self._ok = False
            self.setup.append(f"{label}: {e!r}"[:200])
            return None

    def _set(self, fn, arr):
        data = np.asarray(arr, dtype=np.float32).reshape(1, -1)
        try:
            fn(data, self._idx)
        except TypeError:
            fn(data, self._idx.astype(np.uint32))

    def set_q(self, q):
        self._set(self.art.set_dof_positions, q)
        self._set(self.art.set_dof_velocities, np.zeros(len(self.dof_names)))

    def get_q(self):
        return np.asarray(self.art.get_dof_positions(), dtype=float)[0]

    def link_poses(self):
        return np.asarray(self.art.get_link_transforms(), dtype=float)[0]      # (links, 7) px py pz qx qy qz qw

    def step(self, n=1):
        for _ in range(n):
            if self._physx is not None:
                self._physx.update_simulation(self.dt, self.t)
            else:
                self.app.update()
            self.t += self.dt

    def read(self, name):
        return np.asarray(getattr(self.art, name)(), dtype=float)[0]

    def stop(self):
        try:
            self.view.invalidate()
        except Exception:
            pass
        if self._attached:                 # the next task opens a new stage and attaches that one
            try:
                self._sim.detach_stage()
            except Exception:
                pass
        self.timeline.stop()
        self.app.update()


class DryPhysics:
    """CPU stand-in: the articulation is the USD joint chain itself (exact FK, no dynamics)."""

    step_method = "dry run (no simulation)"
    setup = ["dry run"]

    def __init__(self, stage, chain):
        from fk import UsdPhysics
        self.chain = chain
        self.dof_names = [j[0] for j in chain.movable]
        bodies = [p for p in chain.body_poses({}) if stage.GetPrimAtPath(p).HasAPI(UsdPhysics.RigidBodyAPI)]
        self.link_paths = bodies
        self.link_names = [str(b).rsplit("/", 1)[-1] for b in bodies]
        self.q = np.zeros(len(self.dof_names))
        self.stage = stage

    def set_q(self, q):
        self.q = np.asarray(q, float).copy()

    def get_q(self):
        return self.q.copy()

    def link_poses(self):
        W = self.chain.body_poses(dict(zip(self.dof_names, self.q)))
        rows = []
        for p in self.link_paths:
            M = W[p]
            rows.append(list(M[:3, 3]) + quat_xyzw(M[:3, :3]))
        return np.array(rows)

    def step(self, n=1):
        pass

    def read(self, name):
        n = len(self.dof_names)
        if name == "get_dof_limits":
            return np.array([[lo, hi] for *_, lo, hi in self.chain.movable])
        if name == "get_dof_max_velocities":
            from scene import joint_attr
            return np.array([math.radians(joint_attr(self.stage, j, "newton:velocityLimit")[1] or 0.0)
                             for j in self.dof_names])
        if name in ("get_masses",):
            return np.full(len(self.link_names), np.nan)
        return np.full(n, np.nan)

    def stop(self):
        pass


def quat_xyzw(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


class IsaacRenderer:
    def __init__(self, app, camera_path, resolution):
        import omni.replicator.core as rep
        self.app, self.rep = app, rep
        try:
            rep.orchestrator.set_capture_on_play(False)
        except Exception:
            pass
        self.rp = rep.create.render_product(camera_path, tuple(int(v) for v in resolution))
        self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self.ann.attach([self.rp])

    def warmup(self, n):
        for _ in range(n):
            self.app.update()

    def capture(self, rt_subframes):
        self.rep.orchestrator.step(rt_subframes=int(rt_subframes))
        data = np.asarray(self.ann.get_data())
        if data.ndim != 3 or data.shape[2] < 3:
            raise RuntimeError(f"rgb annotator returned shape {data.shape}")
        return np.ascontiguousarray(data[..., :3], dtype=np.uint8)

    def close(self):
        for fn in (lambda: self.ann.detach(), lambda: self.rp.destroy()):
            try:
                fn()
            except Exception:
                pass


class DryRenderer:
    """CPU preview for --dry-run: points sampled uniformly on the visual mesh surfaces, projected through
    the scene camera with a depth buffer and Lambert shading. Checks camera framing, posing and the image
    path; says nothing about materials or RTX."""

    SAMPLES = 400_000

    def __init__(self, stage, resolution):
        from pxr import UsdGeom, UsdPhysics
        from scene import CAMERA, robot_prims
        self.stage, self.w, self.h = stage, int(resolution[0]), int(resolution[1])
        meshes = [UsdGeom.Mesh(q) for q in robot_prims(stage) if q.IsA(UsdGeom.Mesh)
                  and UsdGeom.Imageable(q).ComputePurpose() != UsdGeom.Tokens.guide
                  and not q.HasAPI(UsdPhysics.CollisionAPI)]
        tris = [self._triangles(m) for m in meshes]
        total = sum(float(a.sum()) for _, _, a in tris) or 1.0
        rng = np.random.default_rng(0)
        self.samples = []                                        # (mesh, local points, local normals)
        for m, (P, F, area) in zip(meshes, tris):
            n = int(self.SAMPLES * area.sum() / total)
            if n == 0:
                continue
            idx = rng.choice(len(F), n, p=area / area.sum())
            r1, r2 = np.sqrt(rng.random(n)), rng.random(n)
            a, b, c = P[F[idx, 0]], P[F[idx, 1]], P[F[idx, 2]]
            pts = (1 - r1)[:, None] * a + (r1 * (1 - r2))[:, None] * b + (r1 * r2)[:, None] * c
            nrm = np.cross(b - a, c - a)
            nrm /= np.linalg.norm(nrm, axis=1, keepdims=True).clip(1e-12)
            self.samples.append((m, pts, nrm))
        self.cam = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA))

    @staticmethod
    def _triangles(mesh):
        P = np.asarray(mesh.GetPointsAttr().Get(), float)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), int)
        idx = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), int)
        F, start = [], 0
        for c in counts:                                         # fan-triangulate polygons
            F += [(idx[start], idx[start + k], idx[start + k + 1]) for k in range(1, c - 1)]
            start += c
        F = np.array(F, int).reshape(-1, 3)
        area = 0.5 * np.linalg.norm(np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]]), axis=1)
        return P, F, area

    def warmup(self, n):
        pass

    def capture(self, rt_subframes):
        from pxr import UsdGeom
        from fk import gf_to_np
        cache = UsdGeom.XformCache()
        C = gf_to_np(cache.GetLocalToWorldTransform(self.cam.GetPrim()))
        f = self.cam.GetFocalLengthAttr().Get()
        ha, va = self.cam.GetHorizontalApertureAttr().Get(), self.cam.GetVerticalApertureAttr().Get()
        pts, nrms = [], []
        for m, P, N in self.samples:
            if m.ComputeVisibility() == UsdGeom.Tokens.invisible:
                continue
            M = gf_to_np(cache.GetLocalToWorldTransform(m.GetPrim()))
            pts.append(P @ M[:3, :3].T + M[:3, 3])
            nrms.append(N @ M[:3, :3].T)
        img = np.full((self.h, self.w, 3), 40, np.uint8)
        if not pts:
            self.in_frame = 0.0
            return img
        P, N = np.concatenate(pts), np.concatenate(nrms)
        Pc = (P - C[:3, 3]) @ C[:3, :3]                       # world -> camera (camera looks down -Z)
        z = -Pc[:, 2]
        keep = z > 1e-3
        u = ((f * Pc[keep, 0] / z[keep]) / (ha / 2) + 1) / 2 * self.w
        v = (1 - (f * Pc[keep, 1] / z[keep]) / (va / 2)) / 2 * self.h
        inside = (u >= 0) & (u < self.w) & (v >= 0) & (v < self.h)
        self.in_frame = float(inside.mean()) if inside.size else 0.0
        view = C[:3, 3] - P[keep][inside]
        view /= np.linalg.norm(view, axis=1, keepdims=True)
        shade = (50 + 190 * np.abs((N[keep][inside] * view).sum(axis=1))).astype(np.uint8)
        order = np.argsort(-z[keep][inside])                  # far to near: nearest sample wins the pixel
        img[v[inside][order].astype(int), u[inside][order].astype(int)] = shade[order, None]
        return img

    def close(self):
        pass


class Env:
    """Isaac Sim (dry=False) or pxr-only (dry=True) environment."""

    def __init__(self, dry: bool, app=None):
        self.dry, self.app = dry, app

    def new_stage(self, asset_usd: str):
        from pxr import Usd
        from scene import setup_stage
        if self.dry:
            stage = Usd.Stage.CreateInMemory()
        else:
            import omni.usd
            ctx = omni.usd.get_context()
            ctx.new_stage()
            self.app.update()
            stage = ctx.get_stage()
        setup_stage(stage, asset_usd)
        self.settle(2)
        return stage

    def settle(self, n=1):
        if not self.dry:
            for _ in range(n):
                self.app.update()

    def physics(self, stage, chain, hz):
        from scene import articulation_root
        root = articulation_root(stage)
        if self.dry:
            return DryPhysics(stage, chain)
        return IsaacPhysics(self.app, str(root.GetPath()), hz)

    def renderer(self, resolution, stage=None, preview=False):
        """Isaac: RTX via Replicator. Dry run: a point-projection preview if preview=True, else None."""
        from scene import CAMERA
        if self.dry:
            return DryRenderer(stage, resolution) if preview else None
        return IsaacRenderer(self.app, CAMERA, resolution)


# ------------------------------------------------------------------ tasks

class Ctx:
    def __init__(self, env: Env, job: dict, repo: Path, out: Path):
        self.env, self.job, self.repo, self.out = env, job, repo, out
        self.asset_usd = str((repo / job["asset"]["usd"]).resolve()).replace("\\", "/")
        self.frame = job["asset"]["fk_frame"]

    def task_dir(self, tid):
        d = self.out / "tasks" / tid
        d.mkdir(parents=True, exist_ok=True)
        return d

    def chain(self, stage):
        from fk import UsdChain
        return UsdChain(None, self.frame, stage=stage)


def write_csv(path: Path, header, rows):
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def task_env_report(ctx: Ctx, tid, p):
    info = {"python": sys.version.split()[0], "platform": platform.platform(), "dry_run": ctx.env.dry}
    if not ctx.env.dry:
        for label, fn in [
            ("isaac_sim_version", lambda: __import__("isaacsim.core.version", fromlist=["get_version"]).get_version()),
            ("isaac_sim_version_file", lambda: Path("/isaac-sim/VERSION").read_text().strip()),
            ("kit_version", lambda: __import__("omni.kit.app", fromlist=["get_app"]).get_app().get_build_version()),
            ("renderer", lambda: __import__("carb.settings", fromlist=["get_settings"]).get_settings().get("/renderer/active")),
            ("nvidia_smi", lambda: subprocess.run(["nvidia-smi", "--query-gpu=name,driver_version,memory.total",
                                                   "--format=csv,noheader"], capture_output=True, text=True,
                                                  timeout=20).stdout.strip()),
        ]:
            try:
                info[label] = fn()
            except Exception as e:
                info[label] = f"unavailable: {type(e).__name__}: {e}"
    mods = {}
    for m in ["pxr", "omni.physics.tensors", "omni.physx", "omni.replicator.core", "omni.timeline",
              "isaacsim.core.api", "isaacsim.core.prims", "isaacsim.core.experimental.prims", "yaml", "PIL"]:
        try:
            __import__(m)
            mods[m] = True
        except Exception:
            mods[m] = False
    info["modules"] = mods
    from pxr import Usd
    info["usd_version"] = ".".join(str(v) for v in Usd.GetVersion())
    (ctx.task_dir(tid) / "env.json").write_text(json.dumps(jsonable(info), indent=2) + "\n", encoding="utf-8")
    return {"status": "INFO", "summary": f"Isaac Sim {info.get('isaac_sim_version', 'n/a')}, USD {info['usd_version']}",
            "metrics": info}


def task_load_asset(ctx: Ctx, tid, p):
    from scene import add_physics_scene, bodies_without_mass, drive_count
    stage = ctx.env.new_stage(ctx.asset_usd)
    add_physics_scene(stage, 60, 9.81)
    ctx.env.settle(2)
    try:
        comp_errors = [str(e) for e in stage.GetCompositionErrors()]
    except Exception as e:
        comp_errors = [f"GetCompositionErrors unavailable: {e}"]
    chain = ctx.chain(stage)
    expected = ctx.job["asset"]["expected_joints"]
    usd_joints = [j[0] for j in chain.movable]
    phys = ctx.env.physics(stage, chain, 60)
    try:
        dofs = phys.dof_names
        lim = phys.read("get_dof_limits").reshape(-1, 2)
        usd_lim = {name: (lo, hi) for name, *_, lo, hi in chain.movable}
        lim_err = max(max(abs(lim[i][0] - usd_lim[d][0]), abs(lim[i][1] - usd_lim[d][1]))
                      for i, d in enumerate(dofs) if d in usd_lim) if set(dofs) <= set(usd_lim) else float("inf")
        masses = {}
        try:
            m = phys.read("get_masses")
            masses = {n: float(v) for n, v in zip(phys.link_names, m)}
        except Exception as e:
            masses = {"error": str(e)}
        no_mass = bodies_without_mass(stage)
        rows = [[n, masses.get(n, ""), "no MassAPI: PhysX-computed default, not data (MISSING M4/M5)"
                 if n in no_mass else "authored"] for n in phys.link_names]
        write_csv(ctx.task_dir(tid) / "links.csv", ["link", "physx_mass_kg", "mass_origin"], rows)
        ok_names = sorted(dofs) == sorted(expected) and usd_joints == expected
        ok_lim = lim_err < 1e-4
        notes = []
        if no_mass:
            notes.append(f"bodies without sourced mass (PhysX picks a default): {', '.join(no_mass)}")
        if comp_errors:
            notes.append(f"{len(comp_errors)} composition error(s)")
        metrics = {"dof_names": dofs, "link_names": phys.link_names, "usd_joints": usd_joints,
                   "max_limit_err_rad": lim_err, "composition_errors": comp_errors, "physx_masses_kg": masses,
                   "drives": drive_count(stage), "step_method": phys.step_method, "physics_setup": phys.setup}
        status = "PASS" if ok_names and ok_lim and not comp_errors else "FAIL"
        if ctx.env.dry:
            status = "DRY" if status == "PASS" else status
        return {"status": status, "metrics": metrics, "notes": notes,
                "summary": f"{len(dofs)} DOFs {dofs}; limits max err {lim_err:.2e} rad; drives {metrics['drives']}"}
    finally:
        phys.stop()


def _interpret(raw, newton_deg, probe_deg=None):
    """Which authored value (and unit) explains a tensor max-velocity reading?"""
    cands = {"newton:velocityLimit (rad/s)": math.radians(newton_deg), "newton:velocityLimit (deg/s)": newton_deg}
    if probe_deg is not None:
        cands |= {"physxJoint:maxJointVelocity (rad/s)": math.radians(probe_deg),
                  "physxJoint:maxJointVelocity (deg/s)": probe_deg}
    for label, v in cands.items():
        if v and abs(raw - v) <= 1e-3 * abs(v):
            return label
    return "unexplained (engine default?)"


def task_velocity_limit_probe(ctx: Ctx, tid, p):
    from pxr import Sdf
    from scene import add_physics_scene, joint_attr
    phases = {}
    for phase in ("A_newton_only", "B_newton_plus_physx_probe"):
        stage = ctx.env.new_stage(ctx.asset_usd)
        add_physics_scene(stage, 60, 9.81)
        chain = ctx.chain(stage)
        newton, probe = {}, {}
        for name in [j[0] for j in chain.movable]:
            prim, v = joint_attr(stage, name, "newton:velocityLimit")
            newton[name] = v
            if phase.startswith("B") and v is not None:
                probe[name] = float(v) * float(p["probe_scale"])
                prim.AddAppliedSchema("PhysxJointAPI")
                prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(probe[name])
        ctx.env.settle(2)
        phys = ctx.env.physics(stage, chain, 60)
        try:
            raw = phys.read("get_dof_max_velocities")
            rows = []
            for i, d in enumerate(phys.dof_names):
                rows.append({"joint": d, "raw": float(raw[i]), "newton_deg_s": newton.get(d),
                             "probe_deg_s": probe.get(d),
                             "explained_by": _interpret(float(raw[i]), newton.get(d) or 0.0, probe.get(d))})
            phases[phase] = rows
        finally:
            phys.stop()
    with (ctx.task_dir(tid) / "velocity_probe.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["phase", "joint", "raw", "newton_deg_s", "probe_deg_s", "explained_by"])
        w.writeheader()
        for ph, rows in phases.items():
            for r in rows:
                w.writerow({"phase": ph} | r)
    a = {r["explained_by"] for r in phases["A_newton_only"]}
    b = {r["explained_by"] for r in phases["B_newton_plus_physx_probe"]}
    verdict = (f"newton only -> {', '.join(sorted(a))}; with physxJoint:maxJointVelocity also set -> {', '.join(sorted(b))}")
    if ctx.env.dry:
        return {"status": "DRY", "summary": "authored values read; engine behaviour needs Isaac Sim", "metrics": phases}
    unambiguous = len(a) == 1 and len(b) == 1 and not any("unexplained" in x for x in b)
    notes = [verdict, "Use this to decide which attribute build_asset.py authors (audit warning, MISSING M9)."]
    return {"status": "PASS" if unambiguous else "FAIL", "summary": verdict, "metrics": phases, "notes": notes}


def task_kinematics_compare(ctx: Ctx, tid, p):
    from fk import quat_wxyz, rot_err_deg
    from scene import add_physics_scene, sample_configs, set_self_collisions
    stage = ctx.env.new_stage(ctx.asset_usd)
    add_physics_scene(stage, p["physics_hz"], 0.0)          # no gravity, no drives: nothing moves the arm
    set_self_collisions(stage, False)                        # random configs may self-intersect
    ctx.env.settle(2)
    chain = ctx.chain(stage)
    phys = ctx.env.physics(stage, chain, p["physics_hz"])
    try:
        names = phys.dof_names
        configs = sample_configs(chain, int(p["samples"]), int(p["seed"]), float(p["limit_margin"]))
        body_by_name = {str(b).rsplit("/", 1)[-1]: b for b in chain.body_poses({})}
        rows, worst_p, worst_r, worst_dq = [], 0.0, 0.0, 0.0
        for k, q in enumerate(configs):
            phys.set_q([q[n] for n in names])
            phys.step(1)
            q_read = phys.get_q()
            poses = phys.link_poses()
            W = chain.body_poses(dict(zip(names, q_read)))
            ep = er = 0.0
            for li, ln in enumerate(phys.link_names):
                if ln not in body_by_name:
                    continue
                px, py, pz, qx, qy, qz, qw = poses[li]
                M = W[body_by_name[ln]]
                ep = max(ep, float(np.linalg.norm(M[:3, 3] - [px, py, pz])))
                er = max(er, rot_err_deg(M[:3, :3], quat_wxyz(qw, qx, qy, qz)))
            dq = float(np.max(np.abs(q_read - [q[n] for n in names])))
            worst_p, worst_r, worst_dq = max(worst_p, ep), max(worst_r, er), max(worst_dq, dq)
            rows.append([k] + [round(math.degrees(q[n]), 6) for n in names]
                        + [round(math.degrees(v), 6) for v in q_read] + [ep, er, math.degrees(dq)])
        write_csv(ctx.task_dir(tid) / "kinematics.csv",
                  ["sample"] + [f"{n}_set_deg" for n in names] + [f"{n}_physx_deg" for n in names]
                  + ["max_link_pos_err_m", "max_link_rot_err_deg", "max_q_drift_deg"], rows)
        ok = worst_p <= p["pos_tol_m"] and worst_r <= p["rot_tol_deg"]
        metrics = {"samples": len(rows), "max_link_pos_err_m": worst_p, "max_link_rot_err_deg": worst_r,
                   "max_q_drift_deg": math.degrees(worst_dq), "step_method": phys.step_method, "physics_setup": phys.setup,
                   "matched_links": [ln for ln in phys.link_names if ln in body_by_name]}
        status = ("DRY" if ok else "FAIL") if ctx.env.dry else ("PASS" if ok else "FAIL")
        return {"status": status, "metrics": metrics,
                "summary": f"{len(rows)} configs: max link error {worst_p * 1e6:.2f} um, {worst_r:.2e} deg "
                           f"(tol {p['pos_tol_m'] * 1e6:g} um, {p['rot_tol_deg']:g} deg); q drift {math.degrees(worst_dq):.2e} deg"}
    finally:
        phys.stop()


def task_passive_drop(ctx: Ctx, tid, p):
    from scene import add_physics_scene
    stage = ctx.env.new_stage(ctx.asset_usd)
    add_physics_scene(stage, p["physics_hz"], 9.81)
    ctx.env.settle(2)
    chain = ctx.chain(stage)
    phys = ctx.env.physics(stage, chain, p["physics_hz"])
    try:
        names = phys.dof_names
        lims = {name: (lo, hi) for name, *_, lo, hi in chain.movable}
        base_i = phys.link_names.index("base_link")
        phys.set_q(np.zeros(len(names)))
        base0 = phys.link_poses()[base_i][:3].copy()
        steps = int(round(p["duration_s"] * p["physics_hz"]))
        rows, finite, base_drift, overshoot = [], True, 0.0, 0.0
        for k in range(steps + 1):
            if k:
                phys.step(1)
            if k % int(p["record_every"]) and k != steps:
                continue
            q = phys.get_q()
            base = phys.link_poses()[base_i][:3]
            finite &= bool(np.all(np.isfinite(q)) and np.all(np.isfinite(base)))
            base_drift = max(base_drift, float(np.linalg.norm(base - base0)))
            for n, v in zip(names, q):
                lo, hi = lims[n]
                overshoot = max(overshoot, lo - v, v - hi, 0.0)
            rows.append([round(k * phys.dt if hasattr(phys, "dt") else 0.0, 5)]
                        + [round(math.degrees(v), 4) for v in q] + list(np.round(base, 7)))
        write_csv(ctx.task_dir(tid) / "passive_drop.csv",
                  ["t_s"] + [f"{n}_deg" for n in names] + ["base_x_m", "base_y_m", "base_z_m"], rows)
        ok = finite and base_drift < 1e-6
        metrics = {"steps": steps, "finite": finite, "base_drift_m": base_drift,
                   "max_limit_overshoot_deg": math.degrees(overshoot), "final_q_deg": rows[-1][1:1 + len(names)],
                   "step_method": phys.step_method, "physics_setup": phys.setup}
        if ctx.env.dry:
            return {"status": "DRY", "metrics": metrics, "summary": "no dynamics in a dry run"}
        return {"status": "PASS" if ok else "FAIL", "metrics": metrics,
                "summary": f"{p['duration_s']} s under gravity, no drives: finite={finite}, base drift "
                           f"{base_drift:.2e} m, limit overshoot {math.degrees(overshoot):.3f} deg",
                "notes": ["Stability smoke test only: base_link/link_6 masses are PhysX defaults (MISSING M4/M5); "
                          "the motion itself is not meaningful yet."]}
    finally:
        phys.stop()


def _render_stage(ctx: Ctx, configs, resolution):
    from scene import add_render_scene, disable_physics, frame_camera
    stage = ctx.env.new_stage(ctx.asset_usd)
    chain = ctx.chain(stage)                      # read joints before they are disabled
    disable_physics(stage)
    add_render_scene(stage)
    cam = frame_camera(stage, chain, configs, resolution)
    ctx.env.settle(2)
    return stage, chain, cam


def task_render_poses(ctx: Ctx, tid, p):
    from scene import image_stats, outside_limits, pose_error, pose_robot, set_robot_visible, write_png
    probe = ctx.chain(ctx.env.new_stage(ctx.asset_usd))
    names = [j[0] for j in probe.movable]
    poses = {k: {n: math.radians(v) for n, v in zip(names, vals)} for k, vals in p["poses_deg"].items()}
    bad = {k: (f"{len(p['poses_deg'][k])} values for {len(names)} joints" if len(p["poses_deg"][k]) != len(names)
               else outside_limits(probe, q)) for k, q in poses.items()}
    bad = {k: v for k, v in bad.items() if v}
    if bad:
        return {"status": "FAIL", "summary": f"poses outside limits or wrong length: {bad}"}
    stage, chain, cam = _render_stage(ctx, list(poses.values()), p["resolution"])
    d = ctx.task_dir(tid)
    rend = ctx.env.renderer(p["resolution"], stage, preview=True)
    shots, worst = {}, 0.0
    try:
        if rend:
            rend.warmup(int(p["warmup_frames"]))
            set_robot_visible(stage, False)
            ctx.env.settle(1)
            bg = rend.capture(p["rt_subframes"])
            write_png(d / ("background_preview.png" if ctx.env.dry else "background.png"), bg)
            set_robot_visible(stage, True)
        for k, q in poses.items():
            W = pose_robot(stage, chain, q)
            ctx.env.settle(1)
            ep, er = pose_error(stage, W)
            worst = max(worst, ep)
            row = {"pose_err_m": ep, "pose_err_deg": er}
            if rend:
                rgb = rend.capture(p["rt_subframes"])
                write_png(d / (f"{k}_preview.png" if ctx.env.dry else f"{k}.png"), rgb)
                row |= image_stats(rgb, bg)
                if ctx.env.dry:
                    row["points_in_frame"] = round(rend.in_frame, 4)
            shots[k] = row
    finally:
        if rend:
            rend.close()
    (d / "camera.json").write_text(json.dumps(cam, indent=2) + "\n", encoding="utf-8")
    pose_ok = worst < 1e-6
    metrics = {"camera": cam, "shots": shots}
    img_ok = all(s.get("ok") for s in shots.values())
    if ctx.env.dry:
        framed = all(s.get("points_in_frame", 0) > 0.999 for s in shots.values())
        return {"status": "DRY" if pose_ok and img_ok and framed else "FAIL", "metrics": metrics,
                "summary": f"{len(shots)} poses authored, max pose error {worst:.1e} m; point preview "
                           f"{'fully in frame' if framed else 'CLIPPED'} (no RTX in dry run)"}
    img_ok = all(s.get("ok") for s in shots.values())
    return {"status": "PASS" if pose_ok and img_ok else "FAIL", "metrics": metrics,
            "summary": f"{len(shots)} PNG; blank-frame check {'ok' if img_ok else 'FAILED'}; pose error {worst:.1e} m",
            "notes": ["Check the PNGs by eye against the real robot's finish (MISSING M15)."]}


def _render_frames(ctx: Ctx, tid, p, frames, fps):
    """Pose + render every frame (kinematic, physics disabled); PNGs for the MP4 the bootstrap encodes.
    Returns (metrics, status, summary) common to the frame-sequence tasks."""
    from scene import image_stats, pose_error, pose_robot, set_robot_visible, write_png
    stage, chain, cam = _render_stage(ctx, frames[:: max(1, len(frames) // 60)], p["resolution"])
    d = ctx.task_dir(tid)
    fdir = d / "frames"
    rend = ctx.env.renderer(p["resolution"])
    worst, checked, blank = 0.0, 0, 0
    try:
        if rend:
            fdir.mkdir(exist_ok=True)
            rend.warmup(int(p["warmup_frames"]))
            set_robot_visible(stage, False)
            ctx.env.settle(1)
            bg = rend.capture(p["rt_subframes"])
            set_robot_visible(stage, True)
        for i, q in enumerate(frames):
            W = pose_robot(stage, chain, q)
            ctx.env.settle(1)
            if i % 10 == 0:
                worst = max(worst, pose_error(stage, W)[0])
            if rend:
                rgb = rend.capture(p["rt_subframes"])
                write_png(fdir / f"{i:05d}.png", rgb)
                if i % 30 == 0:
                    checked += 1
                    blank += 0 if image_stats(rgb, bg)["ok"] else 1
                if i == len(frames) // 2:
                    write_png(d / "poster.png", rgb)
    finally:
        if rend:
            rend.close()
    (d / "camera.json").write_text(json.dumps(cam, indent=2) + "\n", encoding="utf-8")
    metrics = {"frames": len(frames), "fps": fps, "max_pose_err_m": worst, "camera": cam}
    if ctx.env.dry:
        return (metrics, "DRY" if worst < 1e-6 else "FAIL",
                f"{len(frames)} frames posed, max pose error {worst:.1e} m (no render in dry run)")
    (d / "video.json").write_text(json.dumps({"fps": fps, "frames": "frames/%05d.png", "mp4": f"{tid}.mp4"}) + "\n")
    metrics["blank_frames_of_checked"] = [blank, checked]
    return (metrics, "PASS" if worst < 1e-6 and blank == 0 else "FAIL",
            f"{len(frames)} frames at {fps} fps ({blank}/{checked} sampled frames blank); bootstrap encodes {tid}.mp4")


def task_render_sweep(ctx: Ctx, tid, p):
    from scene import sweep_configs
    probe = ctx.chain(ctx.env.new_stage(ctx.asset_usd))
    frames = sweep_configs(probe, p["fps"], p["seconds_per_joint"], p["amplitude_frac"])
    metrics, status, summary = _render_frames(ctx, tid, p, frames, p["fps"])
    return {"status": status, "metrics": metrics, "summary": summary}


def task_replay_joint_states(ctx: Ctx, tid, p):
    """Replay a connector recording (scripts/connector/bridge.py --record) on the asset, kinematically.

    Checks the recording's joints are the asset's and every sample is inside the asset's joint limits, writes
    the flange path (USD FK) per frame, and renders the replay to an MP4 like render_sweep.
    """
    from jointstate import Trajectory, read_recording
    from scene import outside_limits
    rec = read_recording(ctx.repo / p["recording"])
    probe = ctx.chain(ctx.env.new_stage(ctx.asset_usd))
    names = [j[0] for j in probe.movable]
    got = rec.states[0].name
    if sorted(got) != sorted(names):
        return {"status": "FAIL", "summary": f"recording joints {got} are not the asset joints {names}",
                "metrics": {"recording_info": rec.info}}
    traj = Trajectory(rec.states, names)
    bad = sorted({v for q in (dict(zip(names, x)) for x in traj.q) for v in outside_limits(probe, q)})
    frames = traj.resample(p["fps"], p["speed"], p["max_seconds"])
    d = ctx.task_dir(tid)
    rows = []
    for i, q in enumerate(frames):
        xyz = probe.frame_pose(q)[:3, 3]
        rows.append([round(i / p["fps"] * p["speed"], 4)]
                    + [round(q[n] * 1e3 if n in probe.prismatic else math.degrees(q[n]), 4) for n in names]
                    + [round(float(v) * 1e3, 4) for v in xyz])
    write_csv(d / "flange_path.csv", ["t_s"] + [f"{n}_{'mm' if n in probe.prismatic else 'deg'}" for n in names]
              + ["flange_x_mm", "flange_y_mm", "flange_z_mm"], rows)
    metrics, status, summary = _render_frames(ctx, tid, p, frames, p["fps"])
    dt = [b - a for a, b in zip(traj.t, traj.t[1:])]
    metrics |= {"recording": p["recording"], "recording_info": rec.info, "samples": len(traj.t),
                "duration_s": traj.duration, "median_dt_ms": sorted(dt)[len(dt) // 2] * 1e3 if dt else None,
                "outside_limits": bad[:20], "outside_limits_count": len(bad)}
    if bad:
        status = "FAIL"
        summary = f"{len(bad)} joint values outside the asset limits (first: {bad[0]}); " + summary
    sim = rec.info.get("simulation_mode", "?")
    return {"status": status, "metrics": metrics,
            "summary": f"{traj.duration:.1f} s recording ({len(traj.t)} samples, robot simulation mode {sim}): "
                       + summary}


TASKS = {
    "env_report": task_env_report,
    "load_asset": task_load_asset,
    "velocity_limit_probe": task_velocity_limit_probe,
    "kinematics_compare": task_kinematics_compare,
    "passive_drop": task_passive_drop,
    "render_poses": task_render_poses,
    "render_sweep": task_render_sweep,
    "replay_joint_states": task_replay_joint_states,
}


# ------------------------------------------------------------------ main

def load_job(path: Path, repo: Path) -> dict:
    if path.suffix == ".json":
        return json.loads(path.read_text(encoding="utf-8"))
    import jobfile                                         # YAML: CPU side only (needs PyYAML)
    job = jobfile.load(path)
    err = jobfile.validate(job, repo)
    if err:
        sys.exit("invalid job file:\n  " + "\n  ".join(err))
    return jobfile.resolve(job, repo)


def copy_kit_log(out: Path, limit=5_000_000):
    try:
        import carb.settings
        src = carb.settings.get_settings().get("/log/file")
        if src and Path(src).is_file():
            data = Path(src).read_bytes()
            (out / "kit.log").write_bytes(data[-limit:])
    except Exception as e:
        (out / "kit.log").write_text(f"could not copy Kit log: {e}\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--job", required=True, help="resolved JSON (container) or job YAML (CPU dry run)")
    ap.add_argument("--repo", default=str(HERE.parents[1]))
    ap.add_argument("--out", help="output dir (default: results/<session>/dryrun for --dry-run)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--only", help="comma-separated task ids")
    a = ap.parse_args(argv)
    repo = Path(a.repo).resolve()
    job = load_job(Path(a.job), repo)
    out = Path(a.out) if a.out else repo / "results" / job["session_dir"] / "dryrun"
    if not a.out and not a.dry_run:
        sys.exit("--out is required outside --dry-run")
    out.mkdir(parents=True, exist_ok=True)
    tasks = [t for t in job["tasks"] if not a.only or t["id"] in a.only.split(",")]

    report = Report(out, job, a.dry_run)
    dog = Watchdog(report)
    app = None
    t0 = time.monotonic()
    if not a.dry_run:
        dog.arm("startup", job["startup_timeout_s"])
        try:
            try:
                from isaacsim import SimulationApp
            except ImportError:
                from omni.isaac.kit import SimulationApp      # pre-4.5 fallback
            app = SimulationApp({"headless": True})
            report.data["startup"] = {"status": "PASS", "duration_s": round(time.monotonic() - t0, 1)}
        except Exception:
            report.data["startup"] = {"status": "ERROR", "duration_s": round(time.monotonic() - t0, 1),
                                      "error": traceback.format_exc()}
            report.data["finished_utc"], report.data["exit_code"] = utc(), 2
            report.write()
            print(report.data["startup"]["error"], file=sys.stderr, flush=True)
            os._exit(2)
        dog.disarm()
    else:
        report.data["startup"] = {"status": "DRY", "duration_s": 0.0}
    report.write()

    env = Env(a.dry_run, app)
    ctx = Ctx(env, job, repo, out)
    for task in tasks:
        tid, kind = task["id"], task["kind"]
        print(f"[{utc()}] task {tid} ({kind}) ...", flush=True)
        dog.arm(tid, task["timeout_s"])
        t1 = time.monotonic()
        try:
            row = TASKS[kind](ctx, tid, task["params"])
        except Exception:
            row = {"status": "ERROR", "error": traceback.format_exc()}
        dog.disarm()
        row = {"id": tid, "kind": kind, "duration_s": round(time.monotonic() - t1, 1)} | row
        report.task(row)
        print(f"[{utc()}] task {tid}: {row['status']} {row.get('summary', '')}", flush=True)
        if row["status"] == "ERROR":
            print(row["error"], file=sys.stderr, flush=True)

    code = 0 if all(t["status"] in OK_STATUSES for t in report.data["tasks"]) else 1
    report.data["finished_utc"], report.data["exit_code"] = utc(), code
    report.write()
    if app is not None:
        copy_kit_log(out)
        dog.shutdown_code = code
        dog.arm("shutdown", 60)                 # SimulationApp.close() can hang; results are already written
        try:
            app.close()
        except Exception:
            pass
    print(f"done: exit {code} -> {out / 'summary.md'}", flush=True)
    sys.stdout.flush()
    os._exit(code)


if __name__ == "__main__":
    main()
