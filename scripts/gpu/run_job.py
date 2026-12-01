"""Headless GPU job runner (runs inside the Isaac Sim container; started by scripts/gpu/bootstrap.sh).

  /isaac-sim/python.sh scripts/gpu/run_job.py --job <job.resolved.json> --repo /work --out /out

Also runs on CPU with --dry-run (no Isaac Sim): the same tasks against a pxr-only backend, which checks
the job, the asset, sampling, kinematic posing and camera framing before any GPU time is spent:

  python scripts/gpu/run_job.py --job jobs/session_01.yaml --dry-run [--out DIR]

Never hangs: a watchdog thread enforces startup_timeout_s and each task's timeout_s, writes what it has,
and hard-exits. Every task runs even if an earlier one failed (except after a startup failure), and
results are written after each task so a hard kill still leaves a report. A TIMEOUT row carries the main
thread's stack; --resume continues an existing run.json with the tasks it does not list yet (bootstrap.sh
restarts the container that way after a task timeout).

Outputs in --out: run.json, summary.md, kit.log (tail; kit-<task>[-<attempt>].log per process with --one-task, also on a watchdog timeout), tasks/<id>/... (CSV, PNG, frames for the MP4).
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
sys.path[:0] = [str(HERE), str(HERE.parent / "checks")]

OK_STATUSES = {"PASS", "INFO", "SKIPPED", "DRY"}
MAX_ATTEMPTS = 2      # a task that hit the watchdog is retried once, first thing in the restarted process


def pending_tasks(run_tasks: list, job_tasks: list) -> list:
    """Job tasks still to run on --resume: never recorded, or TIMEOUT with attempts left.
    bootstrap.sh applies the same rule on the host (it cannot import this module) to decide on a restart."""
    rows = {t["id"]: t for t in run_tasks}
    return [t for t in job_tasks if t["id"] not in rows
            or (rows[t["id"]]["status"] == "TIMEOUT" and rows[t["id"]].get("attempt", 1) < MAX_ATTEMPTS)]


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
    def __init__(self, out: Path, job: dict, dry: bool, resume: bool = False):
        """resume=True continues an existing run.json (after a watchdog timeout the bootstrap restarts the
        container for the tasks not yet recorded); each restart is listed under "restarts"."""
        self.out = out
        self.lock = threading.Lock()
        self.resumed = resume and (out / "run.json").is_file()
        if self.resumed:
            self.data = json.loads((out / "run.json").read_text(encoding="utf-8"))
        else:
            self.data = {"job": job["name"], "session": job["session"], "dry_run": dry, "started_utc": utc(),
                         "finished_utc": None, "exit_code": None, "startup": None, "tasks": []}

    def row(self, tid):
        return next((t for t in self.data["tasks"] if t["id"] == tid), None)

    def begin_process(self):
        """This process will run tasks: list it under "restarts" when it continues an earlier run.json."""
        if self.resumed:
            self.data.setdefault("restarts", []).append({"utc": utc(), "after_exit_code": self.data.get("exit_code"),
                                                         "startup": None})
            self.data["finished_utc"] = self.data["exit_code"] = None

    def set_startup(self, info):
        if self.resumed:
            self.data["restarts"][-1]["startup"] = info
        else:
            self.data["startup"] = info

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
            for r in d.get("restarts", []):
                s = r.get("startup") or {}
                why = " after a watchdog timeout" if r.get("after_exit_code") == 3 else ""
                L += [f"Process started {r['utc']}{why}: startup {s.get('status')} in {s.get('duration_s')} s", ""]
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
        self.on_timeout = None             # e.g. copy the Kit log before the process exits
        threading.Thread(target=self._loop, daemon=True).start()

    def arm(self, label, seconds, kind="?", extra=None):
        self.label, self.kind, self.extra = label, kind, extra or {}
        self.started, self.deadline = time.monotonic(), time.monotonic() + seconds

    def disarm(self):
        self.deadline = None

    @staticmethod
    def main_stack():
        """Where the main thread is stuck: the Python line that called into the blocking native call."""
        frame = sys._current_frames().get(threading.main_thread().ident)
        return "".join(traceback.format_stack(frame)) if frame is not None else "(main thread stack unavailable)"

    def _loop(self):
        while True:
            time.sleep(0.5)
            if self.deadline is not None and time.monotonic() > self.deadline:
                msg = f"watchdog: {self.label} exceeded its timeout after {time.monotonic() - self.started:.0f} s"
                stack = self.main_stack()
                print(msg + "\nmain thread stack at timeout:\n" + stack, file=sys.stderr, flush=True)
                if self.label == "shutdown":                  # results already written; keep the run's exit code
                    os._exit(self.shutdown_code)
                try:
                    if self.label == "startup":
                        self.report.set_startup({"status": "TIMEOUT", "error": msg, "stack": stack})
                    else:
                        self.report.task({"id": self.label, "kind": self.kind, **self.extra, "status": "TIMEOUT", "error": msg,
                                          "stack": stack})
                    self.report.data["finished_utc"] = utc()
                    self.report.data["exit_code"] = 3
                    self.report.write()
                    if self.on_timeout:
                        self.on_timeout()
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

    # PhysX writes simulated poses back to USD after each step by default; the tasks read poses from the tensor
    # view, so turn that off while a view is alive (restored in stop()). Fewer USD change notices per step.
    USD_WRITEBACK = ("/physics/updateToUsd", "/physics/updateVelocitiesToUsd")

    def __init__(self, app, root_path: str, hz: float):
        import omni.timeline
        self.app, self.dt, self.t = app, 1.0 / hz, 0.0
        self.setup = []                    # how the simulation view was obtained; differs between Isaac Sim versions
        self._attached, self._sim, self._physx, self.view = False, None, None, None
        self._started = False              # start_simulation() succeeded: stop() must reset_simulation()
        self._saved_settings = {}
        self.timeline = omni.timeline.get_timeline_interface()
        try:
            self._init(root_path)
        except BaseException:
            self.stop()                    # never leave the timeline playing or a stage attached for later tasks
            raise

    def _init(self, root_path):
        import omni.physics.tensors as tensors
        import omni.usd
        app = self.app
        try:
            import carb.settings
            s = carb.settings.get_settings()
            for key in self.USD_WRITEBACK:
                self._saved_settings[key] = s.get(key)
                s.set_bool(key, False)
            self.setup.append(f"USD write-back off ({', '.join(self.USD_WRITEBACK)}; was {self._saved_settings})")
        except Exception as e:
            self.setup.append(f"USD write-back settings: {e!r}")
        self.timeline.play()
        app.update()
        app.update()
        # Isaac Sim 6.2: playing the timeline does not attach the stage to PhysX ("Failed to get a valid attached
        # USD stage id from PhysX simulation"), so attach, load and start it explicitly, as SimulationManager does.
        self.stage_id = omni.usd.get_context().get_stage_id()
        self._sim = self._try("physx simulation interface", lambda: __import__(
            "omni.physx", fromlist=["x"]).get_physx_simulation_interface())
        if self._sim is not None:
            was = self._try("get_attached_stage", lambda: self._sim.get_attached_stage())
            if was != self.stage_id:
                self._try(f"attach_stage({self.stage_id})", lambda: self._sim.attach_stage(self.stage_id))
                self._attached = self._ok
        try:
            from omni.physx import get_physx_interface
            self._physx = get_physx_interface()
        except Exception as e:
            self.setup.append(f"get_physx_interface: {e!r}")
        if self._physx is not None:
            self._try("force_load_physics_from_usd", self._physx.force_load_physics_from_usd)
            self._try("start_simulation", self._physx.start_simulation)
            self._started = self._ok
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
        self.fixed_base = getattr(meta, "fixed_base", None)     # PhysX's own view of the articulation base
        self.step_method = ("omni.physx update_simulation(1/hz)" if self._physx is not None
                            else "app.update() (timeline-driven; dt not controlled)")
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

    def forward_kinematics(self):
        """Update link poses from the joint positions just set, without a dynamics step. Returns the method."""
        fn = getattr(self.view, "update_articulations_kinematic", None)
        if fn is not None:
            fn()
            return "SimulationView.update_articulations_kinematic()"
        self.step(1)
        return self.step_method + " (1 step; no kinematic update in this API)"

    def step(self, n=1):
        for _ in range(n):
            if self._physx is not None:
                self._physx.update_simulation(self.dt, self.t)
            else:
                self.app.update()
            self.t += self.dt

    def read(self, name):
        return np.asarray(getattr(self.art, name)(), dtype=float)[0]

    # --- drives and dynamics (session 2). Joint quantities in rad, rad/s, N m; gains per rad.

    def get_qd(self):
        return np.asarray(self.art.get_dof_velocities(), dtype=float)[0]

    def set_targets(self, q, qd=None):
        self._set(self.art.set_dof_position_targets, q)
        self._set(self.art.set_dof_velocity_targets, np.zeros(len(self.dof_names)) if qd is None else qd)

    def set_efforts(self, tau):
        self._set(_attr(self.art, "set_dof_actuation_forces", "set_dof_efforts"), tau)

    def gain_scale(self, usd_stiffness_per_deg):
        """Tensor stiffness units: read back what the USD drives were authored with (per degree). Returns the
        factor f with tensor value = K_per_rad * f (1.0 if the tensor API is per rad, pi/180 if per degree)."""
        k = self.read("get_dof_stiffnesses")
        ratio = float(np.median(k / usd_stiffness_per_deg))
        self.gain_units = {"usd_per_deg": usd_stiffness_per_deg, "tensor_read": k.tolist(), "ratio": ratio}
        return ratio * math.pi / 180.0

    def set_gains(self, K_per_rad, D_per_rad, scale):
        self._set(self.art.set_dof_stiffnesses, np.asarray(K_per_rad, float) * scale)
        self._set(self.art.set_dof_dampings, np.asarray(D_per_rad, float) * scale)

    def gravity_forces(self):
        return self.read_any("get_generalized_gravity_forces", "get_gravity_compensation_forces")

    def mass_matrix(self):
        M = self.read_any("get_generalized_mass_matrices", "get_mass_matrices")
        n = len(self.dof_names)
        return M.reshape(n, n) if M.size == n * n else M

    def read_any(self, *names):
        return np.asarray(_attr(self.art, *names)(), dtype=float)[0]

    def stop(self):
        """Tear down in the reverse order of setup; safe on a partly built object and more than once.

        Session 1 runs 3 and 4: the first app.update() after the next task opened a new stage hung, after a
        teardown that never reset the simulation started with start_simulation(). Each step is logged before
        it runs, so if one blocks, the log's last teardown line and the watchdog stack name it."""
        def step(label, fn):
            print(f"[{utc()}] physics teardown: {label}", flush=True)
            try:
                fn()
            except Exception as e:
                print(f"[{utc()}] physics teardown: {label} failed: {e!r}", flush=True)

        if self.view is not None:
            step("invalidate simulation view", self.view.invalidate)
            self.view = None
        step("timeline stop + update", lambda: (self.timeline.stop(), self.app.update()))
        if self._started and self._physx is not None:
            step("reset_simulation", self._physx.reset_simulation)
            self._started = False
        if self._attached:                 # the next task opens a new stage and attaches that one
            step("detach_stage", self._sim.detach_stage)
            self._attached = False
            step("update after detach", self.app.update)
        if self._saved_settings:
            def restore():
                import carb.settings
                st = carb.settings.get_settings()
                for key, was in self._saved_settings.items():
                    if was is not None:
                        st.set_bool(key, bool(was))
            step("restore USD write-back settings", restore)
            self._saved_settings = {}


class DryPhysics:
    """CPU stand-in: the articulation is the USD joint chain itself (exact FK, no dynamics)."""

    step_method = "dry run (no simulation)"
    setup = ["dry run"]

    def __init__(self, stage, chain):
        from fk import UsdPhysics
        from scene import fixed_base_by_layout
        self.fixed_base = fixed_base_by_layout(stage)             # what PhysX should report for this layout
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

    def forward_kinematics(self):
        return "dry run (USD joint chain FK)"

    def link_poses(self):
        W = self.chain.body_poses(dict(zip(self.dof_names, self.q)))
        rows = []
        for p in self.link_paths:
            M = W[p]
            rows.append(list(M[:3, 3]) + quat_xyzw(M[:3, :3]))
        return np.array(rows)

    def step(self, n=1):
        pass

    # --- drives and dynamics: ideal tracking, CPU rigid-body model (the dry run checks plumbing, not dynamics)
    dt = 1.0 / 240

    def get_qd(self):
        return np.zeros(len(self.dof_names))

    def set_targets(self, q, qd=None):
        self.q = np.asarray(q, float).copy()

    def set_efforts(self, tau):
        pass

    def gain_scale(self, usd_stiffness_per_deg):
        self.gain_units = {"dry run": "assumed per rad"}
        return 1.0

    def set_gains(self, K_per_rad, D_per_rad, scale):
        pass

    def _model(self):
        from scene import body_inertials, joint_dynamics
        return joint_dynamics(self.chain, body_inertials(self.stage), dict(zip(self.dof_names, self.q)))

    def gravity_forces(self):
        d = self._model()
        return np.array([d[n]["hold_Nm"] for n in self.dof_names])

    def mass_matrix(self):
        d = self._model()
        return np.diag([d[n]["inertia_kgm2"] for n in self.dof_names])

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

    MAX_EMPTY = 30                         # cold RTX: the first steps can return no image (session 1 run 5)

    def capture(self, rt_subframes):
        """One frame; steps again while the annotator has no image yet (shader/material loading on a fresh
        process), up to MAX_EMPTY times. self.empty_steps counts the extra steps over the whole task."""
        for attempt in range(self.MAX_EMPTY + 1):
            self.rep.orchestrator.step(rt_subframes=int(rt_subframes))
            data = np.asarray(self.ann.get_data())
            if data.ndim == 3 and data.shape[2] >= 3 and data.size:
                self.empty_steps = getattr(self, "empty_steps", 0) + attempt
                return np.ascontiguousarray(data[..., :3], dtype=np.uint8)
        raise RuntimeError(f"rgb annotator returned shape {data.shape} after {self.MAX_EMPTY + 1} steps")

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


RENDER_KINDS = {"render_poses", "render_sweep", "render_replay"}
MATERIAL_SYNC = ("/rtx/materialDb/syncLoads", "/rtx/hydra/materialSyncLoads")


def rendering_off() -> list[str]:
    """Stop RTX work in a process that only runs physics. Session 1 run 7: every hang was app.update() blocked on
    "Waiting for RtPso async group async compilation" (RTX compiling the robot's shaders for the hidden viewport,
    with sync material loads), up to 115 s, in tasks that render nothing. Returns what was done, for run.json."""
    done = []
    try:
        from omni.kit.viewport.utility import get_active_viewport
        vp = get_active_viewport()
        if vp is None:
            done.append("no active viewport")
        else:
            vp.updates_enabled = False
            done.append(f"viewport updates_enabled={vp.updates_enabled}")
    except Exception as e:
        done.append(f"viewport: {e!r}"[:160])
    try:
        import carb.settings
        s = carb.settings.get_settings()
        for key in MATERIAL_SYNC:
            s.set_bool(key, False)
        done.append(f"{', '.join(MATERIAL_SYNC)} = False")
    except Exception as e:
        done.append(f"material sync loads: {e!r}"[:160])
    return done


class Env:
    """Isaac Sim (dry=False) or pxr-only (dry=True) environment. render=False: a physics-only process."""

    def __init__(self, dry: bool, app=None, render: bool = True):
        self.dry, self.app, self.render = dry, app, render
        self.rendering_log = []

    def new_stage(self, asset_usd: str):
        from pxr import Usd
        from scene import setup_stage
        if self.dry:
            stage = Usd.Stage.CreateInMemory()
        else:
            import omni.usd
            ctx = omni.usd.get_context()
            ctx.new_stage()
            if not self.render:
                self.rendering_log = rendering_off()     # the new stage may come with a new viewport
                print(f"[{utc()}] rendering off for this physics-only process: {self.rendering_log}", flush=True)
            self.app.update()
            stage = ctx.get_stage()
        setup_stage(stage, asset_usd)
        self.settle(2)
        return stage

    def probe_stage(self, asset_usd: str):
        """pxr-only stage with the asset, for reading joints before building the real scene. Never opened in Kit:
        in GPU session 1 the render tasks opened a Kit stage for this, and replacing it with the render stage
        hung app.update() (stills, twice) once RTX had started loading the asset's materials."""
        from pxr import Usd
        from scene import setup_stage
        stage = Usd.Stage.CreateInMemory()
        setup_stage(stage, asset_usd)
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
        import omni.timeline                       # renders are posed kinematically; a playing timeline would
        omni.timeline.get_timeline_interface().stop()   # let PhysX/Replicator advance the scene between frames
        self.app.update()
        return IsaacRenderer(self.app, CAMERA, resolution)


# ------------------------------------------------------------------ tasks

class Ctx:
    def __init__(self, env: Env, job: dict, repo: Path, out: Path):
        self.env, self.job, self.repo, self.out = env, job, repo, out
        self.asset_usd = str((repo / job["asset"]["usd"]).resolve()).replace("\\", "/")
        self.frame = job["asset"]["fk_frame"]
        self.one_task = False              # set by --one-task: this process ends after the task
        self.asset_gains = {}              # {joint: (K, D) per rad} of the asset's drives, read by _drive_stage
        self.payload = {}                  # the payload _drive_stage merged into the flange body, if any

    def release(self, phys):
        """End-of-task physics teardown. Skipped when the process ends after this task (--one-task): in Isaac Sim
        6.2 the app.update() after a teardown hung in session 1, and process exit frees everything anyway."""
        if self.one_task and not self.env.dry:
            print(f"[{utc()}] physics teardown skipped: one task per process", flush=True)
            return
        phys.stop()

    def task_dir(self, tid):
        d = self.out / "tasks" / tid
        d.mkdir(parents=True, exist_ok=True)
        return d

    def chain(self, stage):
        from fk import UsdChain
        return UsdChain(None, self.frame, stage=stage)

    def max_force(self) -> dict:
        """{joint: N m} drive torque limits: the applied `effort_Nm` of the asset's joint-limits table."""
        rel = self.job["asset"].get("joint_limits_table")
        if not rel:
            return {}
        import yaml
        table = yaml.safe_load((self.repo / rel).read_text(encoding="utf-8"))["joints"]
        return {j: float(r["effort_Nm"]["values"][r["effort_Nm"]["apply"]])
                for j, r in table.items() if r.get("effort_Nm", {}).get("apply")}

    def previous(self, tid) -> dict | None:
        """An earlier task's row from this run's run.json (tasks run in separate processes)."""
        path = self.out / "run.json"
        if not path.is_file():
            return None
        return next((t for t in json.loads(path.read_text(encoding="utf-8"))["tasks"] if t["id"] == tid), None)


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
        ok_base = phys.fixed_base is not False                    # None: this API does not report it
        notes = []
        if phys.fixed_base is None:
            notes.append("PhysX did not report fixed_base; passive_drop's base drift is the check")
        if no_mass:
            notes.append(f"bodies without sourced mass (PhysX picks a default): {', '.join(no_mass)}")
        if comp_errors:
            notes.append(f"{len(comp_errors)} composition error(s)")
        metrics = {"dof_names": dofs, "link_names": phys.link_names, "usd_joints": usd_joints,
                   "max_limit_err_rad": lim_err, "fixed_base": phys.fixed_base, "composition_errors": comp_errors, "physx_masses_kg": masses,
                   "drives": drive_count(stage), "step_method": phys.step_method, "physics_setup": phys.setup}
        status = "PASS" if ok_names and ok_lim and ok_base and not comp_errors else "FAIL"
        if ctx.env.dry:
            status = "DRY" if status == "PASS" else status
        return {"status": status, "metrics": metrics, "notes": notes,
                "summary": f"{len(dofs)} DOFs {dofs}; limits max err {lim_err:.2e} rad; fixed base "
                           f"{phys.fixed_base}; drives {metrics['drives']}"}
    finally:
        ctx.release(phys)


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
            own = prim.GetAttribute("physxJoint:maxJointVelocity")
            if phase.startswith("A") and own and own.HasAuthoredValue():
                own.Block()                # the asset authors both attributes: phase A must see Newton's alone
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
            if phase.startswith("A"):
                phys.stop()                # phase B runs in this process: always tear down between the phases
            else:
                ctx.release(phys)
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
    ctx.env.settle(1)                                        # separate settles: a hang's stack names the edit
    set_self_collisions(stage, False)                        # random configs may self-intersect
    ctx.env.settle(1)
    chain = ctx.chain(stage)
    phys = ctx.env.physics(stage, chain, p["physics_hz"])
    try:
        names = phys.dof_names
        configs = sample_configs(chain, int(p["samples"]), int(p["seed"]), float(p["limit_margin"]))
        body_by_name = {str(b).rsplit("/", 1)[-1]: b for b in chain.body_poses({})}
        rows, worst_p, worst_r, worst_dq = [], 0.0, 0.0, 0.0
        fk_method = None
        for k, q in enumerate(configs):
            phys.set_q([q[n] for n in names])
            fk_method = phys.forward_kinematics()     # no dynamics step: poses straight from the set joint values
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
                   "max_q_drift_deg": math.degrees(worst_dq), "fk_method": fk_method, "physics_setup": phys.setup,
                   "matched_links": [ln for ln in phys.link_names if ln in body_by_name]}
        status = ("DRY" if ok else "FAIL") if ctx.env.dry else ("PASS" if ok else "FAIL")
        return {"status": status, "metrics": metrics,
                "summary": f"{len(rows)} configs: max link error {worst_p * 1e6:.2f} um, {worst_r:.2e} deg "
                           f"(tol {p['pos_tol_m'] * 1e6:g} um, {p['rot_tol_deg']:g} deg); q drift {math.degrees(worst_dq):.2e} deg"}
    finally:
        ctx.release(phys)


def task_passive_drop(ctx: Ctx, tid, p):
    from scene import add_physics_scene, zero_drives
    stage = ctx.env.new_stage(ctx.asset_usd)
    add_physics_scene(stage, p["physics_hz"], 9.81)
    zero_drives(stage)                                   # the asset's drives would hold the arm: no drives here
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
                "notes": ["Stability smoke test only: no drives, so the arm falls to its limits; the motion is not a "
                          "result. base_link/link_6 inertials are derived (MISSING M4/M5), not measured."]}
    finally:
        ctx.release(phys)


def _render_stage(ctx: Ctx, configs, p, payload=None):
    from scene import add_payload_visual, add_render_scene, disable_physics, frame_camera
    stage = ctx.env.new_stage(ctx.asset_usd)
    chain = ctx.chain(stage)                      # read joints before they are disabled
    disable_physics(stage)
    if payload:                                   # before framing: the camera keeps the payload in view too
        add_payload_visual(stage, chain, payload.get("payload_offset_m") or (0, 0, 0),
                           payload.get("payload_radius_m"), payload.get("payload_height_m"))
    add_render_scene(stage, p["lighting"])
    cam = frame_camera(stage, chain, configs, p["resolution"], fill=float(p["fill"]))
    cam["lighting"] = p["lighting"]
    ctx.env.settle(2)
    return stage, chain, cam


def task_render_poses(ctx: Ctx, tid, p):
    from scene import (image_stats, outside_limits, pose_error, pose_robot, set_lighting, set_robot_visible,
                       write_png)
    probe = ctx.chain(ctx.env.probe_stage(ctx.asset_usd))
    names = [j[0] for j in probe.movable]
    poses = {k: {n: math.radians(v) for n, v in zip(names, vals)} for k, vals in p["poses_deg"].items()}
    bad = {k: (f"{len(p['poses_deg'][k])} values for {len(names)} joints" if len(p["poses_deg"][k]) != len(names)
               else outside_limits(probe, q)) for k, q in poses.items()}
    bad = {k: v for k, v in bad.items() if v}
    if bad:
        return {"status": "FAIL", "summary": f"poses outside limits or wrong length: {bad}"}
    stage, chain, cam = _render_stage(ctx, list(poses.values()), p)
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
        variants = {}                             # look comparison: every pose under each lighting preset
        for name in p["lighting_variants"]:
            set_lighting(stage, name)             # also checks the preset name in a dry run
            if not rend or ctx.env.dry:
                continue
            ctx.env.settle(1)
            rend.warmup(5)
            (d / "lighting").mkdir(exist_ok=True)
            for k, q in poses.items():
                pose_robot(stage, chain, q)
                ctx.env.settle(1)
                rgb = rend.capture(p["rt_subframes"])
                write_png(d / "lighting" / f"{name}_{k}.png", rgb)
                variants[f"{name}_{k}"] = {"mean": round(float(rgb.mean()), 2), "std": round(float(rgb.std()), 2)}
    finally:
        if rend:
            rend.close()
    (d / "camera.json").write_text(json.dumps(cam, indent=2) + "\n", encoding="utf-8")
    pose_ok = worst < 1e-6
    metrics = {"camera": cam, "shots": shots, "lighting_variants": variants,
               "empty_render_steps": getattr(rend, "empty_steps", 0)}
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


def task_render_sweep(ctx: Ctx, tid, p):
    from scene import image_stats, pose_error, pose_robot, set_robot_visible, sweep_configs, write_png
    probe = ctx.chain(ctx.env.probe_stage(ctx.asset_usd))
    frames = sweep_configs(probe, p["fps"], p["seconds_per_joint"], p["amplitude_frac"])
    stage, chain, cam = _render_stage(ctx, frames[:: max(1, len(frames) // 60)], p)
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
    metrics = {"frames": len(frames), "fps": p["fps"], "max_pose_err_m": worst, "camera": cam,
               "empty_render_steps": getattr(rend, "empty_steps", 0)}
    if ctx.env.dry:
        return {"status": "DRY" if worst < 1e-6 else "FAIL", "metrics": metrics,
                "summary": f"{len(frames)} frames posed, max pose error {worst:.1e} m (no render in dry run)"}
    (d / "video.json").write_text(json.dumps({"fps": p["fps"], "frames": "frames/%05d.png", "mp4": f"{tid}.mp4"}) + "\n")
    ok = worst < 1e-6 and blank == 0
    return {"status": "PASS" if ok else "FAIL", "metrics": metrics | {"blank_frames_of_checked": [blank, checked]},
            "summary": f"{len(frames)} frames at {p['fps']} fps ({blank}/{checked} sampled frames blank); "
                       f"bootstrap encodes {tid}.mp4"}


def task_render_replay(ctx: Ctx, tid, p):
    """Render the joint motion a trajectory_tracking task recorded (tracking.csv in this run) to an MP4: PhysX in
    one process, RTX in another (render processes compile shaders; physics-only ones must not). Frames are the
    recorded joint angles resampled to fps; error_gain > 1 exaggerates the deviation from the command
    (shown = target + gain * (actual - target)) so sub-millimetre errors become visible."""
    from scene import image_stats, pose_robot, set_robot_visible, write_png
    src = ctx.out / "tasks" / p["source"] / "tracking.csv"
    if not src.is_file():
        return {"status": "FAIL", "summary": f"no {src.relative_to(ctx.out)}: run the source task first"}
    with src.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    frac = float(p["speed_frac"])
    rows = [r for r in rows if abs(float(r["speed_frac"]) - frac) < 1e-9]
    if not rows:
        return {"status": "FAIL", "summary": f"{p['source']}: no rows at speed_frac {frac}"}
    probe = ctx.chain(ctx.env.probe_stage(ctx.asset_usd))
    names = [j[0] for j in probe.movable]
    t = np.array([float(r["t_s"]) for r in rows])
    q = np.radians([[float(r[f"{n}_deg"]) for n in names] for r in rows])
    qt = np.radians([[float(r[f"{n}_target_deg"]) for n in names] for r in rows])
    g = float(p["error_gain"])
    shown = qt + g * (q - qt)
    n_frames = int(math.floor((t[-1] - t[0]) * p["fps"] * float(p["slow_motion"]))) + 1
    ts = t[0] + np.arange(n_frames) / (p["fps"] * float(p["slow_motion"]))
    frames = [dict(zip(names, (float(np.interp(x, t, shown[:, k])) for k in range(len(names))))) for x in ts]
    payload = ((ctx.previous(p["source"]) or {}).get("metrics") or {}).get("payload") or {}
    stage, chain, cam = _render_stage(ctx, frames[:: max(1, len(frames) // 60)], p, payload)
    d = ctx.task_dir(tid)
    fdir = d / "frames"
    rend = ctx.env.renderer(p["resolution"])
    blank, checked = 0, 0
    try:
        if rend:
            fdir.mkdir(exist_ok=True)
            rend.warmup(int(p["warmup_frames"]))
            set_robot_visible(stage, False)
            ctx.env.settle(1)
            bg = rend.capture(p["rt_subframes"])
            set_robot_visible(stage, True)
        for i, qf in enumerate(frames):
            pose_robot(stage, chain, qf)
            ctx.env.settle(1)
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
    err = np.degrees(np.abs(q - qt)).max(axis=0)
    metrics = {"source": p["source"], "speed_frac": frac, "frames": n_frames, "fps": p["fps"],
               "slow_motion": float(p["slow_motion"]), "error_gain": g, "sim_duration_s": round(float(t[-1] - t[0]), 3),
               "max_joint_err_deg": dict(zip(names, np.round(err, 4).tolist())), "payload": payload, "camera": cam,
               "empty_render_steps": getattr(rend, "empty_steps", 0)}
    label = (f"{p['source']} at {frac:g} x speed" + (f", deviation x{g:g}" if g != 1 else "")
             + (f", {float(p['slow_motion']):g}x slow motion" if float(p["slow_motion"]) != 1 else ""))
    if ctx.env.dry:
        return {"status": "DRY", "metrics": metrics, "summary": f"{n_frames} frames posed from {label} (no render)"}
    (d / "video.json").write_text(json.dumps({"fps": p["fps"], "frames": "frames/%05d.png", "mp4": f"{tid}.mp4",
                                              "label": label}) + "\n")
    return {"status": "PASS" if blank == 0 else "FAIL", "metrics": metrics | {"blank_frames_of_checked": [blank, checked]},
            "summary": f"{n_frames} frames: {label}; bootstrap encodes {tid}.mp4"}


# ------------------------------------------------------------------ session 2: dynamics and drives

def _deg(v):
    return [round(math.degrees(float(x)), 4) for x in v]


def _drive_stage(ctx: Ctx, hz, gravity: bool, edit=None, p=None):
    """Stage with a physics scene, drives on every joint (torque limits from the asset's table), no self-collision.
    `edit(stage)` runs before the chain is read (e.g. to change joint limits). A task's payload_kg/payload_offset_m
    (if p has them) merge a point payload into the flange body; ctx.payload records it."""
    from scene import (add_drives, add_payload, add_physics_scene, drive_gains, set_gravity_enabled,
                       set_self_collisions)
    stage = ctx.env.new_stage(ctx.asset_usd)
    ctx.asset_gains = drive_gains(stage)             # per rad; trajectory_tracking can use them (gains_from: asset)
    add_physics_scene(stage, hz, 9.81)
    set_self_collisions(stage, False)
    set_gravity_enabled(stage, gravity)
    maxf = ctx.max_force()
    add_drives(stage, maxf, stiffness_per_deg=1.0)
    if edit:
        edit(stage)
    chain = ctx.chain(stage)
    q = p or {}
    ctx.payload = add_payload(stage, chain, float(q.get("payload_kg") or 0.0), q.get("payload_offset_m") or (0, 0, 0),
                              float(q.get("payload_radius_m") or 0.0), float(q.get("payload_height_m") or 0.0))
    ctx.env.settle(2)
    phys = ctx.env.physics(stage, chain, hz)
    return stage, chain, phys, maxf


def _inertia_at(stage, chain, names, q):
    from scene import body_inertials, joint_dynamics
    d = joint_dynamics(chain, body_inertials(stage), dict(zip(names, q)))
    return np.array([d[n]["inertia_kgm2"] for n in names]), np.array([d[n]["hold_Nm"] for n in names])


def _gravity_sign(phys, hold_cpu):
    """+1 if PhysX reports the torque that holds the arm (counteracts gravity), -1 if the gravity torque itself."""
    g = phys.gravity_forces()
    return (1.0 if np.abs(g - hold_cpu).sum() <= np.abs(g + hold_cpu).sum() else -1.0), g


def task_dynamics_compare(ctx: Ctx, tid, p):
    """PhysX vs a CPU rigid-body model built from the USD inertials, over sampled configurations: the torque that
    holds each joint against gravity, and the joint-space inertia diagonal. Checks that PhysX reads the masses as
    authored. Also: the largest holding torque per joint against the continuous torque rating."""
    from scene import add_physics_scene, body_inertials, joint_dynamics, sample_configs, set_self_collisions
    stage = ctx.env.new_stage(ctx.asset_usd)
    add_physics_scene(stage, p["physics_hz"], 9.81)
    set_self_collisions(stage, False)
    ctx.env.settle(2)
    chain = ctx.chain(stage)
    inert = body_inertials(stage)
    configs = sample_configs(chain, int(p["samples"]), int(p["seed"]), float(p["limit_margin"]))
    maxf = ctx.max_force()
    phys = ctx.env.physics(stage, chain, p["physics_hz"])
    try:
        names = phys.dof_names
        rows, hold_err, inert_err, sign_votes = [], 0.0, 0.0, []
        worst_hold = np.zeros(len(names))
        for i, q in enumerate(configs):
            qv = np.array([q[n] for n in names])
            phys.set_q(qv)
            phys.forward_kinematics()
            cpu = joint_dynamics(chain, inert, q)
            hold = np.array([cpu[n]["hold_Nm"] for n in names])
            I = np.array([cpu[n]["inertia_kgm2"] for n in names])
            g = phys.gravity_forces()
            M = phys.mass_matrix()
            Md = np.diag(M) if M.ndim == 2 else M
            sign_votes.append(1.0 if np.abs(g - hold).sum() <= np.abs(g + hold).sum() else -1.0)
            hold_err = max(hold_err, float(np.abs(sign_votes[-1] * g - hold).max()))
            inert_err = max(inert_err, float((np.abs(Md - I) / np.maximum(np.abs(I), 1e-6)).max()))
            worst_hold = np.maximum(worst_hold, np.abs(hold))
            rows.append([i] + _deg(qv) + list(np.round(hold, 5)) + list(np.round(sign_votes[-1] * g, 5))
                        + list(np.round(I, 7)) + list(np.round(Md, 7)))
        write_csv(ctx.task_dir(tid) / "dynamics.csv",
                  ["sample"] + [f"{n}_deg" for n in names] + [f"{n}_hold_cpu_Nm" for n in names]
                  + [f"{n}_hold_physx_Nm" for n in names] + [f"{n}_inertia_cpu" for n in names]
                  + [f"{n}_inertia_physx" for n in names], rows)
        cont = {n: 0.5 * maxf[n] for n in names if n in maxf}   # continuous = 50% of acceleration torque (manual)
        margin = {n: round(float(cont[n] / worst_hold[k]), 2) if worst_hold[k] > 1e-9 else None
                  for k, n in enumerate(names) if n in cont}
        sign = "holding torque (counteracts gravity)" if np.mean(sign_votes) > 0 else "gravity torque"
        metrics = {"samples": len(configs), "max_hold_err_Nm": hold_err, "max_inertia_rel_err": inert_err,
                   "physx_gravity_forces_are": sign,
                   "max_hold_Nm": dict(zip(names, np.round(worst_hold, 4).tolist())),
                   "continuous_torque_Nm": cont, "continuous_over_max_hold": margin}
        if ctx.env.dry:
            return {"status": "DRY", "metrics": metrics, "summary": "CPU model only: max hold torque "
                    f"{metrics['max_hold_Nm']} N m; continuous/hold margin {margin}"}
        hold_ok = hold_err <= float(p["hold_tol_Nm"])
        inert_ok = inert_err <= float(p["inertia_tol_rel"])
        tight = [n for n, m in margin.items() if m is not None and m < 1.0]
        notes = [f"joints whose continuous rating is below the worst holding torque: {tight}"] if tight else []
        return {"status": "PASS" if hold_ok and inert_ok else "FAIL", "metrics": metrics, "notes": notes,
                "summary": f"{len(configs)} configs: hold torque err {hold_err:.2e} N m, inertia rel err "
                           f"{inert_err:.2e}; PhysX reports the {sign}; continuous/hold margin {margin}"}
    finally:
        ctx.release(phys)


def task_joint_range_probe(ctx: Ctx, tid, p):
    """Author a joint range (e.g. the manual's +-36,000 deg on joint_6) and check PhysX: the limits it reads back,
    and whether a position drive takes the joint past +-2 pi without wrapping."""
    from scene import set_joint_limits_deg
    j, (lo, hi) = p["joint"], p["range_deg"]
    stage, chain, phys, maxf = _drive_stage(ctx, p["physics_hz"], False,
                                            edit=lambda st: set_joint_limits_deg(st, j, lo, hi))
    try:
        names = phys.dof_names
        k = names.index(j)
        lim = phys.read("get_dof_limits").reshape(-1, 2)[k]
        scale = phys.gain_scale(1.0)
        q0 = np.zeros(len(names))
        I, _ = _inertia_at(stage, chain, names, q0)
        wn = 2 * math.pi * float(p["natural_freq_hz"])
        phys.set_gains(I * wn ** 2, 2 * wn * I, scale)
        phys.set_q(q0)
        reached = []
        for t_deg in p["targets_deg"]:
            target = q0.copy()
            target[k] = math.radians(t_deg)
            phys.set_targets(target)
            phys.step(int(round(float(p["settle_s"]) * p["physics_hz"])))
            reached.append({"target_deg": t_deg, "reached_deg": round(math.degrees(phys.get_q()[k]), 3)})
        qs = q0.copy()
        qs[k] = math.radians(p["targets_deg"][-1])
        phys.set_q(qs)
        readback = round(math.degrees(phys.get_q()[k]), 3)
        lim_deg = [round(math.degrees(x), 3) for x in lim]
        lim_ok = (abs(lim_deg[0] - lo) <= 1e-3 * max(1.0, abs(lo))
                  and abs(lim_deg[1] - hi) <= 1e-3 * max(1.0, abs(hi)))
        reach_ok = all(abs(r["reached_deg"] - r["target_deg"]) <= float(p["reach_tol_deg"]) for r in reached)
        metrics = {"joint": j, "authored_deg": [lo, hi], "physx_limits_deg": lim_deg, "drive": reached,
                   "set_q_readback_deg": readback, "gain_units": getattr(phys, "gain_units", None)}
        if ctx.env.dry:
            return {"status": "DRY", "metrics": metrics,
                    "summary": f"{j} limits authored {lo}..{hi} deg; read back {lim_deg} (USD, dry run)"}
        ok = lim_ok and reach_ok
        return {"status": "PASS" if ok else "FAIL", "metrics": metrics,
                "summary": f"{j}: PhysX limits {lim_deg} deg (authored {lo}..{hi}); drive reached "
                           f"{[r['reached_deg'] for r in reached]} for targets {p['targets_deg']}; set_q readback "
                           f"{readback} deg",
                "notes": ["PASS: the asset can carry the manual's range (MISSING M8)." if ok
                          else "Keep the asset's narrower range (MISSING M8)."]}
    finally:
        ctx.release(phys)


def _step_metrics(t, y, step, band_frac):
    """Rise 10-90 %, overshoot %, settling time into +-band, final error; y is the response minus its start."""
    y = np.asarray(y) / step

    def first(cond):
        idx = np.flatnonzero(cond)
        return float(t[idx[0]]) if idx.size else None

    t10, t90 = first(y >= 0.1), first(y >= 0.9)
    outside = np.flatnonzero(np.abs(y - 1.0) > band_frac)
    if not outside.size:
        settle = 0.0
    elif outside[-1] + 1 < len(t):
        settle = float(t[outside[-1] + 1])
    else:
        settle = None                                   # still outside the band at the end of the record
    return {"rise_s": round(t90 - t10, 4) if t10 is not None and t90 is not None else None,
            "overshoot_pct": round(max(0.0, float(y.max()) - 1.0) * 100, 3),
            "settle_s": None if settle is None else round(settle, 4),
            "final_err_pct": round(abs(float(y[-1]) - 1.0) * 100, 3)}


def task_drive_step_response(ctx: Ctx, tid, p):
    """Per joint, a small position step at each candidate natural frequency (critically damped by default: gains
    K = I wn^2, D = 2 zeta wn I with I the joint's inertia at the pose). Recommends, per joint, the fastest
    frequency that stays inside the overshoot and torque limits."""
    hz = p["physics_hz"]
    stage, chain, phys, maxf = _drive_stage(ctx, hz, bool(p["gravity"]), p=p)
    try:
        names = phys.dof_names
        scale = phys.gain_scale(1.0)
        q0 = np.radians(np.asarray(p["pose_deg"], float))
        I, _ = _inertia_at(stage, chain, names, q0)
        step = math.radians(float(p["step_deg"]))
        n_hold, n_rec = int(round(float(p["hold_s"]) * hz)), int(round(float(p["record_s"]) * hz))
        t = np.arange(1, n_rec + 1) / hz
        zeta, results, rows = float(p["damping_ratio"]), {}, []
        for f in p["natural_freq_hz"]:
            wn = 2 * math.pi * float(f)
            K, D = I * wn ** 2, 2 * zeta * wn * I
            for k, n in enumerate(names):
                phys.set_gains(K, D, scale)
                phys.set_q(q0)
                phys.set_targets(q0)
                phys.step(n_hold)
                start = phys.get_q()
                target = q0.copy()
                target[k] += step
                phys.set_targets(target)
                y, peak, coupling = [], 0.0, 0.0
                for _ in range(n_rec):
                    phys.step(1)
                    q, qd = phys.get_q(), phys.get_qd()
                    y.append(q[k] - start[k])
                    peak = max(peak, abs(K[k] * (target[k] - q[k]) - D[k] * qd[k]))
                    others = np.delete(q - start, k)
                    coupling = max(coupling, float(np.abs(others).max()) if others.size else 0.0)
                m = _step_metrics(t, y, step, float(p["settle_band_pct"]) / 100)
                predicted = K[k] * step                    # drive torque at the step instant
                m |= {"peak_torque_Nm": round(peak, 4), "predicted_peak_Nm": round(predicted, 4),
                      "max_force_Nm": maxf.get(n), "coupling_deg": round(math.degrees(coupling), 4),
                      "K_per_rad": float(K[k]), "D_per_rad": float(D[k]), "inertia_kgm2": float(I[k])}
                m["torque_limited"] = bool(maxf.get(n) is not None and max(peak, predicted) >= maxf[n] * 0.999)
                results.setdefault(n, {})[f"{float(f):g}"] = m
                rows.append([n, f] + [m[c] for c in ("rise_s", "overshoot_pct", "settle_s", "final_err_pct",
                                                    "peak_torque_Nm", "predicted_peak_Nm", "coupling_deg")])
        write_csv(ctx.task_dir(tid) / "step_response.csv",
                  ["joint", "natural_freq_hz", "rise_s", "overshoot_pct", "settle_s", "final_err_pct",
                   "peak_torque_Nm", "predicted_peak_Nm", "coupling_deg"], rows)
        rec = {}
        for n, per in results.items():
            ok = [f for f, m in per.items() if not m["torque_limited"] and (
                ctx.env.dry or (m["overshoot_pct"] <= float(p["overshoot_max_pct"]) and m["settle_s"] is not None))]
            if ok:
                f = max(ok, key=float)
                m = per[f]
                rec[n] = {"natural_freq_hz": float(f), "damping_ratio": zeta, "K_per_rad": m["K_per_rad"],
                          "D_per_rad": m["D_per_rad"], "inertia_kgm2": m["inertia_kgm2"],
                          "at_grid_max": float(f) == max(float(x) for x in p["natural_freq_hz"])}
        metrics = {"pose_deg": p["pose_deg"], "step_deg": p["step_deg"], "gravity": bool(p["gravity"]),
                   "payload": ctx.payload,
                   "results": results, "recommended": rec, "gain_units": getattr(phys, "gain_units", None),
                   "max_force_Nm": maxf}
        summary = "recommended natural frequency (Hz; >= : grid maximum, could go higher): " + ", ".join(
            (f"{n} {'>=' if rec[n]['at_grid_max'] else ''}{rec[n]['natural_freq_hz']:g}" if n in rec else f"{n} none")
            for n in names)
        if ctx.env.dry:
            return {"status": "DRY", "metrics": metrics, "summary": "torque check only (ideal tracking): " + summary}
        return {"status": "PASS" if len(rec) == len(names) else "FAIL", "metrics": metrics, "summary": summary,
                "notes": ["Gains are per rad (K N m/rad, D N m s/rad) at the step pose; the inertia changes with the "
                          "pose, so trajectory_tracking checks them along real moves."]}
    finally:
        ctx.release(phys)


def task_trajectory_tracking(ctx: Ctx, tid, p):
    """Rest-to-rest quintic moves through a pose sequence at fractions of the joint speed limits, with the gains
    from an earlier drive_step_response task (or a fixed natural frequency). Gravity on; optional gravity and
    velocity feedforward and acceleration (inverse-dynamics) feedforward, as a real controller would have. Reports joint and flange tracking error (position and
    orientation: joint_6 turns the tool about the flange axis without moving the flange point) and torque."""
    from fk import rot_err_deg
    from scene import joint_attr, quintic
    hz = p["physics_hz"]
    stage, chain, phys, maxf = _drive_stage(ctx, hz, True, p=p)
    try:
        names = phys.dof_names
        scale = phys.gain_scale(1.0)
        if p.get("gains_from") == "asset":            # the drives authored in the asset (sources/<asset>/drives.yaml)
            rec = {n: {"K_per_rad": k, "D_per_rad": d} for n, (k, d) in ctx.asset_gains.items()}
        else:
            prev = ctx.previous(p["gains_from"]) if p.get("gains_from") else None
            rec = ((prev or {}).get("metrics") or {}).get("recommended") or {}
        q_home = np.zeros(len(names))
        I, hold0 = _inertia_at(stage, chain, names, q_home)
        wn_default = 2 * math.pi * float(p["natural_freq_hz"])
        K = np.array([rec[n]["K_per_rad"] if n in rec else I[k] * wn_default ** 2 for k, n in enumerate(names)])
        D = np.array([rec[n]["D_per_rad"] if n in rec else 2 * wn_default * I[k] for k, n in enumerate(names)])
        missing = [n for n in names if n not in rec]
        if missing:
            gains_source = f"natural_freq_hz {p['natural_freq_hz']} for {missing}"
        else:
            gains_source = "asset drives" if p["gains_from"] == "asset" else f"{p['gains_from']} (recommended)"
        phys.set_gains(K, D, scale)
        vmax = np.radians([joint_attr(stage, n, "physxJoint:maxJointVelocity")[1]
                           or joint_attr(stage, n, "newton:velocityLimit")[1] for n in names])
        seq = [np.radians(np.asarray(p["poses_deg"][k], float)) for k in p["sequence"]]
        ff = bool(p["gravity_feedforward"]) and not ctx.env.dry
        sign = _gravity_sign(phys, hold0)[0] if ff else 1.0
        vff = bool(p["velocity_feedforward"])
        aff = bool(p["acceleration_feedforward"]) and not ctx.env.dry
        pause = int(round(float(p["pause_s"]) * hz))
        runs, rows = {}, []
        for frac in p["speed_frac"]:
            phys.set_q(seq[0])
            phys.set_targets(seq[0])
            for _ in range(pause):                       # hold the start pose as the moves do (session 2: without
                if ff:                                   # feedforward here the arm sagged before the first move)
                    phys.set_efforts(sign * phys.gravity_forces())
                phys.step(1)
            t_run, n_s, flange_err, flange_rot = 0.0, 0, 0.0, 0.0
            err_max, err_sq, peak = (np.zeros(len(names)) for _ in range(3))
            for a, b in zip(seq[:-1], seq[1:]):
                T = max(float(np.max(1.875 * np.abs(b - a) / (frac * vmax))), 0.05)
                steps = int(math.ceil(T * hz)) + pause
                for i in range(1, steps + 1):
                    qt, qdt, qddt = quintic(a, b, T, i / hz)
                    phys.set_targets(qt, qdt if vff else None)
                    if ff or aff:
                        tau = sign * phys.gravity_forces() if ff else np.zeros(len(names))
                        if aff:                          # inverse dynamics: the torque the target acceleration needs
                            M = phys.mass_matrix()
                            tau = tau + (M @ qddt if M.ndim == 2 else M * qddt)
                        phys.set_efforts(tau)
                    phys.step(1)
                    q, qd = phys.get_q(), phys.get_qd()
                    e = q - qt
                    err_max = np.maximum(err_max, np.abs(e))
                    err_sq += e ** 2
                    n_s += 1
                    peak = np.maximum(peak, np.abs(K * (qt - q) + D * ((qdt if vff else 0.0) - qd)))
                    if i % int(p["flange_every"]) == 0:
                        Ft = chain.frame_pose(dict(zip(names, qt)))
                        Fa = chain.frame_pose(dict(zip(names, q)))
                        flange_err = max(flange_err, float(np.linalg.norm(Fa[:3, 3] - Ft[:3, 3])))
                        flange_rot = max(flange_rot, rot_err_deg(Fa[:3, :3], Ft[:3, :3]))
                        rows.append([frac, round(t_run + i / hz, 4)] + _deg(qt) + _deg(q)
                                    + [round(flange_err * 1000, 4), round(flange_rot, 4)])
                t_run += steps / hz
            runs[f"{float(frac):g}"] = {
                "duration_s": round(t_run, 3), "max_err_deg": _deg(err_max),
                "rms_err_deg": _deg(np.sqrt(err_sq / max(n_s, 1))), "max_flange_err_mm": round(flange_err * 1000, 4),
                "max_flange_rot_err_deg": round(flange_rot, 4),
                "peak_drive_torque_Nm": dict(zip(names, np.round(peak, 4).tolist()))}
        write_csv(ctx.task_dir(tid) / "tracking.csv",
                  ["speed_frac", "t_s"] + [f"{n}_target_deg" for n in names] + [f"{n}_deg" for n in names]
                  + ["flange_err_mm_running_max", "flange_rot_err_deg_running_max"], rows)
        worst_mm = max(r["max_flange_err_mm"] for r in runs.values())
        worst_deg = max(r["max_flange_rot_err_deg"] for r in runs.values())
        over = sorted({n for r in runs.values() for n, v in r["peak_drive_torque_Nm"].items()
                       if n in maxf and v > maxf[n]})
        metrics = {"gains_source": gains_source, "K_per_rad": K.tolist(), "D_per_rad": D.tolist(),
                   "payload": ctx.payload,
                   "gravity_feedforward": bool(p["gravity_feedforward"]), "velocity_feedforward": vff,
                   "acceleration_feedforward": bool(p["acceleration_feedforward"]),
                   "gravity_forces_sign": sign, "runs": runs, "gain_units": getattr(phys, "gain_units", None)}
        if ctx.env.dry:
            return {"status": "DRY", "metrics": metrics, "summary": "trajectories and FK only (ideal tracking): "
                    f"{sum(r['duration_s'] for r in runs.values()):.1f} s of motion"}
        notes = [f"drive torque estimate above maxForce on {over} (the drive clips it)"] if over else []
        if p["flange_tol_mm"] is None:                   # a comparison run (e.g. without feedforward), not a test
            status = "INFO"
        else:
            rot_ok = p["flange_rot_tol_deg"] is None or worst_deg <= float(p["flange_rot_tol_deg"])
            status = "PASS" if worst_mm <= float(p["flange_tol_mm"]) and rot_ok and not over else "FAIL"
        return {"status": status, "metrics": metrics, "notes": notes,
                "summary": f"max flange error {worst_mm:.3f} mm, {worst_deg:.3f} deg over speed fractions "
                           f"{p['speed_frac']}; gains "
                           f"from {gains_source}; gravity ff {bool(p['gravity_feedforward'])}, acceleration ff {bool(p['acceleration_feedforward'])}"}
    finally:
        ctx.release(phys)


TASKS = {
    "env_report": task_env_report,
    "load_asset": task_load_asset,
    "velocity_limit_probe": task_velocity_limit_probe,
    "kinematics_compare": task_kinematics_compare,
    "passive_drop": task_passive_drop,
    "render_poses": task_render_poses,
    "render_sweep": task_render_sweep,
    "render_replay": task_render_replay,
    "dynamics_compare": task_dynamics_compare,
    "joint_range_probe": task_joint_range_probe,
    "drive_step_response": task_drive_step_response,
    "trajectory_tracking": task_trajectory_tracking,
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


def copy_kit_log(out: Path, name="kit.log", limit=5_000_000):
    try:
        import carb.settings
        src = carb.settings.get_settings().get("/log/file")
        if src and Path(src).is_file():
            data = Path(src).read_bytes()
            (out / name).write_bytes(data[-limit:])
    except Exception as e:
        (out / name).write_text(f"could not copy Kit log: {e}\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--job", required=True, help="resolved JSON (container) or job YAML (CPU dry run)")
    ap.add_argument("--repo", default=str(HERE.parents[1]))
    ap.add_argument("--out", help="output dir (default: results/<session>/dryrun for --dry-run)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--only", help="comma-separated task ids")
    ap.add_argument("--resume", action="store_true",
                    help="continue the run.json in --out: run only the tasks it does not list yet")
    ap.add_argument("--one-task", action="store_true",
                    help="run only the next pending task, then exit without physics teardown or app.close() "
                         "(bootstrap.sh starts one process per task)")
    a = ap.parse_args(argv)
    repo = Path(a.repo).resolve()
    job = load_job(Path(a.job), repo)
    out = Path(a.out) if a.out else repo / "results" / job["session_dir"] / "dryrun"
    if not a.out and not a.dry_run:
        sys.exit("--out is required outside --dry-run")
    out.mkdir(parents=True, exist_ok=True)
    tasks = [t for t in job["tasks"] if not a.only or t["id"] in a.only.split(",")]

    report = Report(out, job, a.dry_run, resume=a.resume)
    if report.resumed:
        tasks = pending_tasks(report.data["tasks"], tasks)
        retry = [t["id"] for t in tasks if report.row(t["id"])]
        print(f"[{utc()}] resuming: {len(report.data['tasks'])} task(s) recorded; {len(tasks)} pending"
              + (f", retrying after a timeout: {', '.join(retry)}" if retry else ""), flush=True)
    if a.one_task:
        tasks = tasks[:1]
    if not tasks:                                           # nothing to do: do not start Isaac Sim
        code = 0 if all(t["status"] in OK_STATUSES for t in report.data["tasks"]) else 1
        print(f"[{utc()}] no pending task; exit {code}", flush=True)
        sys.stdout.flush()
        os._exit(code)
    report.begin_process()
    dog = Watchdog(report)
    kit_log = "kit.log"
    if a.one_task:                         # one Kit log per process: kit-<task>[-<attempt>].log
        prev = report.row(tasks[0]["id"])
        attempt = prev.get("attempt", 1) + 1 if prev else 1
        kit_log = f"kit-{tasks[0]['id']}{f'-{attempt}' if attempt > 1 else ''}.log"
    if not a.dry_run:
        dog.on_timeout = lambda: copy_kit_log(out, kit_log)
    app = None
    t0 = time.monotonic()
    render = any(t["kind"] in RENDER_KINDS for t in tasks)     # physics-only processes do no RTX work
    rendering = []
    if not a.dry_run:
        dog.arm("startup", job["startup_timeout_s"])
        try:
            try:
                from isaacsim import SimulationApp
            except ImportError:
                from omni.isaac.kit import SimulationApp      # pre-4.5 fallback
            app = SimulationApp({"headless": True} if render else {"headless": True, "sync_loads": False})
            if not render:
                rendering = ["SimulationApp sync_loads=False"] + rendering_off()
            report.set_startup({"status": "PASS", "duration_s": round(time.monotonic() - t0, 1),
                                "rendering": "on (render task)" if render else rendering})
        except Exception:
            err = traceback.format_exc()
            report.set_startup({"status": "ERROR", "duration_s": round(time.monotonic() - t0, 1), "error": err})
            report.data["finished_utc"], report.data["exit_code"] = utc(), 2
            report.write()
            print(err, file=sys.stderr, flush=True)
            os._exit(2)
        dog.disarm()
    else:
        report.set_startup({"status": "DRY", "duration_s": 0.0})
    report.write()

    env = Env(a.dry_run, app, render=render)
    ctx = Ctx(env, job, repo, out)
    ctx.one_task = a.one_task
    for task in tasks:
        tid, kind = task["id"], task["kind"]
        print(f"[{utc()}] task {tid} ({kind}) ...", flush=True)
        prev = report.row(tid)                              # set when retrying a task that timed out
        extra = {"attempt": prev.get("attempt", 1) + 1, "previous_attempt": prev} if prev else {}
        dog.arm(tid, task["timeout_s"], kind, extra)
        t1 = time.monotonic()
        try:
            row = TASKS[kind](ctx, tid, task["params"])
        except Exception:
            row = {"status": "ERROR", "error": traceback.format_exc()}
        dog.disarm()
        row = {"id": tid, "kind": kind, "duration_s": round(time.monotonic() - t1, 1)} | extra | row
        report.task(row)
        print(f"[{utc()}] task {tid}: {row['status']} {row.get('summary', '')}", flush=True)
        if row["status"] == "ERROR":
            print(row["error"], file=sys.stderr, flush=True)

    code = 0 if all(t["status"] in OK_STATUSES for t in report.data["tasks"]) else 1
    report.data["finished_utc"], report.data["exit_code"] = utc(), code
    report.write()
    if app is not None and a.one_task:
        copy_kit_log(out, kit_log)          # skip app.close(): it can hang after physics use; exiting frees all
        print(f"done: exit {code} -> {out / 'summary.md'}", flush=True)
        sys.stdout.flush()
        os._exit(code)
    if app is not None:
        copy_kit_log(out, kit_log)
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
