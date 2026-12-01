"""Validate and resolve a GPU job file (jobs/session_XX.yaml). Stdlib + PyYAML only (runs on the Brev host).

  check    validate; exit 1 with every problem listed
  resolve  validate, fill task defaults, embed the asset spec fields the runner needs, write JSON
           (the runner inside the container reads only this JSON: no PyYAML needed there)
  shell    print the host-side settings as shell assignments for bootstrap.sh (values shlex-quoted)

Usage:
  python scripts/gpu/jobfile.py check   jobs/session_01.yaml
  python scripts/gpu/jobfile.py resolve jobs/session_01.yaml --out results/.../job.resolved.json
  python scripts/gpu/jobfile.py shell   jobs/session_01.yaml
"""

from __future__ import annotations

import argparse
import json
import re
import shlex
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
REQUIRED = object()

# kind -> {param: default}. REQUIRED marks params without a default.
KINDS = {
    "env_report": {},
    "load_asset": {},
    "velocity_limit_probe": {"probe_scale": 0.5},
    "kinematics_compare": {"samples": 100, "seed": 1, "limit_margin": 0.05, "physics_hz": 240,
                           "pos_tol_m": 1e-4, "rot_tol_deg": 0.01},
    "passive_drop": {"duration_s": 2.0, "physics_hz": 240, "record_every": 4},
    "render_poses": {"resolution": [1280, 720], "warmup_frames": 30, "rt_subframes": 16, "poses_deg": REQUIRED,
                     "lighting": "studio", "fill": 0.85, "lighting_variants": []},
    "render_sweep": {"resolution": [1280, 720], "warmup_frames": 30, "rt_subframes": 4, "fps": 30,
                     "seconds_per_joint": 2.0, "amplitude_frac": 0.5, "lighting": "studio", "fill": 0.85},
    "render_replay": {"source": REQUIRED, "speed_frac": 1.0, "error_gain": 1.0, "slow_motion": 1.0, "fps": 30,
                      "resolution": [1280, 720], "warmup_frames": 30, "rt_subframes": 4, "lighting": "studio",
                      "fill": 0.85},
    "dynamics_compare": {"samples": 50, "seed": 2, "limit_margin": 0.05, "physics_hz": 240,
                         "hold_tol_Nm": 0.01, "inertia_tol_rel": 0.02},
    "joint_range_probe": {"joint": REQUIRED, "range_deg": REQUIRED, "targets_deg": [400, 1000, -1000],
                          "physics_hz": 240, "natural_freq_hz": 4.0, "settle_s": 6.0, "reach_tol_deg": 1.0},
    "drive_step_response": {"pose_deg": REQUIRED, "step_deg": 1.0, "natural_freq_hz": [2, 5, 10, 20, 40],
                            "damping_ratio": 1.0, "physics_hz": 1000, "hold_s": 0.2, "record_s": 0.5,
                            "gravity": False, "overshoot_max_pct": 5.0, "settle_band_pct": 2.0,
                            "payload_kg": 0.0, "payload_offset_m": [0.0, 0.0, 0.0],
                            "payload_radius_m": 0.0, "payload_height_m": 0.0},
    "trajectory_tracking": {"poses_deg": REQUIRED, "sequence": REQUIRED, "gains_from": None,
                            "natural_freq_hz": 10.0, "speed_frac": [0.25, 0.5, 1.0], "physics_hz": 1000,
                            "gravity_feedforward": True, "velocity_feedforward": True,
                            "acceleration_feedforward": False, "pause_s": 0.3,
                            "flange_every": 10, "flange_tol_mm": 1.0, "flange_rot_tol_deg": 0.5,
                            "payload_kg": 0.0, "payload_offset_m": [0.0, 0.0, 0.0],
                            "payload_radius_m": 0.0, "payload_height_m": 0.0},
}
TOP = {"session": int, "name": str, "budget_min": (int, float), "container": dict, "host": dict,
       "timeouts_s": dict, "startup_timeout_s": (int, float), "asset": dict, "tasks": list}
TIMEOUTS = ("pull", "run", "push")
CLONE_TIMEOUT_S = 300          # fixed in bootstrap.sh (the job file is only readable after the clone)


def load(path: Path) -> dict:
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def validate(job: dict, repo: Path = REPO) -> list[str]:
    err = []
    if not isinstance(job, dict):
        return ["job file is not a mapping"]
    for k, typ in TOP.items():
        if k not in job:
            err.append(f"missing top-level key `{k}`")
        elif not isinstance(job[k], typ) or isinstance(job[k], bool):
            err.append(f"`{k}` has type {type(job[k]).__name__}")
    if err:
        return err
    c = job["container"]
    for k in ("image", "tag", "python"):
        if not c.get(k) or not isinstance(c[k], str):
            err.append(f"container.{k} must be a non-empty string")
    t = job["timeouts_s"]
    for k in TIMEOUTS:
        if not isinstance(t.get(k), (int, float)) or t[k] <= 0:
            err.append(f"timeouts_s.{k} must be a positive number")
    a = job["asset"]
    spec_path = repo / str(a.get("spec", ""))
    if not a.get("name") or not spec_path.is_file():
        err.append(f"asset.name missing or asset.spec not found: {a.get('spec')}")
    else:
        spec = load(spec_path)
        if not (repo / spec.get("usd", "")).is_file():
            err.append(f"asset USD not found: {spec.get('usd')} (build it first)")
    seen = set()
    task_total = 0.0
    for i, task in enumerate(job["tasks"]):
        where = f"tasks[{i}]"
        if not isinstance(task, dict):
            err.append(f"{where} is not a mapping")
            continue
        tid = task.get("id")
        if not isinstance(tid, str) or not re.fullmatch(r"[a-z0-9_]+", tid):
            err.append(f"{where}.id must match [a-z0-9_]+")
        elif tid in seen:
            err.append(f"duplicate task id {tid}")
        seen.add(tid)
        kind = task.get("kind")
        if kind not in KINDS:
            err.append(f"{where} ({tid}): unknown kind {kind!r}; known: {', '.join(KINDS)}")
            continue
        if not isinstance(task.get("timeout_s"), (int, float)) or task["timeout_s"] <= 0:
            err.append(f"{where} ({tid}): timeout_s must be a positive number")
        else:
            task_total += task["timeout_s"]
        params = task.get("params") or {}
        for p in params:
            if p not in KINDS[kind]:
                err.append(f"{where} ({tid}): unknown param {p!r} for {kind}")
        for p, default in KINDS[kind].items():
            if default is REQUIRED and p not in params:
                err.append(f"{where} ({tid}): missing required param {p!r}")
        extra = set(task) - {"id", "kind", "timeout_s", "params"}
        if extra:
            err.append(f"{where} ({tid}): unknown keys {sorted(extra)}")
    if not err:
        need_run = job["startup_timeout_s"] + task_total
        if t["run"] < need_run:
            err.append(f"timeouts_s.run = {t['run']} s < startup_timeout_s + sum(task timeout_s) = {need_run:g} s")
        total = CLONE_TIMEOUT_S + sum(t[k] for k in TIMEOUTS)
        if total > job["budget_min"] * 60:
            err.append(f"clone ({CLONE_TIMEOUT_S} s) + timeouts = {total:g} s > budget_min = {job['budget_min']} min")
    return err


def resolve(job: dict, repo: Path = REPO) -> dict:
    out = json.loads(json.dumps(job))                # deep copy
    for task in out["tasks"]:
        params = {k: v for k, v in KINDS[task["kind"]].items() if v is not REQUIRED}
        params.update(task.get("params") or {})
        task["params"] = params
    spec = load(repo / job["asset"]["spec"])
    out["asset"]["usd"] = spec["usd"]
    out["asset"]["expected_joints"] = spec["expected"]["joints"]
    out["asset"]["fk_frame"] = spec["fk"]["frame"]
    out["asset"]["joint_limits_table"] = (spec.get("build") or {}).get("joint_limits_table")
    out["session_dir"] = f"session_{job['session']:02d}"
    return out


def shell(job: dict) -> str:
    h, c, t = job["host"], job["container"], job["timeouts_s"]
    vals = {
        "JOB_SESSION_DIR": f"session_{job['session']:02d}",
        "JOB_NAME": job["name"],
        "JOB_BUDGET_S": int(job["budget_min"] * 60),
        "JOB_IMAGE": c["image"], "JOB_TAG": c["tag"], "JOB_PYTHON": c["python"],
        "JOB_MIN_DISK_GB": h.get("min_free_disk_gb") or 0,
        "JOB_MIN_DRIVER": h.get("min_driver") or "",
        "JOB_REJECT_GPUS": "|".join(h.get("reject_gpus") or []),
        "JOB_T_PULL": int(t["pull"]),
        "JOB_T_RUN": int(t["run"]), "JOB_T_PUSH": int(t["push"]),
    }
    return "\n".join(f"{k}={shlex.quote(str(v))}" for k, v in vals.items())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["check", "resolve", "shell"])
    ap.add_argument("job")
    ap.add_argument("--out")
    ap.add_argument("--repo", default=str(REPO))
    a = ap.parse_args(argv)
    repo = Path(a.repo)
    job = load(Path(a.job))
    err = validate(job, repo)
    if err:
        print(f"{a.job}: {len(err)} problem(s)", file=sys.stderr)
        for e in err:
            print(f"  - {e}", file=sys.stderr)
        return 1
    if a.cmd == "check":
        print(f"{a.job}: OK ({len(job['tasks'])} tasks)")
    elif a.cmd == "resolve":
        text = json.dumps(resolve(job, repo), indent=2)
        if a.out:
            Path(a.out).parent.mkdir(parents=True, exist_ok=True)
            Path(a.out).write_text(text + "\n", encoding="utf-8")
        else:
            print(text)
    else:
        print(shell(job))
    return 0


if __name__ == "__main__":
    sys.exit(main())
