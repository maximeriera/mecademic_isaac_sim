"""CPU tests for the GPU job pipeline: job validation, the runner's dry run, and bootstrap.sh end to end
with fake docker / nvidia-smi (the fake `docker run` executes the runner as a dry run) pushing to a
local bare repository.

  python -m pytest -q scripts/gpu/tests
"""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "scripts/gpu"), str(REPO / "scripts/checks")]     # scene imports fk from checks
import jobfile  # noqa: E402

JOB = REPO / "jobs/session_01.yaml"


# ------------------------------------------------------------------ jobfile

def test_session_01_is_valid():
    assert jobfile.validate(jobfile.load(JOB)) == []


def test_resolve_fills_defaults_and_spec():
    r = jobfile.resolve(jobfile.load(JOB))
    assert r["session_dir"] == "session_01"
    assert r["asset"]["expected_joints"] == [f"joint_{i}" for i in range(1, 7)]
    kin = next(t for t in r["tasks"] if t["kind"] == "kinematics_compare")
    assert set(jobfile.KINDS["kinematics_compare"]) <= set(kin["params"])


@pytest.mark.parametrize("mutate, expect", [
    (lambda j: j["tasks"].append({"id": "x", "kind": "nope", "timeout_s": 1}), "unknown kind"),
    (lambda j: j["tasks"].append(dict(j["tasks"][0])), "duplicate task id"),
    (lambda j: j["tasks"][-1]["params"].update(bogus=1), "unknown param"),
    (lambda j: j["timeouts_s"].update(run=10), "timeouts_s.run"),
    (lambda j: j.update(budget_min=5), "budget_min"),
    (lambda j: j["container"].update(tag=None), "container.tag"),
    (lambda j: next(t for t in j["tasks"] if t["kind"] == "render_poses")["params"].pop("poses_deg"), "poses_deg"),
])
def test_validation_catches(mutate, expect):
    job = jobfile.load(JOB)
    mutate(job)
    err = jobfile.validate(job)
    assert any(expect in e for e in err), err


# ------------------------------------------------------------------ runner dry run

def test_runner_dry_run(tmp_path):
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(JOB), "--dry-run",
                        "--out", str(tmp_path)], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    run = json.loads((tmp_path / "run.json").read_text())
    status = {t["id"]: t["status"] for t in run["tasks"]}
    assert status == {"env": "INFO", "load": "DRY", "velocity_probe": "DRY", "kinematics": "DRY",
                      "passive_drop": "DRY", "stills": "DRY", "sweep": "DRY"}, status
    assert (tmp_path / "tasks/stills/zero_preview.png").read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert (tmp_path / "summary.md").is_file()


def test_runner_resume_runs_only_missing_tasks(tmp_path):
    run_job = [sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(JOB), "--dry-run",
               "--out", str(tmp_path)]
    r = subprocess.run(run_job + ["--only", "env"], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    p = tmp_path / "run.json"
    run = json.loads(p.read_text())                     # as the watchdog leaves it after a hung task
    run["tasks"].append({"id": "load", "kind": "load_asset", "status": "TIMEOUT", "error": "watchdog: ..."})
    run["exit_code"] = 3
    p.write_text(json.dumps(run))
    r = subprocess.run(run_job + ["--only", "env,load,kinematics", "--resume"], capture_output=True, text=True,
                       timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr       # load is retried once (and passes), env is not rerun
    assert "retrying after a timeout: load" in r.stdout
    run = json.loads(p.read_text())
    assert [t["id"] for t in run["tasks"]] == ["env", "load", "kinematics"]
    load = run["tasks"][1]
    assert load["status"] == "DRY" and load["attempt"] == 2 and load["previous_attempt"]["status"] == "TIMEOUT"
    assert len(run["restarts"]) == 1 and run["restarts"][0]["startup"]["status"] == "DRY"
    assert run["startup"]["status"] == "DRY" and run["exit_code"] == 0
    assert "after a watchdog timeout" in (tmp_path / "summary.md").read_text()

    run["tasks"][1] = {"id": "load", "kind": "load_asset", "status": "TIMEOUT", "attempt": 2}   # hung twice
    run["exit_code"] = 3
    p.write_text(json.dumps(run))
    r = subprocess.run(run_job + ["--only", "env,load,kinematics", "--resume"], capture_output=True, text=True,
                       timeout=300)
    assert r.returncode == 1 and "0 pending" in r.stdout, r.stdout + r.stderr     # no third attempt


def test_pending_tasks_rule():
    sys.path.insert(0, str(REPO / "scripts/gpu"))
    import run_job
    job = [{"id": i} for i in ("a", "b", "c", "d")]
    rows = [{"id": "a", "status": "PASS"}, {"id": "b", "status": "TIMEOUT"},
            {"id": "c", "status": "TIMEOUT", "attempt": 2}]
    assert [t["id"] for t in run_job.pending_tasks(rows, job)] == ["b", "d"]


def test_runner_one_task_runs_one_pending_task_per_call(tmp_path):
    run_job = [sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(JOB), "--dry-run",
               "--out", str(tmp_path), "--resume", "--one-task"]
    seen = []
    for _ in range(9):                                  # 7 tasks, then calls that find nothing pending
        r = subprocess.run(run_job, capture_output=True, text=True, timeout=300)
        assert r.returncode == 0, r.stdout + r.stderr
        seen.append([t["id"] for t in json.loads((tmp_path / "run.json").read_text())["tasks"]])
    assert [len(s) for s in seen] == [1, 2, 3, 4, 5, 6, 7, 7, 7]
    assert "no pending task" in r.stdout
    run = json.loads((tmp_path / "run.json").read_text())
    assert len(run["restarts"]) == 6                    # processes 2..7; the idle calls add none


def test_watchdog_stack_names_the_blocking_line():
    sys.path.insert(0, str(REPO / "scripts/gpu"))
    import run_job
    stack = run_job.Watchdog.main_stack()                # called from the main thread here: shows this test
    assert "test_watchdog_stack_names_the_blocking_line" in stack


def test_runner_rejects_pose_outside_limits(tmp_path):
    job = jobfile.load(JOB)
    stills = next(t for t in job["tasks"] if t["kind"] == "render_poses")
    stills["params"]["poses_deg"] = {"bad": [0, 120, 0, 0, 0, 0]}          # joint_2 upper limit ~90 deg
    path = tmp_path / "job.yaml"
    path.write_text(yaml.safe_dump(job))
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(path), "--dry-run",
                        "--out", str(tmp_path / "out"), "--only", stills["id"], "--repo", str(REPO)],
                       capture_output=True, text=True, timeout=300)
    assert r.returncode == 1
    row = json.loads((tmp_path / "out/run.json").read_text())["tasks"][0]
    assert row["status"] == "FAIL" and "joint_2" in row["summary"]


def test_session_02_is_valid():
    assert jobfile.validate(jobfile.load(REPO / "jobs/session_02.yaml")) == []


def test_session_02_isaac_paths_on_fake_physx(tmp_path):
    """The non-dry code of the session 2 tasks (tensor API names, units, gain hand-over between tasks) against a
    fake PhysX; see fake_isaac.py. Shortened grids keep it quick."""
    job = jobfile.load(REPO / "jobs/session_02.yaml")
    for t in job["tasks"]:
        p = t.setdefault("params", {})
        if t["kind"] == "dynamics_compare":
            p["samples"] = 5
        if t["kind"] == "joint_range_probe":
            p["targets_deg"], p["settle_s"] = [400], 1.5
        if t["kind"] == "drive_step_response":
            p["natural_freq_hz"], p["record_s"], p["hold_s"] = [10, 80], 0.15, 0.05
        if t["kind"] == "trajectory_tracking":
            p["speed_frac"], p["pause_s"] = [1.0], 0.05
    ff = next(t for t in job["tasks"] if t["id"] == "tracking_ff")
    job["tasks"].append({"id": "tracking_asset", "kind": "trajectory_tracking", "timeout_s": 300,
                         "params": dict(ff["params"], gains_from="asset")})
    job["timeouts_s"]["run"] += 300
    job["budget_min"] += 5
    path = tmp_path / "job.yaml"
    path.write_text(yaml.safe_dump(job))
    ids = "dynamics,j6_range,step,tracking_ff,tracking_noff,tracking_asset"
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/tests/fake_isaac.py"), "--job", str(path),
                        "--out", str(tmp_path / "out"), "--only", ids, "--repo", str(REPO)],
                       capture_output=True, text=True, timeout=600)
    run = json.loads((tmp_path / "out/run.json").read_text())
    rows = {t["id"]: t for t in run["tasks"]}
    assert set(rows) == set(ids.split(",")), r.stdout[-2000:] + r.stderr[-2000:]
    # physics-only process: no RTX work (session 1 run 7 hung on RTX shader compiles in physics tasks)
    assert "viewport updates_enabled=False" in run["startup"]["rendering"], run["startup"]
    assert all(t["status"] != "ERROR" for t in rows.values()), {k: t.get("error") for k, t in rows.items()}
    assert rows["dynamics"]["status"] == "PASS"
    assert rows["dynamics"]["metrics"]["physx_gravity_forces_are"].startswith("holding")
    assert rows["j6_range"]["metrics"]["physx_limits_deg"][1] > 35999
    assert abs(rows["j6_range"]["metrics"]["drive"][0]["reached_deg"] - 400) < 1.0
    assert abs(rows["step"]["metrics"]["gain_units"]["ratio"] - 180 / 3.141592653589793) < 1e-3
    rec = rows["step"]["metrics"]["recommended"]
    assert set(rec) == {f"joint_{i}" for i in range(1, 7)}
    assert rows["tracking_ff"]["metrics"]["gains_source"] == "step (recommended)"
    ff = rows["tracking_ff"]["metrics"]["runs"]["1"]["max_flange_err_mm"]
    noff = rows["tracking_noff"]["metrics"]["runs"]["1"]["max_flange_err_mm"]
    assert ff < noff                                         # gravity feedforward helps even on the toy model
    assert rows["tracking_noff"]["status"] == "INFO"         # comparison run: flange_tol_mm null
    # the asset's own drives (sources/meca500/drives.yaml, per rad) reach the tracking task unchanged
    drives = yaml.safe_load((REPO / "sources/meca500/drives.yaml").read_text())["joints"]
    m = rows["tracking_asset"]["metrics"]
    assert m["gains_source"] == "asset drives"
    for k, n in enumerate(f"joint_{i}" for i in range(1, 7)):
        assert abs(m["K_per_rad"][k] / drives[n]["stiffness_Nm_per_rad"] - 1) < 1e-5


def test_session_03_is_valid():
    assert jobfile.validate(jobfile.load(REPO / "jobs/session_03.yaml")) == []


def test_payload_merges_into_the_flange_body():
    """add_payload: the extra holding torque on joint_2 is the payload weight times its lever (point mass), and a
    cylinder on the flange axis adds m r^2 / 2 to joint_6's inertia."""
    import math
    import numpy as np
    from pxr import Usd
    import scene
    from fk import UsdChain
    q = {"joint_2": math.radians(90)}

    def model(radius):
        st = Usd.Stage.CreateInMemory()
        scene.setup_stage(st, str(REPO / "usd/meca500/meca500.usda"))
        ch = UsdChain(None, "flange", stage=st)
        before = scene.joint_dynamics(ch, scene.body_inertials(st), q)
        scene.add_payload(st, ch, 0.5, (0, 0, 0.02), radius, 0.04 if radius else 0.0)
        return ch, before, scene.joint_dynamics(ch, scene.body_inertials(st), q)

    ch, before, after = model(0.0)
    p = (ch.frame_pose(q) @ np.array([0, 0, 0.02, 1.0]))[:3]
    name, b0, _, T0, _, axis, *_ = next(j for j in ch.movable if j[0] == "joint_2")
    F = ch.body_poses(q)[b0] @ T0
    a = F[:3, :3] @ np.asarray(axis, float)
    expected = -float(a @ np.cross(p - F[:3, 3], 0.5 * np.array([0, 0, -9.81])))
    assert abs((after["joint_2"]["hold_Nm"] - before["joint_2"]["hold_Nm"]) - expected) < 1e-6
    _, before, after = model(0.03)
    assert abs((after["joint_6"]["inertia_kgm2"] - before["joint_6"]["inertia_kgm2"]) - 0.5 * 0.03 ** 2 / 2) < 1e-7


def test_session_03_payload_and_asset_drives_on_fake_physx(tmp_path):
    job = jobfile.load(REPO / "jobs/session_03.yaml")
    for t in job["tasks"]:
        p = t.setdefault("params", {})
        if t["kind"] == "trajectory_tracking":
            p["speed_frac"], p["pause_s"], p["sequence"] = [1.0], 0.05, ["zero", "ready", "zero"]
        if t["kind"] == "drive_step_response":
            p["natural_freq_hz"], p["record_s"], p["hold_s"] = [10, 80], 0.15, 0.05
    path = tmp_path / "job.yaml"
    path.write_text(yaml.safe_dump(job))
    ids = "passive_drop,tracking,tracking_payload,step_payload"
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/tests/fake_isaac.py"), "--job", str(path),
                        "--out", str(tmp_path / "out"), "--only", ids, "--repo", str(REPO)],
                       capture_output=True, text=True, timeout=600)
    rows = {t["id"]: t for t in json.loads((tmp_path / "out/run.json").read_text())["tasks"]}
    assert set(rows) == set(ids.split(",")), r.stdout[-2000:] + r.stderr[-2000:]
    assert all(t["status"] != "ERROR" for t in rows.values()), {k: t.get("error") for k, t in rows.items()}
    # the asset's drives are zeroed: the arm falls freely instead of holding q = 0
    assert max(abs(v) for v in rows["passive_drop"]["metrics"]["final_q_deg"]) > 1.0
    assert rows["tracking"]["metrics"]["payload"] == {}
    assert rows["tracking"]["metrics"]["acceleration_feedforward"] is True
    run = rows["tracking"]["metrics"]["runs"]["1"]
    assert "max_flange_rot_err_deg" in run and run["max_flange_err_mm"] < 1.0   # full feedforward, fake dynamics
    pl = rows["tracking_payload"]["metrics"]["payload"]
    assert pl["payload_kg"] == 0.5 and pl["mass_kg"] > 0.5
    assert rows["tracking_payload"]["status"] in ("PASS", "FAIL")              # a pass/fail check now
    assert rows["step_payload"]["metrics"]["payload"]["payload_kg"] == 0.5


def test_session_04_is_valid():
    assert jobfile.validate(jobfile.load(REPO / "jobs/session_04.yaml")) == []


def test_session_04_replays_physics_into_frames_on_fake_isaac(tmp_path):
    """tracking (physics, rendering off) then render_replay (rendering on) in separate processes, as bootstrap runs
    them: frames, video.json for the encoder, the payload carried over from the source task, error_gain."""
    job = jobfile.load(REPO / "jobs/session_04.yaml")
    for t in job["tasks"]:
        p = t.setdefault("params", {})
        if t["kind"] == "trajectory_tracking":
            p["sequence"], p["pause_s"] = ["zero", "ready", "zero"], 0.05
        if t["kind"] == "render_replay":
            p["resolution"], p["warmup_frames"] = [64, 36], 1
    path = tmp_path / "job.yaml"
    path.write_text(yaml.safe_dump(job))
    out = tmp_path / "out"
    for tid in ("tracking_payload", "video_payload"):       # one process per task, like bootstrap
        r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/tests/fake_isaac.py"), "--job", str(path),
                            "--out", str(out), "--only", tid, "--repo", str(REPO)] + (["--resume"] if tid[0] == "v" else []),
                           capture_output=True, text=True, timeout=600)
    run = json.loads((out / "run.json").read_text())
    rows = {t["id"]: t for t in run["tasks"]}
    assert set(rows) == {"tracking_payload", "video_payload"}, r.stdout[-2000:] + r.stderr[-2000:]
    v = rows["video_payload"]
    assert v["status"] == "PASS", v
    assert run["restarts"][-1]["startup"]["rendering"] == "on (render task)"
    assert v["metrics"]["payload"]["payload_kg"] == 0.5 and v["metrics"]["slow_motion"] == 2.0
    video = json.loads((out / "tasks/video_payload/video.json").read_text())
    n = len(list((out / "tasks/video_payload/frames").glob("*.png")))
    assert video["mp4"] == "video_payload.mp4" and n == v["metrics"]["frames"] > 10


def test_lighting_presets_replace_the_lights():
    from pxr import Usd, UsdLux
    import scene
    stage = Usd.Stage.CreateInMemory()
    for name in ("flat", "studio", "flat"):                  # switching presets leaves only the current lights
        scene.set_lighting(stage, name)
        lights = [p for p in Usd.PrimRange(stage.GetPrimAtPath(scene.LIGHTS)) if p.HasAPI(UsdLux.LightAPI)]
        assert len(lights) == len(scene.LIGHTING[name])
    with pytest.raises(ValueError, match="unknown lighting preset"):
        scene.set_lighting(stage, "sunset")


def test_runner_rejects_unknown_lighting_variant(tmp_path):
    job = jobfile.load(JOB)
    stills = next(t for t in job["tasks"] if t["kind"] == "render_poses")
    stills["params"]["lighting_variants"] = ["studio", "sunset"]
    path = tmp_path / "job.yaml"
    path.write_text(yaml.safe_dump(job))
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(path), "--dry-run",
                        "--out", str(tmp_path / "out"), "--only", stills["id"], "--repo", str(REPO)],
                       capture_output=True, text=True, timeout=300)
    row = json.loads((tmp_path / "out/run.json").read_text())["tasks"][0]
    assert r.returncode == 1 and row["status"] == "ERROR" and "sunset" in row["error"]


# ------------------------------------------------------------------ bootstrap.sh with fakes

def find_bash():
    if os.name != "nt":
        return shutil.which("bash")
    git = shutil.which("git")                       # Git for Windows: <root>/cmd/git.exe or <root>/mingw64/bin/git.exe
    if not git:
        return None
    root = Path(git).resolve().parents[1]
    for cand in (root / "usr/bin/bash.exe", root.parent / "usr/bin/bash.exe", root / "bin/bash.exe"):
        if cand.is_file():
            return str(cand)
    return None


BASH = find_bash()
needs_bash = pytest.mark.skipif(BASH is None, reason="no POSIX bash (Git Bash on Windows)")


def git(*args, cwd=None):
    subprocess.run(["git", "-c", "user.name=test", "-c", "user.email=test@localhost", *args], cwd=cwd, check=True,
                   capture_output=True, text=True)


@pytest.fixture(scope="module")
def remote(tmp_path_factory):
    """Bare repo holding a minimal copy of this project (what the GPU job needs)."""
    base = tmp_path_factory.mktemp("bootstrap")
    src = base / "src"
    ign = shutil.ignore_patterns("__pycache__", ".pytest_cache")
    shutil.copytree(REPO / "scripts", src / "scripts", ignore=ign)
    shutil.copytree(REPO / "jobs", src / "jobs")
    shutil.copytree(REPO / "usd", src / "usd")
    shutil.copy(REPO / ".gitattributes", src / ".gitattributes")   # LF scripts in clones, as in the real repo
    (src / "sources/meca500").mkdir(parents=True)
    shutil.copy(REPO / "sources/meca500/spec.yaml", src / "sources/meca500/spec.yaml")
    git("init", "-q", "-b", "main", cwd=src)
    git("add", "-A", cwd=src)
    git("commit", "-q", "-m", "fixture", cwd=src)
    git("clone", "-q", "--bare", str(src), str(base / "remote.git"))
    return base


def run_bootstrap(remote, *extra, env_extra=None, script=None):
    work = remote / f"work{len(list(remote.glob('work*')))}"
    env = dict(os.environ)
    fakebin = REPO / "scripts/gpu/tests/fakebin"
    env.update(FAKE_PYTHON=sys.executable, FAKE_DOCKER_ROOT=str(remote), HOME=str(remote),
               PATH=os.pathsep.join([str(fakebin), env["PATH"]]) if os.name != "nt" else env["PATH"])
    env.update(env_extra or {})
    url = (remote / "remote.git").as_uri()
    # Re-exec this same bash ($BASH) with its own bin dir on PATH: on Windows a bare `bash` can resolve to
    # the WSL launcher in System32, and Git's coreutils are not on the Windows PATH.
    cmd =[BASH, "-c", 'export PATH="$(cygpath -u "$FAKEBIN" 2>/dev/null || echo "$FAKEBIN"):${BASH%/*}:$PATH"; exec "$BASH" "$@"',
           "_", str(script or REPO / "scripts/gpu/bootstrap.sh"), "--repo", url, "--job", "jobs/session_01.yaml",
           "--workdir", str(work), *extra]
    env["FAKEBIN"] = str(fakebin)
    r = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=600)
    return r, work


def remote_branches(remote):
    out = subprocess.run(["git", "--git-dir", str(remote / "remote.git"), "branch", "--list", "results/*"],
                         capture_output=True, text=True, check=True).stdout
    return [b.strip() for b in out.splitlines()]


@needs_bash
def test_bootstrap_runs_and_pushes(remote):
    before = set(remote_branches(remote))
    r, work = run_bootstrap(remote, "--accept-eula", env_extra={"FAKE_FRAMES": "1"})
    log = r.stdout + r.stderr
    assert r.returncode == 0, log
    new = set(remote_branches(remote)) - before
    assert len(new) == 1, log
    br = new.pop()
    files = subprocess.run(["git", "--git-dir", str(remote / "remote.git"), "ls-tree", "-r", "--name-only", br],
                           capture_output=True, text=True, check=True).stdout.split()
    res = [f for f in files if f.startswith("results/session_01/")]
    for name in ("summary.md", "run.json", "host.json", "bootstrap.log", "job.resolved.json",
                 "tasks/sweep/VIDEO_NOT_ENCODED.txt"):
        assert any(f.endswith(name) for f in res), (name, res)
    assert not any("/frames/" in f for f in res), "frame dumps must not be committed"
    assert "Results are pushed" in log


@needs_bash
def test_bootstrap_restarts_after_a_task_timeout(remote):
    before = set(remote_branches(remote))
    r, _ = run_bootstrap(remote, "--accept-eula", env_extra={"FAKE_TIMEOUT_ONCE": "1"})
    log = r.stdout + r.stderr
    assert r.returncode == 0, log                       # load hung once, then passed when retried
    assert "hit the runner watchdog" in log, log
    br = (set(remote_branches(remote)) - before).pop()
    files = subprocess.run(["git", "--git-dir", str(remote / "remote.git"), "ls-tree", "-r", "--name-only", br],
                           capture_output=True, text=True, check=True).stdout.split()
    run_path = next(f for f in files if f.endswith("/run.json"))
    run = json.loads(subprocess.run(["git", "--git-dir", str(remote / "remote.git"), "show", f"{br}:{run_path}"],
                                    capture_output=True, text=True, check=True).stdout)
    status = {t["id"]: t["status"] for t in run["tasks"]}
    assert status == {"env": "INFO", "load": "DRY", "stills": "DRY"}, status
    assert len(run["restarts"]) == 2                    # one process per task: load (retry), then stills
    assert next(t for t in run["tasks"] if t["id"] == "load")["attempt"] == 2


@needs_bash
def test_bootstrap_reexecs_the_repo_copy(remote, tmp_path):
    stale = tmp_path / "bootstrap.sh"                  # what an instance keeps from an earlier session
    stale.write_bytes((REPO / "scripts/gpu/bootstrap.sh").read_bytes() + b"\n# older copy\n")
    r, _ = run_bootstrap(remote, "--check-only", script=stale)
    log = r.stdout + r.stderr
    assert r.returncode == 0, log
    assert "re-running the repo's version" in log and log.count("check-only: host, clone and job are OK") == 1, log


@needs_bash
def test_bootstrap_rejects_non_rtx_gpu(remote):
    r, _ = run_bootstrap(remote, "--accept-eula", env_extra={"FAKE_GPU": "NVIDIA A100-SXM4-80GB"})
    assert r.returncode == 10, r.stdout + r.stderr
    assert "reject list" in r.stdout + r.stderr


@needs_bash
def test_bootstrap_missing_tag_fails_loudly(remote):
    before = set(remote_branches(remote))
    r, _ = run_bootstrap(remote, "--accept-eula", env_extra={"FAKE_PULL_FAIL": "1"})
    assert r.returncode == 13, r.stdout + r.stderr
    assert "tag not found" in r.stdout + r.stderr
    assert set(remote_branches(remote)) - before, "results of a failed run are still pushed"


@needs_bash
def test_bootstrap_requires_eula(remote):
    r, _ = run_bootstrap(remote)
    assert r.returncode == 10 and "EULA" in r.stderr


@needs_bash
def test_bootstrap_check_only(remote):
    before = set(remote_branches(remote))
    r, _ = run_bootstrap(remote, "--check-only")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "re-running" not in r.stdout + r.stderr     # same script as the repo's: no self-update
    assert set(remote_branches(remote)) == before
