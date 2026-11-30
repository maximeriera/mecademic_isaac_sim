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
sys.path.insert(0, str(REPO / "scripts/gpu"))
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
    (src / "sources/meca500").mkdir(parents=True)
    shutil.copy(REPO / "sources/meca500/spec.yaml", src / "sources/meca500/spec.yaml")
    git("init", "-q", "-b", "main", cwd=src)
    git("add", "-A", cwd=src)
    git("commit", "-q", "-m", "fixture", cwd=src)
    git("clone", "-q", "--bare", str(src), str(base / "remote.git"))
    return base


def run_bootstrap(remote, *extra, env_extra=None):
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
           "_", str(REPO / "scripts/gpu/bootstrap.sh"), "--repo", url, "--job", "jobs/session_01.yaml",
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
    assert set(remote_branches(remote)) == before
