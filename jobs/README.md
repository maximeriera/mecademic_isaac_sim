# GPU sessions (Nvidia Brev)

Isaac Sim never runs on the workstation. Each GPU session is one job file run unattended on a fresh
Brev instance by `scripts/gpu/bootstrap.sh`, which pushes its results to a new branch. Delete the
instance afterwards; don't stop it, because stopped instances still bill for storage. Total budget is about 2–3 h for three sessions.

| Job | Purpose | Worst case / expected |
|---|---|---|
| `session_01.yaml` | Pipeline check: load, velocity-limit attribute, PhysX vs CPU kinematics, gravity smoke test, RTX stills + sweep MP4 | 75 min / ~35 min |
| `session_02.yaml` | Dynamics vs CPU model, joint_6 range, drive gains, trajectory tracking (run 2026-12-01) | 80 min / ~30 min |
| `session_03.yaml` | Validate the shipped asset (its own drives, J6 range); tracking with the rated 0.5 kg payload; payload gains (run 2026-12-01: drives switched to the payload gains) | 85 min / ~35 min |
| `session_04.yaml` | Visual feedback + check of the payload-tuned drives: MP4s of the arm as PhysX moves it (full feedforward incl. acceleration; ×20 deviation; no feedforward; 0.5 kg payload at half speed); flange 1 mm / 0.5° checks. `render_replay` renders a tracking task's recorded joints in a separate RTX process (draft, not run) | 115 min / ~40 min |

## Before the session (CPU, on the workstation)

```powershell
.venv\Scripts\python scripts\convert\build_asset.py --asset meca500
.venv\Scripts\python scripts\checks\run_all.py
.venv\Scripts\python scripts\gpu\jobfile.py check jobs\session_01.yaml
.venv\Scripts\python scripts\gpu\run_job.py --job jobs\session_01.yaml --dry-run
.venv\Scripts\python -m pytest -q scripts\checks\tests scripts\gpu\tests
```

The dry run executes every task against a pxr-only backend. It checks the asset, joint names,
limits, sampling, kinematic posing and camera framing; `results/session_01/dryrun/tasks/stills/*_preview.png`
are point projections through the same camera the RTX run uses. Then commit and push: the instance
clones the remote, not this folder.

Also check on the day:

- **Container tag.** `container.tag` in the job is `6.2.0`; confirm it on the NGC catalog
  (nvcr.io/nvidia/isaac-sim). A wrong tag fails the pull in seconds (exit 13); rerun with `--tag`.
- **Minimum driver.** `host.min_driver` is unset (`TODO(verify)`). Take it from the Isaac Sim 6.2
  release notes if you want the bootstrap to enforce it; the driver is recorded either way.
- **Instance.** Use an RTX-capable GPU (L40S, L4, A10G, RTX 6000 Ada). A100/H100/H200/B200 have no RT
  cores and are rejected (exit 10). Free disk on the Docker root must be at least `host.min_free_disk_gb`.

## On the instance

1. Give the instance push access to the repository. Use a deploy key with write access, or a
   fine-grained token for this repository only, stored in git's credential helper. Never put
   credentials in the job file or on the command line.
2. Copy `scripts/gpu/bootstrap.sh` to the instance (scp, or download the raw file). An older copy is fine:
   after the clone it re-runs the repo's version if they differ. Then:

   ```bash
   bash bootstrap.sh --repo <git URL> --job jobs/session_01.yaml --accept-eula --check-only
   bash bootstrap.sh --repo <git URL> --job jobs/session_01.yaml --accept-eula --detach
   tail -f ~/isaac_job/bootstrap-*.log
   ```

   `--check-only` runs the host checks, clone and job validation in under a minute, without pulling.
   `--accept-eula` means you accept the NVIDIA Isaac Sim EULA; the script refuses to run without it.
   Set `NGC_API_KEY` in the environment only if the image needs a registry login.
3. When the log ends with `Results are pushed. The instance can be deleted.`, delete the instance.
   If it says `Results are NOT pushed`, copy the tarball it names first.

## After the session (CPU)

```powershell
git fetch origin
git switch results/session_01-<run id>        # or merge it into main
```

Read `results/session_01/<run id>/summary.md` first, then `run.json` (all metrics) and `tasks/<id>/`.

| Task | Answers | Feeds |
|---|---|---|
| `env` | Isaac Sim / Kit / USD versions, GPU, which Python modules exist | job fixes if an API moved |
| `load` | Asset opens; 6 DOFs named `joint_1..6`; PhysX limits = USD limits; PhysX masses per link vs authored (`links.csv`; base_link/link_6 derived, MISSING M4/M5) | audit |
| `velocity_probe` | Whether PhysX applies `newton:velocityLimit` (what the converter writes) or `physxJoint:maxJointVelocity`, and in which unit | which attribute `build_asset.py` authors; audit warning |
| `kinematics` | PhysX link poses vs CPU FK at 100 configs (tolerance 0.1 mm / 0.01°) | confidence in the asset's joint frames |
| `passive_drop` | 2 s under gravity, no drives: finite, base fixed. Smoke test only | session 2 drive tuning |
| `stills` | RTX PNGs at three display poses + background; robot-visibility check. `lighting/<preset>_<pose>.png`: each pose again under every preset in `lighting_variants` (`scene.LIGHTING`) | materials review (MISSING M15); which lighting preset becomes the default |
| `sweep` | Each joint in turn, 30 fps → `sweep.mp4` (encoded on the host with ffmpeg) | demo / review |

Session 2 (`session_02.yaml`):

| Task | Answers | Feeds |
|---|---|---|
| `dynamics` | PhysX gravity torques and joint inertias vs a CPU model of the USD inertials (`scene.joint_dynamics`), 50 configs; worst holding torque per joint vs the continuous rating; which sign PhysX's gravity forces use | confidence in the inertials (M4–M6) |
| `j6_range` | Whether PhysX takes joint_6 limits of ±36,000° and drives past ±360° without wrapping | MISSING M8: whether the asset carries the manual range |
| `step` | Per joint, step response at each natural frequency (critically damped, K = I·ωn², D = 2ζωn·I); recommended gains: the fastest within the overshoot limit that does not saturate for a 1° error. `>=` marks the grid maximum | `sources/meca500/drives.yaml` → drives in the asset (`build_asset.py`); `gains_from: asset` tracks with them |
| `tracking_ff` / `tracking_noff` | Joint and flange error on quintic moves at 25/50/100 % of the R4 speeds, with and without gravity + velocity feedforward; drive torque vs maxForce | controller model for the demo app |

`scripts/gpu/tests/fake_isaac.py` runs these tasks' Isaac code paths on the CPU against a fake PhysX (implicit PD
per joint + gravity from the same CPU model), so the plumbing is tested before a GPU session; its numbers mean nothing.

## One process per task

`bootstrap.sh` starts a fresh Isaac Sim container for each task (`run_job.py --resume --one-task`), about 35 s of startup each. In session 1 on Isaac Sim 6.2, `app.update()` hung repeatedly, first seen after physics teardowns. The per-process Kit logs of run 7 showed the cause: RTX compiling the robot's shaders for the hidden viewport ("Waiting for RtPso async group async compilation", up to 115 s), which a sync material load makes every update wait for, in tasks that render nothing. A retry passed once the shaders were compiled. Processes whose tasks do not render now start with `sync_loads=False` and the viewport's updates off (`run.json` → `startup.rendering`). The loop stops when nothing is pending, at the `timeouts_s.run` deadline, or when a process records no task (startup failure). Each process copies its Kit log to `kit-<task>[-<attempt>].log`, also when the watchdog ends it. Render tasks read the joints from a pxr-only stage, so each process opens exactly one Kit stage.

## Exit codes

| Code | Meaning | Results pushed? |
|---|---|---|
| 0 | All tasks passed | yes |
| 1 | Some task FAIL/ERROR (others still ran) | yes |
| 2 | Isaac Sim did not start (traceback in `run.json`) | yes |
| 3 | A task or startup exceeded its timeout (runner watchdog). The row's `stack` field shows the Python line that blocked; the task is retried once in a fresh process (`attempt`, `previous_attempt`) | yes |
| 10 | Bad arguments, host check failed (GPU, docker, disk, EULA flag) | no (nothing ran) |
| 11 / 12 | Clone failed / job file invalid | no |
| 13 | Image pull failed (wrong tag, login, timeout) | yes (log only) |
| 124 | Container run hit `timeouts_s.run`; container killed | yes |
| 20 | Run finished but the push failed: tarball kept on the instance | no |

## What only the GPU run can confirm

These parts of the runner are written against Isaac Sim 4.5/5.x APIs and were not executed here.
Each task records its own traceback, so one failure costs one task, not the session:

- `from isaacsim import SimulationApp`; `/isaac-sim/python.sh` exists in the image (`container.python`).
- `omni.physics.tensors` articulation view: `dof_names`, `link_names`, `set_dof_positions`,
  `get_link_transforms`, `get_dof_limits`, `get_dof_max_velocities`, `get_masses`.
- Manual stepping with `omni.physx` `update_simulation(dt, t)`; the fallback is `app.update()`, and
  the method used is recorded per task.
- `omni.replicator.core` render product + `rgb` annotator, `orchestrator.step(rt_subframes=...)`.
- Container environment `ACCEPT_EULA=Y` (and Kit's `OMNI_KIT_ACCEPT_EULA=YES`).

## Writing a job

`scripts/gpu/jobfile.py` defines the schema: the task kinds, their parameters and defaults, and the
timeout budget rule (clone 300 s + pull + run + push ≤ `budget_min`, and run ≥ startup + every task
timeout). New task kinds go in `KINDS` there and in `TASKS` in `scripts/gpu/run_job.py`, with a dry-run path.
