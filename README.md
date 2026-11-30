# Mecademic × Isaac Sim: asset build

Simulation-ready USD assets for Mecademic hardware (Isaac Sim 6.2): Meca500, MCS500, MEGP 25E/25LS,
MCS500 suction cups. Base for a digital twin of the demo cell (later phase).
Full plan: "Mecademic × Isaac Sim — Asset Build Plan" (Claude Doc).

**No local GPU.** Isaac Sim never runs on this machine. Everything that does not need PhysX or RTX
runs on CPU here; GPU work runs headless on Nvidia Brev from `jobs/session_XX.yaml`.

## Layout

```
sources/          vendor CAD, URDF/xacro, datasheet notes, per-asset spec.yaml, MISSING.md
meshes/           visual + simplified collision meshes (metres)
urdf/             URDFs we author or fix
usd/<asset>/      one folder per asset (Atomic Component layout + override layer)
scripts/convert/  STEP->mesh, URDF->USD, materials and physics passes
scripts/checks/   CPU checks (audit, mass, scale, kinematics)
scripts/gpu/      GPU job runner, Brev bootstrap, job file schema (+ CPU tests with fakes)
scripts/data/     data collection from the physical robots
data/             joint/pose logs from the physical robots
jobs/             session_XX.yaml + GPU runbook (jobs/README.md)
results/          outputs (CPU check reports in results/checks/, GPU sessions in results/session_XX/)
```

## Setup (CPU toolchain, Python 3.13)

```powershell
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

`requirements.txt` pins direct dependencies; `requirements-lock.txt` is the full resolved set.

## Build an asset

```powershell
.venv\Scripts\python scripts\convert\build_asset.py --asset meca500   # add --meshes to re-tessellate STEP
.venv\Scripts\python scripts\convert\build_asset.py --asset mcs500
```

Per-asset settings live in `build:` of `sources/<asset>/spec.yaml` (URDF generator, flange parent,
limits table, collision filters).

| Asset | URDF from | Meshes from | Status |
|---|---|---|---|
| Meca500 | vendor ROS URDF, joints renamed (`meca500_urdf.py`) | per-link STEP, registered to the vendor DAE | built; masses of base_link/link_6 missing |
| MCS500 | `sources/mcs500/kinematics.yaml` (PM + CAD, `mcs500_urdf.py`) | per-link STEP, registered to the CAD assembly | built; no masses, speeds or efforts (MISSING S2, S3) |

Pipeline: URDF → `urdf/<asset>.urdf` → STEP → coloured OBJ in `meshes/<asset>/visual/` (+ convex hulls
in `collision/` for the MCS500; both gitignored, regenerated) → urdf-usd-converter →
`usd/<asset>/converted/` → generated override layers → entry `usd/<asset>/<asset>.usda`.

```
usd/<asset>/
  <asset>.usda             entry: open/reference this one
  overrides/manual.usda    hand edits (never written by scripts)
  overrides/physics.usda   limits picked in joint_limits.yaml (`apply`, Meca500); MCS500: effort default
                           blocked, spline/distal-link collision filter
  overrides/materials.usda appearance from sources/<asset>/materials.yaml
  overrides/frames.usda    flange (FRF) Xform (Meca500: under link_6; MCS500: under link_4)
  converted/               urdf-usd-converter output, wiped on every build
```

## CPU checks

```powershell
.venv\Scripts\python scripts\checks\run_all.py
.venv\Scripts\python -m pytest -q scripts\checks\tests scripts\gpu\tests
```

`run_all.py` runs, per `sources/*/spec.yaml`: the USD audit (`audit.py`) and the FK checks (`fk.py`:
joint frames vs body transforms, USD vs source URDF, USD vs real-robot logs in `data/<asset>/`).
Reports go to `results/checks/<asset>/` and `results/checks/summary.md`; exit 1 on any failure.
Datasheet comparisons and the real-robot FK check run only when sourced data exists; otherwise
they are reported as skipped and listed in `sources/MISSING.md`.

Real-robot poses: `scripts/data/log_meca500_poses.py` (read-only, needs `mecademicpy`).

## GPU sessions

Runbook: [`jobs/README.md`](jobs/README.md). In short: validate and dry-run the job on CPU, push,
then on a fresh Brev instance run `bootstrap.sh --repo <url> --job jobs/session_01.yaml --accept-eula
--detach`. It pulls Isaac Sim, runs `scripts/gpu/run_job.py` headless in the container, and pushes
`results/session_XX/<run id>/` to a `results/...` branch. Then delete the instance.

```powershell
.venv\Scripts\python scripts\gpu\run_job.py --job jobs\session_01.yaml --dry-run
```

## Conventions

Metres, kilograms, Z-up. `base_link` = BRF, `flange` = FRF, each tool defines `tcp`.
Joints `joint_1..joint_n`; tool joints prefixed (`megp25e_finger_left`). Collisions are primitives
or convex hulls only. Visual materials are UsdPreviewSurface. Hand edits go in a separate override
layer so re-conversion never wipes them. Never invent physical data: write `TODO(source): ...` and
add a row to `sources/MISSING.md`.
