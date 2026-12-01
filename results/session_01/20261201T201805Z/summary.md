# pipeline-check (session 1)

Started 2026-12-01T20:18:10Z, finished 2026-12-01T20:33:35Z, exit code 0.

Startup: PASS in 32.1 s

Process started 2026-12-01T20:18:44Z: startup PASS in 32.3 s

Process started 2026-12-01T20:19:21Z: startup PASS in 31.7 s

Process started 2026-12-01T20:20:01Z: startup PASS in 36.7 s

Process started 2026-12-01T20:20:43Z: startup PASS in 39.8 s

Process started 2026-12-01T20:21:32Z: startup PASS in 40.1 s

Process started 2026-12-01T20:27:02Z: startup PASS in 31.9 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 1.2 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 1.34e-07 rad; fixed base True; drives 0 |
| velocity_probe | velocity_limit_probe | PASS | 6.5 | newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s) |
| kinematics | kinematics_compare | PASS | 1.9 | 100 configs: max link error 0.18 um, 7.31e-05 deg (tol 100 um, 0.01 deg); q drift 1.37e-05 deg |
| passive_drop | passive_drop | PASS | 5.8 | 2.0 s under gravity, no drives: finite=True, base drift 0.00e+00 m, limit overshoot 0.000 deg |
| stills | render_poses | PASS | 287.0 | 3 PNG; blank-frame check ok; pose error 1.1e-16 m |
| sweep | render_sweep | PASS | 361.1 | 360 frames at 30 fps (0/12 sampled frames blank); bootstrap encodes sweep.mp4 |

## Notes

- **velocity_probe**: newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s)
- **velocity_probe**: Use this to decide which attribute build_asset.py authors (audit warning, MISSING M9).
- **passive_drop**: Stability smoke test only: no drives, so the arm falls to its limits; the motion is not a result. base_link/link_6 inertials are derived (MISSING M4/M5), not measured.
- **stills**: Check the PNGs by eye against the real robot's finish (MISSING M15).
