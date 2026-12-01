# pipeline-check (session 1)

Started 2026-12-01T17:59:42Z, finished 2026-12-01T18:13:56Z, exit code 1.

Startup: PASS in 35.0 s

Restarted 2026-12-01T18:02:21Z after a watchdog timeout: startup PASS in 36.8 s

Restarted 2026-12-01T18:04:34Z after a watchdog timeout: startup PASS in 33.1 s

Restarted 2026-12-01T18:08:16Z after a watchdog timeout: startup PASS in 35.3 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 2.0 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 8.35e-08 rad; drives 0 |
| velocity_probe | velocity_limit_probe | PASS | 3.2 | newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s) |
| kinematics | kinematics_compare | PASS | 2.1 | 100 configs: max link error 0.14 um, 7.09e-05 deg (tol 100 um, 0.01 deg); q drift 1.37e-05 deg |
| passive_drop | passive_drop | FAIL | 4.5 | 2.0 s under gravity, no drives: finite=True, base drift 9.94e-04 m, limit overshoot 0.000 deg |
| stills | render_poses | ERROR | 3.4 | Traceback (most recent call last): |
| sweep | render_sweep | PASS | 301.0 | 360 frames at 30 fps (0/12 sampled frames blank); bootstrap encodes sweep.mp4 |

## Notes

- **load**: bodies without sourced mass (PhysX picks a default): base_link, link_6
- **velocity_probe**: newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s)
- **velocity_probe**: Use this to decide which attribute build_asset.py authors (audit warning, MISSING M9).
- **passive_drop**: Stability smoke test only: base_link/link_6 masses are PhysX defaults (MISSING M4/M5); the motion itself is not meaningful yet.
