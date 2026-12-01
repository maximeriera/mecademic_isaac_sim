# pipeline-check (session 1)

Started 2026-12-01T20:20:05Z, finished 2026-12-01T20:22:17Z, exit code 0.

Startup: PASS in 39.1 s

Process started 2026-12-01T20:20:46Z: startup PASS in 41.9 s

Process started 2026-12-01T20:21:32Z: startup PASS in 40.5 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 1.1 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 1.34e-07 rad; fixed base True; drives 0 |
| velocity_probe | velocity_limit_probe | PASS | 3.7 | newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s) |

## Notes

- **velocity_probe**: newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s)
- **velocity_probe**: Use this to decide which attribute build_asset.py authors (audit warning, MISSING M9).
