# pipeline-check (session 1)

Started 2026-12-01T17:54:33Z, finished 2026-12-01T17:56:50Z, exit code 3.

Startup: PASS in 35.0 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.1 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 2.2 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 8.35e-08 rad; drives 0 |
| velocity_probe | velocity_limit_probe | PASS | 1.6 | newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s) |
| kinematics | kinematics_compare | PASS | 8.1 | 100 configs: max link error 0.14 um, 7.09e-05 deg (tol 100 um, 0.01 deg); q drift 1.37e-05 deg |
| passive_drop | passive_drop | TIMEOUT |  | watchdog: passive_drop exceeded its timeout after 90 s |

## Notes

- **load**: bodies without sourced mass (PhysX picks a default): base_link, link_6
- **velocity_probe**: newton only -> newton:velocityLimit (rad/s); with physxJoint:maxJointVelocity also set -> physxJoint:maxJointVelocity (rad/s)
- **velocity_probe**: Use this to decide which attribute build_asset.py authors (audit warning, MISSING M9).
