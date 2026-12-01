# validate-asset (session 3)

Started 2026-12-01T20:50:08Z, finished 2026-12-01T20:59:11Z, exit code 0.

Startup: PASS in 31.8 s

Process started 2026-12-01T20:50:43Z: startup PASS in 32.4 s

Process started 2026-12-01T20:51:19Z: startup PASS in 32.1 s

Process started 2026-12-01T20:51:58Z: startup PASS in 32.1 s

Process started 2026-12-01T20:52:38Z: startup PASS in 32.0 s

Process started 2026-12-01T20:53:18Z: startup PASS in 32.2 s

Process started 2026-12-01T20:55:00Z: startup PASS in 32.0 s

Process started 2026-12-01T20:56:36Z: startup PASS in 32.1 s

Process started 2026-12-01T20:58:17Z: startup PASS in 32.4 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 1.3 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 1.18e-05 rad; fixed base True; drives 6 |
| kinematics | kinematics_compare | PASS | 3.3 | 100 configs: max link error 0.16 um, 9.24e-05 deg (tol 100 um, 0.01 deg); q drift 6.77e-06 deg |
| passive_drop | passive_drop | PASS | 3.9 | 2.0 s under gravity, no drives: finite=True, base drift 0.00e+00 m, limit overshoot 0.000 deg |
| dynamics | dynamics_compare | PASS | 3.9 | 50 configs: hold torque err 1.65e-06 N m, inertia rel err 2.22e-06; PhysX reports the holding torque (counteracts gravity); continuous/hold margin {'joint_1': N |
| tracking | trajectory_tracking | PASS | 67.7 | max flange error 0.713 mm over speed fractions [0.25, 0.5, 1.0]; gains from asset drives; gravity ff True |
| tracking_noff | trajectory_tracking | INFO | 61.5 | max flange error 11.310 mm over speed fractions [0.25, 0.5, 1.0]; gains from asset drives; gravity ff False |
| tracking_payload | trajectory_tracking | INFO | 66.7 | max flange error 1.830 mm over speed fractions [0.25, 0.5, 1.0]; gains from asset drives; gravity ff True |
| step_payload | drive_step_response | PASS | 21.4 | recommended natural frequency (Hz; >= : grid maximum, could go higher): joint_1 20, joint_2 10, joint_3 20, joint_4 40, joint_5 20, joint_6 >=80 |

## Notes

- **passive_drop**: Stability smoke test only: no drives, so the arm falls to its limits; the motion is not a result. base_link/link_6 inertials are derived (MISSING M4/M5), not measured.
- **step_payload**: Gains are per rad (K N m/rad, D N m s/rad) at the step pose; the inertia changes with the pose, so trajectory_tracking checks them along real moves.
