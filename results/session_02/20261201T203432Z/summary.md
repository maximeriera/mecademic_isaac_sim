# drives-and-dynamics (session 2)

Started 2026-12-01T20:34:37Z, finished 2026-12-01T20:40:00Z, exit code 1.

Startup: PASS in 32.2 s

Process started 2026-12-01T20:35:12Z: startup PASS in 32.0 s

Process started 2026-12-01T20:35:50Z: startup PASS in 31.9 s

Process started 2026-12-01T20:36:28Z: startup PASS in 32.4 s

Process started 2026-12-01T20:37:10Z: startup PASS in 32.6 s

Process started 2026-12-01T20:38:10Z: startup PASS in 31.9 s

Process started 2026-12-01T20:39:08Z: startup PASS in 32.0 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 2.3 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 1.34e-07 rad; fixed base True; drives 0 |
| dynamics | dynamics_compare | PASS | 2.9 | 50 configs: hold torque err 1.39e-06 N m, inertia rel err 1.10e-06; PhysX reports the holding torque (counteracts gravity); continuous/hold margin {'joint_1': N |
| j6_range | joint_range_probe | PASS | 5.4 | joint_6: PhysX limits [-36000.001, 36000.001] deg (authored -36000..36000); drive reached [399.985, 999.986, -999.986] for targets [400, 1000, -1000]; set_q rea |
| step | drive_step_response | PASS | 24.6 | recommended natural frequency (Hz; >= : grid maximum, could go higher): joint_1 40, joint_2 20, joint_3 40, joint_4 >=80, joint_5 40, joint_6 >=80 |
| tracking_ff | trajectory_tracking | PASS | 22.1 | max flange error 0.740 mm over speed fractions [0.25, 0.5, 1.0]; gains from step (recommended); gravity ff True |
| tracking_noff | trajectory_tracking | FAIL | 20.6 | max flange error 11.310 mm over speed fractions [0.25, 0.5, 1.0]; gains from step (recommended); gravity ff False |

## Notes

- **j6_range**: PASS: the asset can carry the manual's range (MISSING M8).
- **step**: Gains are per rad (K N m/rad, D N m s/rad) at the step pose; the inertia changes with the pose, so trajectory_tracking checks them along real moves.
