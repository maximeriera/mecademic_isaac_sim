# pipeline-check (session 1)

Started 2026-12-01T19:43:47Z, finished 2026-12-01T20:07:08Z, exit code 1.

Startup: PASS in 31.8 s

Process started 2026-12-01T19:44:22Z: startup PASS in 32.1 s

Process started 2026-12-01T19:44:58Z: startup PASS in 32.0 s

Process started 2026-12-01T19:47:33Z after a watchdog timeout: startup PASS in 32.1 s

Process started 2026-12-01T19:50:07Z after a watchdog timeout: startup PASS in 32.0 s

Process started 2026-12-01T19:52:12Z after a watchdog timeout: startup PASS in 32.1 s

Process started 2026-12-01T19:52:51Z: startup PASS in 31.8 s

Process started 2026-12-01T19:54:56Z after a watchdog timeout: startup PASS in 32.2 s

Process started 2026-12-01T19:55:35Z: startup PASS in 32.2 s

Process started 2026-12-01T20:00:38Z: startup PASS in 31.8 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | PASS | 1.4 | 6 DOFs ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']; limits max err 8.35e-08 rad; fixed base True; drives 0 |
| velocity_probe | velocity_limit_probe | TIMEOUT |  | watchdog: velocity_probe exceeded its timeout after 120 s |
| kinematics | kinematics_compare | PASS | 3.1 | 100 configs: max link error 0.14 um, 7.09e-05 deg (tol 100 um, 0.01 deg); q drift 1.37e-05 deg |
| passive_drop | passive_drop | PASS | 3.9 | 2.0 s under gravity, no drives: finite=True, base drift 0.00e+00 m, limit overshoot 0.000 deg |
| stills | render_poses | PASS | 268.7 | 3 PNG; blank-frame check ok; pose error 1.1e-16 m |
| sweep | render_sweep | PASS | 358.1 | 360 frames at 30 fps (0/12 sampled frames blank); bootstrap encodes sweep.mp4 |

## Notes

- **load**: bodies without sourced mass (PhysX picks a default): base_link, link_6
- **passive_drop**: Stability smoke test only: base_link/link_6 masses are PhysX defaults (MISSING M4/M5); the motion itself is not meaningful yet.
- **stills**: Check the PNGs by eye against the real robot's finish (MISSING M15).
