# pipeline-check (session 1)

Started 2026-12-01T18:42:49Z, finished 2026-12-01T18:59:26Z, exit code 1.

Startup: PASS in 34.1 s

Process started 2026-12-01T18:43:25Z: startup PASS in 31.9 s

Process started 2026-12-01T18:44:01Z: startup PASS in 31.9 s

Process started 2026-12-01T18:44:37Z: startup PASS in 32.0 s

Process started 2026-12-01T18:45:13Z: startup PASS in 32.4 s

Process started 2026-12-01T18:45:49Z: startup PASS in 31.9 s

Process started 2026-12-01T18:49:23Z after a watchdog timeout: startup PASS in 32.7 s

Process started 2026-12-01T18:52:58Z after a watchdog timeout: startup PASS in 32.0 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | ERROR | 1.1 | Traceback (most recent call last): |
| velocity_probe | velocity_limit_probe | ERROR | 1.0 | Traceback (most recent call last): |
| kinematics | kinematics_compare | ERROR | 1.0 | Traceback (most recent call last): |
| passive_drop | passive_drop | ERROR | 1.0 | Traceback (most recent call last): |
| stills | render_poses | TIMEOUT |  | watchdog: stills exceeded its timeout after 180 s |
| sweep | render_sweep | PASS | 355.9 | 360 frames at 30 fps (0/12 sampled frames blank); bootstrap encodes sweep.mp4 |
