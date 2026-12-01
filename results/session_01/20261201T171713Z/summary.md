# pipeline-check (session 1)

Started 2026-12-01T17:22:18Z, finished 2026-12-01T17:26:19Z, exit code 3.

Startup: PASS in 53.7 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| load | load_asset | ERROR | 3.9 | Traceback (most recent call last): |
| velocity_probe | velocity_limit_probe | ERROR | 0.6 | Traceback (most recent call last): |
| kinematics | kinematics_compare | ERROR | 1.1 | Traceback (most recent call last): |
| passive_drop | passive_drop | ERROR | 1.7 | Traceback (most recent call last): |
| stills | ? | TIMEOUT |  | watchdog: stills exceeded its timeout after 180 s |
