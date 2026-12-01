# visual-tracking (session 4)

Started 2026-12-01T21:01:48Z, finished 2026-12-01T21:29:53Z, exit code 0.

Startup: PASS in 32.4 s

Process started 2026-12-01T21:02:23Z: startup PASS in 31.8 s

Process started 2026-12-01T21:03:16Z: startup PASS in 31.8 s

Process started 2026-12-01T21:04:09Z: startup PASS in 32.4 s

Process started 2026-12-01T21:05:02Z: startup PASS in 31.9 s

Process started 2026-12-01T21:11:04Z: startup PASS in 32.6 s

Process started 2026-12-01T21:17:07Z: startup PASS in 31.9 s

Process started 2026-12-01T21:23:06Z: startup PASS in 32.4 s

| Task | Kind | Status | Time (s) | Result |
|---|---|---|---|---|
| env | env_report | INFO | 0.0 | Isaac Sim ('6.2.0', 'rc.14', '6', '2', '0', 'rc', '14', 'release.52805.02189a84.gl'), USD 0.25.11 |
| tracking | trajectory_tracking | INFO | 17.8 | max flange error 0.713 mm over speed fractions [1.0]; gains from asset drives; gravity ff True |
| tracking_noff | trajectory_tracking | INFO | 18.6 | max flange error 11.310 mm over speed fractions [1.0]; gains from asset drives; gravity ff False |
| tracking_payload | trajectory_tracking | INFO | 18.4 | max flange error 1.830 mm over speed fractions [1.0]; gains from asset drives; gravity ff True |
| video_tracking | render_replay | PASS | 327.4 | 206 frames: tracking at 1 x speed; bootstrap encodes video_tracking.mp4 |
| video_tracking_x20 | render_replay | PASS | 328.3 | 206 frames: tracking at 1 x speed, deviation x20; bootstrap encodes video_tracking_x20.mp4 |
| video_noff | render_replay | PASS | 324.6 | 206 frames: tracking_noff at 1 x speed; bootstrap encodes video_noff.mp4 |
| video_payload | render_replay | PASS | 374.4 | 411 frames: tracking_payload at 1 x speed, 2x slow motion; bootstrap encodes video_payload.mp4 |
