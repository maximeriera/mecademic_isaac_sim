# FK checks: meca500

| Check | Status | Detail |
|---|---|---|
| Zero pose vs independent measurement | SKIPPED | no fk.expected_zero_pose_mm in spec |
| USD joints vs body xforms (q=0) | PASS | max 0.016 um, 1.71e-06 deg |
| USD vs source URDF (200 configs) | PASS | max 0.016 um, 2.70e-06 deg |
| USD vs real robot logs | SKIPPED | no CSV logs in data\meca500 (see sources/MISSING.md) |

Flange pose at q = 0 in base_link (model, for reference against the manual):

- position (mm): [190.0, 0.0, 307.9993]
- rotation matrix: [[-4e-06, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, -4e-06]]
- mobile-XYZ Euler (deg): [0.0, 89.9998, 0.0]
