# FK checks: mcs500

| Check | Status | Detail |
|---|---|---|
| Zero pose vs independent measurement | PASS | error 0.0000 mm vs [225, 0, 109] mm (CAD assembly, spline bottom end face at x = 225, z = 109 (kinematics.yaml checks)) |
| USD joints vs body xforms (q=0) | PASS | max 0.003 um, 0.00e+00 deg |
| USD vs source URDF (200 configs) | PASS | max 0.003 um, 2.09e-06 deg |
| USD vs real robot logs | SKIPPED | no CSV logs in data\mcs500 (see sources/MISSING.md) |

Flange pose at q = 0 in base_link (model, for reference against the manual):

- position (mm): [225.0, 0.0, 109.0]
- rotation matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
- mobile-XYZ Euler (deg): [-0.0, 0.0, -0.0]
