# Audit: meca500

USD: `C:\Users\mriera\dev_ws\mecademic_isaac_sim\usd\meca500\meca500.usda`

**0 errors, 1 warnings, 2 info**

## Summary

| Key | Value |
|---|---|
| layers | 12 |
| external_assets | 0 |
| metersPerUnit | 1.0 |
| kilogramsPerUnit | 1.0 |
| upAxis | Z |
| rigid_bodies | 7 |
| total_mass_kg | 4.600000073201954 |
| mass_complete | True |
| joints | 7 |
| articulation_roots | {'/Meca500': ['PhysicsArticulationRootAPI', 'NewtonArticulationRootAPI']} |
| colliders | 10 |
| visual_meshes | 7 |
| visual_points | 150490 |
| unbound_visual_gprims | 0 |
| bbox_min_m | [-0.087, -0.05138, -1e-05] |
| bbox_max_m | [0.19019, 0.055, 0.33051] |
| bbox_size_m | [0.27719, 0.10638, 0.33052] |

## Rigid bodies

| Body | Mass (kg) | Diagonal inertia (kg m²) | CoM (m) |
|---|---|---|---|
| base_link | 1.243 | 0.00139, 0.00181, 0.00186 | -0.0105, -3.4e-05, 0.0397 |
| link_1 | 0.5431 | 0.0005, 0.000835, 0.000916 | -2.04e-05, 0.00201, -0.023 |
| link_2 | 1.209 | 0.00145, 0.00333, 0.00399 | -0.00508, 0.00633, 0.0469 |
| link_3 | 0.8981 | 0.000569, 0.000981, 0.00104 | 0.00986, 0.00343, 0.0151 |
| link_4 | 0.2094 | 0.000137, 0.000174, 0.000231 | 6.1e-05, 0.00225, 0.0898 |
| link_5 | 0.4882 | 0.000155, 0.00041, 0.000437 | 3.55e-05, 0.00373, 0.0222 |
| link_6 | 0.00859 | 2.97e-07, 3.04e-07, 4.41e-07 | 7e-06, -1e-06, -0.00584 |

## Joints

| Joint | Type | Axis | Lower | Upper | Unit | Max vel | Max effort | Drive |
|---|---|---|---|---|---|---|---|---|
| world_to_base_link | FixedJoint | — | — | — | — | — | — | — |
| joint_1 | RevoluteJoint | Z | -175 | 175 | deg | 225 | 16.6 | yes |
| joint_2 | RevoluteJoint | Y | -70 | 90 | deg | 225 | 16.6 | yes |
| joint_3 | RevoluteJoint | Y | -135 | 70 | deg | 225 | 16.6 | yes |
| joint_4 | RevoluteJoint | Z | -170 | 170 | deg | 350 | 2.5 | yes |
| joint_5 | RevoluteJoint | Y | -115 | 115 | deg | 350 | 2.5 | yes |
| joint_6 | RevoluteJoint | Z | -3.6e+04 | 3.6e+04 | deg | 500 | 1.5 | yes |

## WARN (1)

- **datasheet** `bbox_m`: no sourced datasheet size; skipped. TODO(source): overall dimensions at zero position from the Meca500 dimensional drawing.

## INFO (2)

- **joint** `/Meca500/Physics/world_to_base_link`: body0 /Meca500 is not a rigid body (fixed to world)
- **datasheet** `total_mass_kg`: model 4.6000 kg vs datasheet 4.6 kg: 0.0% (tolerance 5%)
