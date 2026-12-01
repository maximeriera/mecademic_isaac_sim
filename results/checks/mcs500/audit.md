# Audit: mcs500

USD: `C:\Users\mriera\AppData\Local\Temp\claude\350760ee2fdc74de\8e1e6f6c-93dd-4394-9204-95381c29de1d\scratchpad\main-wt\usd\mcs500\mcs500.usda`

**5 errors, 15 warnings, 1 info**

## Summary

| Key | Value |
|---|---|
| layers | 12 |
| external_assets | 0 |
| metersPerUnit | 1.0 |
| kilogramsPerUnit | 1.0 |
| upAxis | Z |
| rigid_bodies | 5 |
| total_mass_kg | 0.0 |
| mass_complete | False |
| joints | 5 |
| articulation_roots | ['/MCS500'] |
| colliders | 4 |
| visual_meshes | 4 |
| visual_points | 76210 |
| unbound_visual_gprims | 0 |
| bbox_min_m | [-0.08281, -0.046, 0.0] |
| bbox_max_m | [0.255, 0.046, 0.325] |
| bbox_size_m | [0.33781, 0.092, 0.325] |

## Rigid bodies

| Body | Mass (kg) | Diagonal inertia (kg m²) | CoM (m) |
|---|---|---|---|
| base_link | — | — | — |
| link_1 | — | — | — |
| link_2 | — | — | — |
| link_3 | — | — | — |
| link_4 | — | — | — |

## Joints

| Joint | Type | Axis | Lower | Upper | Unit | Max vel | Max effort | Drive |
|---|---|---|---|---|---|---|---|---|
| root_joint | FixedJoint | — | — | — | — | — | — | — |
| joint_1 | RevoluteJoint | Z | -140 | 140 | deg | — | — | no |
| joint_2 | RevoluteJoint | Z | -145 | 145 | deg | — | — | no |
| joint_3 | PrismaticJoint | Z | -0.102 | 0 | m | — | — | no |
| joint_4 | RevoluteJoint | Z | -3600 | 3600 | deg | — | — | no |

## ERROR (5)

- **mass** `/MCS500/Geometry/base_link`: rigid body has no MassAPI (mass/inertia left to PhysX density default)
- **mass** `/MCS500/Geometry/base_link/link_1`: rigid body has no MassAPI (mass/inertia left to PhysX density default)
- **mass** `/MCS500/Geometry/base_link/link_1/link_2`: rigid body has no MassAPI (mass/inertia left to PhysX density default)
- **mass** `/MCS500/Geometry/base_link/link_1/link_2/link_3`: rigid body has no MassAPI (mass/inertia left to PhysX density default)
- **mass** `/MCS500/Geometry/base_link/link_1/link_2/link_3/link_4`: rigid body has no MassAPI (mass/inertia left to PhysX density default)

## WARN (15)

- **drive** `/MCS500/Physics/joint_1`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/MCS500/Physics/joint_1`: no velocity limit authored
- **limits** `/MCS500/Physics/joint_1`: no effort limit authored
- **drive** `/MCS500/Physics/joint_2`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/MCS500/Physics/joint_2`: no velocity limit authored
- **limits** `/MCS500/Physics/joint_2`: no effort limit authored
- **drive** `/MCS500/Physics/joint_3`: no PhysicsDriveAPI:linear (stiffness/damping/maxForce untuned)
- **limits** `/MCS500/Physics/joint_3`: no velocity limit authored
- **limits** `/MCS500/Physics/joint_3`: no effort limit authored
- **drive** `/MCS500/Physics/joint_4`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/MCS500/Physics/joint_4`: no velocity limit authored
- **limits** `/MCS500/Physics/joint_4`: no effort limit authored
- **collision** `/MCS500/Geometry/base_link/link_1/link_2/link_3`: rigid body has no collider
- **datasheet** `total_mass_kg`: no sourced datasheet mass; skipped. TODO(source): total robot mass from MC-UM-MCS500 technical specifications.
- **datasheet** `bbox_m`: no sourced datasheet size; skipped. TODO(source): overall dimensions at zero position from the MCS500 dimensional drawing (MC-UM-MCS500).

## INFO (1)

- **joint** `/MCS500/Physics/root_joint`: body0 /MCS500 is not a rigid body (fixed to world)
