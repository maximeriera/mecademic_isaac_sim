# Audit: meca500

USD: `C:\Users\mriera\AppData\Local\Temp\claude\350760ee2fdc74de\8e1e6f6c-93dd-4394-9204-95381c29de1d\scratchpad\main-wt\usd\meca500\meca500.usda`

**2 errors, 20 warnings, 1 info**

## Summary

| Key | Value |
|---|---|
| layers | 12 |
| external_assets | 0 |
| metersPerUnit | 1.0 |
| kilogramsPerUnit | 1.0 |
| upAxis | Z |
| rigid_bodies | 7 |
| total_mass_kg | 3.3480897545814514 |
| mass_complete | False |
| joints | 7 |
| articulation_roots | ['/Meca500'] |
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
| base_link | — | — | — |
| link_1 | 0.5431 | 0.0005, 0.000835, 0.000916 | -2.04e-05, 0.00201, -0.023 |
| link_2 | 1.209 | 0.00145, 0.00333, 0.00399 | -0.00508, 0.00633, 0.0469 |
| link_3 | 0.8981 | 0.000569, 0.000981, 0.00104 | 0.00986, 0.00343, 0.0151 |
| link_4 | 0.2094 | 0.000137, 0.000174, 0.000231 | 6.1e-05, 0.00225, 0.0898 |
| link_5 | 0.4882 | 0.000155, 0.00041, 0.000437 | 3.55e-05, 0.00373, 0.0222 |
| link_6 | — | — | — |

## Joints

| Joint | Type | Axis | Lower | Upper | Unit | Max vel | Max effort | Drive |
|---|---|---|---|---|---|---|---|---|
| world_to_base_link | FixedJoint | — | — | — | — | — | — | — |
| joint_1 | RevoluteJoint | Z | -174.8 | 174.8 | deg | 224.9 | 8.4 | no |
| joint_2 | RevoluteJoint | Y | -69.9 | 89.95 | deg | 224.9 | 8.4 | no |
| joint_3 | RevoluteJoint | Y | -134.6 | 69.9 | deg | 224.9 | 8.4 | no |
| joint_4 | RevoluteJoint | Z | -169.6 | 169.6 | deg | 350 | 1.25 | no |
| joint_5 | RevoluteJoint | Y | -114.6 | 114.6 | deg | 350 | 1.25 | no |
| joint_6 | RevoluteJoint | Z | -359.8 | 359.8 | deg | 500 | 0.75 | no |

## ERROR (2)

- **mass** `/Meca500/Geometry/world/base_link`: rigid body has no MassAPI (mass/inertia left to PhysX density default)
- **mass** `/Meca500/Geometry/world/base_link/link_1/link_2/link_3/link_4/link_5/link_6`: rigid body has no MassAPI (mass/inertia left to PhysX density default)

## WARN (20)

- **drive** `/Meca500/Physics/joint_1`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/Meca500/Physics/joint_1`: velocity limit only as newton:velocityLimit = 224.9 deg/s (NewtonJointAPI); physxJoint:maxJointVelocity not set. Verify in GPU session 1 which one Isaac Sim 6.2 applies
- **limits** `/Meca500/Physics/joint_1`: effort limit only as urdf:limit:effort = 8.4; not applied until a drive maxForce is set
- **drive** `/Meca500/Physics/joint_2`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/Meca500/Physics/joint_2`: velocity limit only as newton:velocityLimit = 224.9 deg/s (NewtonJointAPI); physxJoint:maxJointVelocity not set. Verify in GPU session 1 which one Isaac Sim 6.2 applies
- **limits** `/Meca500/Physics/joint_2`: effort limit only as urdf:limit:effort = 8.4; not applied until a drive maxForce is set
- **drive** `/Meca500/Physics/joint_3`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/Meca500/Physics/joint_3`: velocity limit only as newton:velocityLimit = 224.9 deg/s (NewtonJointAPI); physxJoint:maxJointVelocity not set. Verify in GPU session 1 which one Isaac Sim 6.2 applies
- **limits** `/Meca500/Physics/joint_3`: effort limit only as urdf:limit:effort = 8.4; not applied until a drive maxForce is set
- **drive** `/Meca500/Physics/joint_4`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/Meca500/Physics/joint_4`: velocity limit only as newton:velocityLimit = 350 deg/s (NewtonJointAPI); physxJoint:maxJointVelocity not set. Verify in GPU session 1 which one Isaac Sim 6.2 applies
- **limits** `/Meca500/Physics/joint_4`: effort limit only as urdf:limit:effort = 1.25; not applied until a drive maxForce is set
- **drive** `/Meca500/Physics/joint_5`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/Meca500/Physics/joint_5`: velocity limit only as newton:velocityLimit = 350 deg/s (NewtonJointAPI); physxJoint:maxJointVelocity not set. Verify in GPU session 1 which one Isaac Sim 6.2 applies
- **limits** `/Meca500/Physics/joint_5`: effort limit only as urdf:limit:effort = 1.25; not applied until a drive maxForce is set
- **drive** `/Meca500/Physics/joint_6`: no PhysicsDriveAPI:angular (stiffness/damping/maxForce untuned)
- **limits** `/Meca500/Physics/joint_6`: velocity limit only as newton:velocityLimit = 500 deg/s (NewtonJointAPI); physxJoint:maxJointVelocity not set. Verify in GPU session 1 which one Isaac Sim 6.2 applies
- **limits** `/Meca500/Physics/joint_6`: effort limit only as urdf:limit:effort = 0.75; not applied until a drive maxForce is set
- **datasheet** `total_mass_kg`: no sourced datasheet mass; skipped. TODO(source): total robot mass from the Meca500 datasheet/user manual (revision-specific).
- **datasheet** `bbox_m`: no sourced datasheet size; skipped. TODO(source): overall dimensions at zero position from the Meca500 dimensional drawing.

## INFO (1)

- **joint** `/Meca500/Physics/world_to_base_link`: body0 /Meca500 is not a rigid body (fixed to world)
