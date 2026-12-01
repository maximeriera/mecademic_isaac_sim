# Missing source data

Every `TODO(source): ...` in the repo has a row here. Nothing in this list may be filled from
memory or by estimation; each needs a document, a CAD file, or a measurement, named in the
`Source` column once resolved.

Status: `open` / `asked` (request sent, waiting) / `resolved`.

## Meca500

| # | Item | Why it is needed | Current state | Status | Source |
|---|---|---|---|---|---|
| M1 | Hardware revision of the demo-cell robot (R3 or R4) | All other values are revision-specific | Brief says R3; preliminary USD/URDF are named `Meca500_R4` | open | |
| M2 | Total robot mass | CPU check: total mass within 5% | 4.6 kg "without the cables", same for R3 and R4 (an older brochure said 4.5 kg). `spec.yaml` carries it. base_link (M4) is derived from it, so the check now confirms the build only | resolved | Meca500 user manual MC-UM-MECA500 §3 Table 7 (latest, accessed 2026-12-01) |
| M3 | Overall dimensions at zero joint position | CPU check: bounding box | `spec.yaml` value null. Model visual bbox 0.277 × 0.106 × 0.331 m (same in preliminary and rebuilt USD) | open | |
| M4 | base_link mass + inertia | Audit (every link has mass + inertia) | 1.243 kg = manual total 4.6 kg − link_1..5 (URDF, 3.348 kg) − link_6 (M5). CoM and inertia from `step/Link_0.stp` at uniform density (`cad_mass_props.yaml`, `inertials.yaml`). Implied density 1771 kg/m³, at the low end of links 1–5 (1784–2970). Fixed-base articulation: does not enter the joint dynamics | resolved (derived) | manual total (M2) + CAD Link_0.stp |
| M5 | link_6 (flange) mass + inertia | Audit; payload dynamics | 8.6 g = CAD volume 3.18 cm³ (`step/Link_6.stp`) × aluminium 2700 kg/m³; CoM and inertia from the solid. Open: the flange alloy (steel would be ~25 g) | partial | CAD Link_6.stp + user statement "body is plain aluminium", 2026-12-01 |
| M6 | Provenance of link_1..link_5 inertials | Brief open question: are they real? | Values look CAD-exported (10 significant digits) but no source is stated; upstream README says "not yet identified or validated". Supporting evidence (`cad_mass_props.yaml`): each link's STEP centroid is within 1.9–7.1 mm of the URDF CoM, and the CAD inertia shape scaled to the URDF mass gives principal moments within 0.82–1.05 of the URDF ones, so they are consistent with the CAD; still no stated source | open | |
| M7 | Exact inertial frame rotations for link_2..link_5 | Principal axes | URDF uses rounded `rpy` (1.57, 3.1415) on top of full tensors. Need the CAD tensor in the link frame instead | open | |
| M8 | Joint position limits (manual table, degrees) | Limits table; PhysX limits | All sources in `meca500/joint_limits.md`. URDF rad values appear rounded from degrees (3.05 rad = 174.75°). Asset carries them provisionally. Meca500 user manual MC-UM-MECA500 §3 Table 7 (latest, accessed 2026-12-01) gives (R3 and R4): J1 ±175°, J2 [−70°, 90°], J3 [−135°, 70°], J4 ±170°, J5 ±115°, J6 ±36,000°; not applied yet | open | |
| M9 | Joint velocity limits | `physxJoint:maxJointVelocity` / `newton:velocityLimit` | Conflicting sets, see `meca500/joint_limits.md`. In degrees they are round: ros URDF 225/225/225/350/350/500 °/s, ros2_control 150/150/180/300/300/500 °/s; they ARE the two revisions' specs: Meca500 user manual MC-UM-MECA500 §3 Table 7 (latest, accessed 2026-12-01) lists R3 150/150/180/300/300/500 °/s and R4 225/225/225/350/350/500 °/s. The value now depends only on M1. Asset carries ros URDF values as `newton:velocityLimit` provisionally. Which attribute PhysX applies is measured by GPU session 1 (`velocity_probe`); that decides the attribute, not the value | open | |
| M10 | Joint acceleration limits | Drive tuning (session 2) | MoveIt `joint_limits.yaml` has 16.78/26.11/37.30 rad/s², no source | open | |
| M11 | Joint torque limits | Drive `maxForce` | URDF 8.4/8.4/8.4/1.25/1.25/0.75 N·m, no source; dev_ws URDF has 10.0 placeholder. Meca500 user manual MC-UM-MECA500 §3 Table 7 (latest, accessed 2026-12-01): max acceleration torque 16.6 N·m (J1–3), 2.5 N·m (J4–5), 1.5 N·m (J6), R3 and R4; max continuous torque 50% of that. Not applied yet (session 2 drives) | open | |
| M12 | Kinematic parameters from the manual (DH or equivalent) | Cross-check URDF joint origins | URDF origins: 135, 0, 135, 38(+90° about Y), 120, 70 mm | open | |
| M13 | FRF pose relative to joint_6 | `flange` frame | Position measured from CAD: Link_6 flange face is a plane at z = 0 of the link_6 frame (annulus r 5–10 mm), `flange` Xform authored there. Model zero pose: flange at (190, 0, 308) mm, axes = Ry(90°). Need the manual's FRF definition (axis directions) to close | partial | CAD (Link_6.stp) |
| M14 | Logged joint positions + matching poses from the physical robot | CPU check: FK < 1 mm | `data/` is empty. Logger ready: `scripts/data/log_meca500_poses.py` (read-only; also records model/revision → M1) | open | |
| M16 | Mecademic Euler angle convention for poses | FK orientation report | Assumed mobile XYZ, R = Rx(α)·Ry(β)·Rz(γ). Position check does not depend on it | open | |
| M17 | Exact joint_4 origin rotation | Kinematics | Source URDF uses `rpy="0 1.5708 0"` (rounded π/2): moves the zero-pose flange 0.7 µm, rotation 4e-6 rad. Negligible, but fix once M12 gives the manual's values | open | |
| M15 | Appearance reference (finish, roughness, which CAD colours are real) | Materials layer | Silver variant set from a product photo + user statement "body is plain aluminium" (2026-12-01): cad_fdfdff (link_1..5 body) = bare aluminium, metallic, roughness 0.35; screws/flange = steel; base = black satin paint (ior 1.5). Metal colours are measured F0; roughness and paint are by eye, not measured. Open: a close-up of the finish (roughness), the black variant, the small green/red/orange CAD faces on the base. Check the session 2 RTX stills against the photo | partial | user photo + statement, 2026-12-01 |

## MCS500 (SCARA)

PM = MC-PM-MCS500 programming manual FW 12.1; UM = MC-UM-MCS500 user manual (not available).

| # | Item | Why | Current state | Status | Source |
|---|---|---|---|---|---|
| S1 | STEP: base, inner arm, outer arm, quill | Build asset | Per-link STEP (coloured) + assembly in the zero position | resolved | Mecademic CAD model zip, see `mcs500/README.md` |
| S2 | Mass + inertia per link | Audit; any dynamics | None. All 5 bodies have no MassAPI (audit errors) | open | |
| S3 | Joint velocity, acceleration, torque/force limits | Limits; drive tuning | Position limits resolved (PM p.8 = robot config sn 0041). Velocity/effort not in the PM (UM "Technical specifications") | open | |
| S4 | Z / rotation coupling of the quill (ball-screw spline) | Joint model | Independent prismatic `joint_3` + revolute `joint_4`, as the controller exposes them (PM p.6: "independent degrees of freedom"). The mechanical coupling is handled by the robot's firmware below the joint level, so it is not modelled. Decided by the user on 2026-11-30 | resolved | PM p.6; user decision 2026-11-30 |
| S5 | Datasheet total mass + dimensions | CPU checks | `spec.yaml` null. Model visual bbox at q = 0: 0.338 × 0.092 × 0.325 m | open | |
| S6 | Hardware revision of the demo-cell unit | Revision-specific data | Logs/backup of sn 0041 say MCS500-R1, FW 12.1.0 | open | |
| S7 | Joint directions confirmed on the robot | FK sign convention | Taken from PM Fig. 1 (right-handed about +z; joint 3 up). Needs logged joint + pose pairs (no MCS500 logger yet; Meca500 logger is 6-axis only) | open | PM p.6 |
| S8 | Appearance reference | Materials layer | CAD face colours used (26 colours; 23 of them on the base STEP, which includes internal parts). The real arm is two-tone (PM Fig. 2); overrides in `mcs500/materials.yaml` all null | open | |
| S9 | Mass of the intermediate body `link_3` (joint 3 → joint 4) | PhysX needs a positive mass per link | Modelling convention, tied to S2 (e.g. how the spline-shaft mass is split) | open | |

## MEGP 25E / MEGP 25LS grippers

| # | Item | Why | Current state | Status | Source |
|---|---|---|---|---|---|
| G1 | STEP for each gripper + fingers | Build asset | None in repo. `~/Downloads/MEGP25.usdz` exists locally, origin unknown | open | |
| G2 | Body and finger masses | Audit | None | open | |
| G3 | Stroke and grip force | Joint limits, force-limited close | Brief: 25E 3 mm/jaw, 25LS 24 mm/jaw, both 40 N max. Needs datasheet reference | open | brief (to confirm) |
| G4 | Finger speed / closing time | Drive tuning | None | open | |
| G5 | Fingertips used in the demo cell | Geometry, collisions | **Decision needed from user** | open | |
| G6 | Mounting offset gripper base → Meca500 flange, and TCP | `tcp` frame | None | open | |

## MCS500 suction cups

| # | Item | Why | Current state | Status | Source |
|---|---|---|---|---|---|
| C1 | Which cup sizes are used in the demo cell | One variant per cup | **Decision needed from user** | open | |
| C2 | Cup geometry (STEP or drawing) per size | Surface gripper | None | open | |
| C3 | Vacuum level / holding force per cup | Surface gripper force limits | None | open | |
| C4 | Vacuum supply: through the robot or external | Scene wiring, I/O | **Decision needed from user** | open | |
