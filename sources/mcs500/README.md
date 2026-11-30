# MCS500 sources

No vendor URDF or USD exists for the MCS500. The asset is built from the Mecademic CAD model and
the programming manual, through a kinematics table we author (`kinematics.yaml`) in which each
value names its source.

## Vendor / upstream files

| Path | Origin | Notes |
|---|---|---|
| `step/MCS500_assembled_in_zero_robot_position.stp` | `~/Downloads/MCS500-CAD-model.zip` (Mecademic CAD model; three identical downloads, same MD5). STEP timestamp 2026-02-19 | Assembly in the zero joint position, mm, frame = BRF. Four robot solids (base, proximal link, distal link, ball-screw spline) + two workspace solids (FRF reach zones). Uncoloured. Reference for frames and kinematics. |
| `step/Base.stp`, `Proximal_link.stp`, `Distal_link.stp`, `Spline_shaft.stp` | same zip | Same solids as the assembly, each in its own frame, **with CAD face colours**. Source of the visual meshes. Registered to the assembly: `step_frames.yaml`. |
| `robot_config_sn0041_RobotSV12.json` | robot sn 0041 full backup (FW 12.1.0, 2026-01-27), `mx/robot/data/config/RobotSV/RobotSV12.json` | Second source for the joint limits (`USER_LIMITS.JOINTS`). Its calibration file holds zero offsets only. |
| *(not copied)* `MSIPS.stp` | same zip | Root component `PS_SCARA_Simplified`: a power supply, not part of the robot. |
| *(not copied)* MC-PM-MCS500 programming manual, FW 12.1, rev 12.1.85-master (2026-01-12) | `~/Downloads/mc-pm-mcs500_12.1.pdf` | Vendor document, cited by page in `kinematics.yaml`. Used: p.6 joint numbering, directions (Fig. 1), zero position, BRF; p.7 FRF / Weldon flat (Fig. 2); p.8 joint limits; p.12 workspace (Fig. 5, R225). Speeds, masses and dimensions are in the user manual (MC-UM-MCS500), which is not available. The older `mc-pm-mcs500.pdf` is FW 11.3. |

## Project files (ours)

| Path | What | Edited by |
|---|---|---|
| `kinematics.yaml` | Joint types, origins, axes, position limits, flange; each with its source | hand |
| `spec.yaml` | Datasheet values (null until sourced), expected names, FK check config, build settings | hand |
| `meshes.yaml` | Which STEP feeds which link; reference assembly; collision mode | hand |
| `step_frames.yaml` | STEP → link-frame transform per link (registration residual p99 ≤ 0.09 mm) | `step_to_mesh.py --asset mcs500 --register` |
| `materials.yaml` | Appearance overrides per CAD colour (all null; MISSING S8) | `build_asset.py` (derived fields), hand (overrides) |

## How the measurements were taken

All from `step/MCS500_assembled_in_zero_robot_position.stp`, with OpenCascade (cadquery-ocp):

- **Joint axes.** Cylindrical faces with vertical axes. The base and proximal-link bores are coaxial at
  x = 0. The proximal and distal bores are coaxial at x = 100.00. The distal-link nuts and the spline
  shaft are coaxial at x = 225.00. All at y = 0. So L1 = 100 mm and L2 = 125 mm, and L1 + L2 = 225 mm
  matches PM Fig. 5 (R225). The workspace solids' R125 arcs are centred at 100 mm × (cos ±140°, sin ±140°),
  consistent with the joint 1 limit.
- **FRF.** The spline shaft's bottom end face is at z = 109.00 with the shaft fully up (d3 = 0). The FRF
  workspace solid spans z = 7…109, which is the 102 mm stroke. The Weldon flat at the bottom end
  (z 109–121) has outward normal +x, so the FRF axes equal the BRF axes at q = 0. The spline STEP's own
  origin coincides with this point (identity transform in `step_frames.yaml`).

## Modelling choices (not data)

- **Joints 3 and 4.** Modelled as two independent joints (prismatic, then revolute) on the spline axis,
  as the PM describes them ("independent degrees of freedom"). This needs a massless intermediate
  body, `link_3`. The ball-screw spline couples them mechanically, but the controller exposes them as
  independent joints. Decided by the user on 2026-11-30 (MISSING S4).
- **Collisions.** One convex hull per link. The arch-shaped proximal link's hull also fills the space
  under the arch. The spline shaft and the distal link are filtered from colliding with each other
  (the shaft runs through the arm's nuts).
- **Joint 1/2 frame height.** z = 0 (BRF plane). It doesn't matter for vertical revolute axes.
