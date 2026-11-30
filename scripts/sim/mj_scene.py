"""MuJoCo model of an asset (from its URDF) placed in a cell scene, for kinematic playback on CPU.

  from mj_scene import load_scene
  sim = load_scene("meca500", scene="scripts/sim/scenes/example_cell.xml", clearance_mm=5)
  sim.set_q({"joint_1": 0.3, ...})          # rad / m, asset joint names (the connector's JointState names)
  sim.flange_pose()                          # 4x4, metres, world frame
  sim.contacts()                             # robot vs cell contacts (and closer than the clearance)

KINEMATIC ONLY. The robot is posed from received joint values and nothing is ever integrated
(mj_fwdPosition, never mj_step): the robot controller is the source of truth, as in
scripts/gpu/follow_stream.py. Masses and inertias are incomplete (sources/MISSING.md M2-M5, S2), so the
compiler clamps them (boundmass/boundinertia) only to let MuJoCo compile; no dynamics quantity of this
model means anything.

Collision geometry is MuJoCo's convex hull of each URDF <collision> mesh, so contacts are conservative
(a hull can touch where the real link does not). Model concave cell parts as several primitives.
Self-collision is not checked: the hulls of non-adjacent links overlap at q=0 (Meca500 base_link/link_2),
and the controller does its own checks.

Scene file: an MJCF whose worldbody may hold a body named `robot_base` where the robot base is attached
(default: world origin). Everything in the scene that is not the robot is "cell". Template:
scripts/sim/scenes/example_cell.xml.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
ROBOT_PREFIX = "robot/"
BASE_MOUNT = "robot_base"

#: URDF -> MJCF compiler settings. discardvisual=false keeps the coloured visual meshes (group 1, no
#: contacts) next to the collision meshes (group 0). boundmass/boundinertia only make the model compile
#: (see module doc).
_COMPILER = ('<mujoco><compiler discardvisual="false" strippath="false" fusestatic="false" '
             'boundmass="1e-6" boundinertia="1e-9" angle="radian"/></mujoco>')

#: Used when no scene file is given: a floor and lights.
DEFAULT_SCENE = """<mujoco model="default_cell">
  <visual><headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.82 0.82" rgb2="0.74 0.74 0.74"
             width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="8 8" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light pos="0.6 -0.6 1.5" dir="-0.4 0.4 -1"/>
    <geom name="floor" type="plane" size="1 1 0.01" material="grid" group="2"/>
  </worldbody>
</mujoco>
"""


def load_spec_yaml(asset: str, repo: Path = REPO) -> dict:
    path = repo / "sources" / asset / "spec.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"no spec for asset {asset!r}: {path}")
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def urdf_to_mjcf_string(urdf: Path) -> str:
    """The URDF with absolute mesh paths and MuJoCo compiler settings, ready for MjSpec.from_string."""
    text = urdf.read_text(encoding="utf-8")
    missing = []

    def absolute(m):
        p = (urdf.parent / m.group(1)).resolve()
        if not p.is_file():
            missing.append(m.group(1))
        return f'filename="{p.as_posix()}"'

    text = re.sub(r'filename="([^"]+)"', absolute, text)
    if missing:
        raise FileNotFoundError(
            f"{urdf.name}: {len(missing)} mesh files missing (e.g. {missing[0]}). Meshes are generated, not "
            f"committed: run scripts/convert/build_asset.py --asset <name> --meshes")
    text, n = re.subn(r"(<robot\b[^>]*>)", lambda m: m.group(1) + _COMPILER, text, count=1)
    if not n:
        raise ValueError(f"{urdf}: no <robot> element")
    return text


def robot_spec(asset: str, repo: Path = REPO) -> tuple[mujoco.MjSpec, dict]:
    """MjSpec of the asset's URDF with a `flange` site (spec build.flange). Returns (spec, spec.yaml)."""
    meta = load_spec_yaml(asset, repo)
    build = meta["build"]
    spec = mujoco.MjSpec.from_string(urdf_to_mjcf_string(repo / build["urdf"]))
    parent = spec.body(build["flange"]["parent_link"])
    if parent is None:
        raise ValueError(f"{asset}: flange parent {build['flange']['parent_link']!r} is not a URDF link")
    # The FRF is authored at the parent link origin for every asset (spec build.flange.doc; frames.usda).
    parent.add_site(name="flange", size=[0.004, 0, 0], rgba=[1, 0.2, 0.2, 1], group=3)
    return spec, meta


@dataclass
class Contact:
    robot_body: str
    cell_body: str
    cell_geom: str
    dist_mm: float                 # < 0: penetration; >= 0: closer than the clearance, not touching

    @property
    def pair(self) -> tuple[str, str]:
        return self.robot_body, self.cell_geom


@dataclass
class RobotSim:
    asset: str
    model: mujoco.MjModel
    data: mujoco.MjData
    joint_names: list[str]
    qpos_adr: dict[str, int]
    limits: dict[str, tuple[float, float]]
    flange_site: int
    robot_bodies: set[int]
    moving_bodies: set[int]
    clearance_mm: float = 0.0
    _cell_name: dict[int, str] = field(default_factory=dict)

    def set_q(self, q: dict[str, float]) -> None:
        """Pose the robot (rad / m by asset joint name; joints not given keep their value) and run
        position-level kinematics + collision detection."""
        for n, v in q.items():
            adr = self.qpos_adr.get(n)
            if adr is not None:
                self.data.qpos[adr] = v
        mujoco.mj_fwdPosition(self.model, self.data)

    def q(self) -> dict[str, float]:
        return {n: float(self.data.qpos[a]) for n, a in self.qpos_adr.items()}

    def outside_limits(self, q: dict[str, float], tol: float = 1e-6) -> list[str]:
        return [n for n, v in q.items() if n in self.limits
                and not self.limits[n][0] - tol <= v <= self.limits[n][1] + tol]

    def flange_pose(self) -> np.ndarray:
        M = np.eye(4)
        M[:3, :3] = self.data.site_xmat[self.flange_site].reshape(3, 3)
        M[:3, 3] = self.data.site_xpos[self.flange_site]
        return M

    def body_pose(self, name: str) -> np.ndarray:
        b = self.model.body(name).id
        M = np.eye(4)
        M[:3, :3] = self.data.xmat[b].reshape(3, 3)
        M[:3, 3] = self.data.xpos[b]
        return M

    def contacts(self) -> list[Contact]:
        """Moving robot links vs cell geometry, at the current pose (after set_q).

        Includes pairs closer than the clearance (dist_mm >= 0). One entry per (link, cell geom), the
        deepest. Robot base vs cell (it stands on it) and robot vs robot are not reported."""
        m, d = self.model, self.data
        best: dict[tuple[int, int], float] = {}
        for c in d.contact[:d.ncon]:
            b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            g1, g2 = int(c.geom1), int(c.geom2)
            if b1 in self.robot_bodies and b2 in self.robot_bodies:
                continue
            if b2 in self.moving_bodies:
                b1, b2, g1, g2 = b2, b1, g2, g1
            if b1 not in self.moving_bodies or b2 in self.robot_bodies:
                continue
            key = (b1, g2)
            best[key] = min(best.get(key, np.inf), float(c.dist))
        return sorted((Contact(m.body(b).name.removeprefix(ROBOT_PREFIX), m.body(int(m.geom_bodyid[g])).name,
                               self._geom_name(g), dist * 1e3)
                       for (b, g), dist in best.items()), key=lambda c: c.dist_mm)

    def _geom_name(self, g: int) -> str:
        if g not in self._cell_name:
            name = self.model.geom(g).name
            self._cell_name[g] = name or f"{self.model.body(int(self.model.geom_bodyid[g])).name}#geom{g}"
        return self._cell_name[g]


def load_scene(asset: str, scene: Path | str | None = None, clearance_mm: float = 0.0,
               repo: Path = REPO) -> RobotSim:
    """The asset attached to the scene's `robot_base` body (or the world origin)."""
    rspec, meta = robot_spec(asset, repo)
    if scene is None:
        world = mujoco.MjSpec.from_string(DEFAULT_SCENE)
    else:
        world = mujoco.MjSpec.from_file(str(Path(scene).resolve()))
    mount = world.body(BASE_MOUNT)
    frame = (mount if mount is not None else world.worldbody).add_frame()
    # The attached robot keeps its own angle units: scene files use MJCF's default (degrees) or their own.
    frame.attach_body(rspec.body("base_link"), ROBOT_PREFIX, "")
    for a, b in meta["build"].get("filtered_pairs") or []:
        world.add_exclude(bodyname1=ROBOT_PREFIX + a, bodyname2=ROBOT_PREFIX + b)

    model = world.compile()
    if clearance_mm:
        # Contacts are generated below this distance, so near misses are reported with dist >= 0.
        for g in range(model.ngeom):
            if model.body(int(model.geom_bodyid[g])).name.startswith(ROBOT_PREFIX) and model.geom_contype[g]:
                model.geom_margin[g] = clearance_mm * 1e-3
    data = mujoco.MjData(model)

    robot_bodies = {b for b in range(model.nbody) if model.body(b).name.startswith(ROBOT_PREFIX)}
    joint_ids = [j for j in range(model.njnt) if model.joint(j).name.startswith(ROBOT_PREFIX)]
    jbody = {int(model.jnt_bodyid[j]) for j in joint_ids}
    moving = set()
    for b in robot_bodies:                       # a body moves if it or an ancestor carries a robot joint
        x = b
        while x:
            if x in jbody:
                moving.add(b)
                break
            x = int(model.body_parentid[x])
    names = [model.joint(j).name.removeprefix(ROBOT_PREFIX) for j in joint_ids]
    expected = list(meta["expected"]["joints"])
    if names != expected:
        raise ValueError(f"{asset}: URDF joints {names} != spec expected.joints {expected}")
    limits = {n: (float(model.jnt_range[j][0]), float(model.jnt_range[j][1]))
              for n, j in zip(names, joint_ids) if model.jnt_limited[j]}
    sim = RobotSim(asset, model, data, names, {n: int(model.jnt_qposadr[j]) for n, j in zip(names, joint_ids)},
                   limits, model.site(ROBOT_PREFIX + "flange").id, robot_bodies, moving, clearance_mm)
    mujoco.mj_fwdPosition(model, data)
    return sim
