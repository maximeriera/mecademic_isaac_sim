"""Robot -> asset joint mapping, read from sources/<asset>/spec.yaml and the asset's URDF (robot side, needs PyYAML).

Mecademic RT data is in robot units: deg (deg/s) for revolute joints, mm (mm/s) for prismatic joints
(MCS500 joint 3), ordered joint 1..n. The asset uses `joint_1..joint_n` with the same zero and direction:
scripts/checks/fk.py compares the USD to real-robot logs with exactly this mapping (MCS500 directions are
still to be confirmed by logged poses, sources/MISSING.md S7).
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]


def _norm(s: str) -> str:
    return re.sub(r"[^a-z0-9]", "", str(s).lower())


@dataclass
class JointMap:
    asset: str
    robot: str                                  # spec build.robot, e.g. "Meca500", "MCS500"
    names: list[str]                            # asset joint names, robot order
    prismatic: set[str]
    limits: dict[str, tuple[float, float]]      # SI (rad / m), from the URDF

    @classmethod
    def from_spec(cls, asset: str, repo: Path = REPO) -> "JointMap":
        spec_path = repo / "sources" / asset / "spec.yaml"
        if not spec_path.is_file():
            raise FileNotFoundError(f"no spec for asset {asset!r}: {spec_path}")
        spec = yaml.safe_load(spec_path.read_text(encoding="utf-8"))
        names = list(spec["expected"]["joints"])
        urdf = ET.parse(repo / spec["build"]["urdf"]).getroot()
        types, limits = {}, {}
        for j in urdf.findall("joint"):
            types[j.get("name")] = j.get("type")
            lim = j.find("limit")
            if lim is not None and lim.get("lower") is not None:
                limits[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        missing = [n for n in names if n not in types]
        if missing:
            raise ValueError(f"{asset}: joints {missing} not in {spec['build']['urdf']}")
        bad = {n: types[n] for n in names if types[n] not in ("revolute", "continuous", "prismatic")}
        if bad:
            raise ValueError(f"{asset}: unsupported joint types {bad}")
        return cls(asset=asset, robot=spec["build"]["robot"], names=names,
                   prismatic={n for n in names if types[n] == "prismatic"},
                   limits={n: limits[n] for n in names if n in limits})

    @classmethod
    def for_robot_model(cls, model: str, repo: Path = REPO) -> "JointMap":
        """The asset whose spec `build.robot` matches the robot's model string (case/punctuation-insensitive)."""
        hits = []
        for spec_path in sorted((repo / "sources").glob("*/spec.yaml")):
            spec = yaml.safe_load(spec_path.read_text(encoding="utf-8"))
            if _norm(spec.get("build", {}).get("robot", "")) == _norm(model):
                hits.append(spec["asset"])
        if len(hits) != 1:
            raise ValueError(f"robot model {model!r} matches assets {hits}; pass --asset")
        return cls.from_spec(hits[0], repo)

    def check_robot(self, model: str, num_joints: int | None) -> list[str]:
        err = []
        if _norm(model) != _norm(self.robot):
            err.append(f"robot model {model!r} is not this asset's robot {self.robot!r} ({self.asset})")
        if num_joints is not None and num_joints != len(self.names):
            err.append(f"robot reports {num_joints} joints, asset {self.asset} has {len(self.names)}")
        return err

    def to_si(self, values) -> list[float]:
        """Robot units (deg, mm; or deg/s, mm/s) in joint order -> rad / m (rad/s, m/s)."""
        values = list(values)
        if len(values) < len(self.names):
            raise ValueError(f"{len(values)} values for {len(self.names)} joints")
        return [v * 1e-3 if n in self.prismatic else math.radians(v) for n, v in zip(self.names, values)]

    def outside_limits(self, position: list[float], tol: float = 1e-6) -> list[str]:
        out = []
        for n, v in zip(self.names, position):
            lo, hi = self.limits.get(n, (-math.inf, math.inf))
            if not lo - tol <= v <= hi + tol:
                out.append(n)
        return out
