"""The standard message between the robot connector and the simulator, and recordings of it.

Payload: ROS 2 `sensor_msgs/JointState`, field for field. On a TCP stream and in a recording each message is
one line of JSON framed as a rosbridge v2 `publish` operation, so any rosbridge/roslibpy tool can read it:

  {"op":"publish","topic":"/joint_states","msg":{"header":{"stamp":{"sec":1764500000,"nanosec":120000000},
   "frame_id":""},"name":["joint_1",...],"position":[...],"velocity":[...],"effort":[]}}

Units follow ROS REP 103: rad and rad/s for revolute joints, m and m/s for prismatic joints. Joint names are
the asset's (`joint_1..joint_n`, sources/<asset>/spec.yaml `expected.joints`). `velocity`/`effort` may be
empty (ROS convention: not available).

A second topic, /connector/info (`std_msgs/String`, JSON text in `data`), describes the source: asset, robot
model/serial/firmware, simulation mode, which RT field feeds `position`. It comes first in every recording
and on every new TCP connection, and again whenever it changes.

Stdlib only: also imported inside the Isaac Sim container (scripts/gpu).
"""

from __future__ import annotations

import bisect
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

JOINT_STATES = "/joint_states"
INFO = "/connector/info"
SCHEMA = "mecademic_isaac_sim/connector/1"      # in every info message; bump on an incompatible change


@dataclass
class JointState:
    stamp: float                                # s since the Unix epoch
    name: list[str]
    position: list[float]
    velocity: list[float] = field(default_factory=list)
    effort: list[float] = field(default_factory=list)

    def __post_init__(self):
        n = len(self.name)
        if len(self.position) != n:
            raise ValueError(f"{n} names but {len(self.position)} positions")
        for k in ("velocity", "effort"):
            if len(getattr(self, k)) not in (0, n):
                raise ValueError(f"{n} names but {len(getattr(self, k))} {k} values")
        if not all(math.isfinite(v) for v in self.position):
            raise ValueError(f"non-finite position {self.position}")

    def positions(self) -> dict[str, float]:
        return dict(zip(self.name, self.position))

    def to_msg(self) -> dict:
        sec = math.floor(self.stamp)
        nsec = min(int(round((self.stamp - sec) * 1e9)), 999_999_999)
        return {"header": {"stamp": {"sec": sec, "nanosec": nsec}, "frame_id": ""},
                "name": list(self.name), "position": [float(v) for v in self.position],
                "velocity": [float(v) for v in self.velocity], "effort": [float(v) for v in self.effort]}

    @classmethod
    def from_msg(cls, msg: dict) -> "JointState":
        st = msg.get("header", {}).get("stamp", {})
        return cls(stamp=st.get("sec", 0) + st.get("nanosec", 0) * 1e-9, name=list(msg["name"]),
                   position=[float(v) for v in msg["position"]],
                   velocity=[float(v) for v in msg.get("velocity") or []],
                   effort=[float(v) for v in msg.get("effort") or []])


def encode(topic: str, msg: dict) -> str:
    return json.dumps({"op": "publish", "topic": topic, "msg": msg}, separators=(",", ":"))


def encode_joint_state(js: JointState) -> str:
    return encode(JOINT_STATES, js.to_msg())


def encode_info(info: dict) -> str:
    return encode(INFO, {"data": json.dumps({"schema": SCHEMA} | info, sort_keys=True)})


def decode(line: str):
    """One line -> ("joint_state", JointState) | ("info", dict) | (topic, raw msg) for other topics."""
    d = json.loads(line)
    if d.get("op") != "publish" or "topic" not in d or "msg" not in d:
        raise ValueError(f"not a rosbridge publish operation: {line[:120]!r}")
    if d["topic"] == JOINT_STATES:
        return "joint_state", JointState.from_msg(d["msg"])
    if d["topic"] == INFO:
        return "info", json.loads(d["msg"]["data"])
    return d["topic"], d["msg"]


# ------------------------------------------------------------------ recordings (.jsonl)

@dataclass
class Recording:
    path: Path
    infos: list[dict]
    states: list[JointState]

    @property
    def info(self) -> dict:
        return self.infos[0] if self.infos else {}


def read_recording(path) -> Recording:
    path = Path(path)
    infos, states = [], []
    with path.open(encoding="utf-8") as fh:
        for i, line in enumerate(fh, 1):
            if not line.strip():
                continue
            try:
                kind, obj = decode(line)
            except (ValueError, KeyError) as e:
                raise ValueError(f"{path}:{i}: {e}") from None
            if kind == "info":
                infos.append(obj)
            elif kind == "joint_state":
                states.append(obj)
    if not states:
        raise ValueError(f"{path}: no {JOINT_STATES} messages")
    return Recording(path, infos, states)


class Trajectory:
    """Joint positions over time from a sequence of JointState, linearly interpolated.

    t = 0 at the first message. Messages are reordered to `names` (default: the first message's order);
    every message must carry every name.
    """

    def __init__(self, states: list[JointState], names: list[str] | None = None):
        states = sorted(states, key=lambda s: s.stamp)
        self.names = list(names or states[0].name)
        t0 = states[0].stamp
        self.t, self.q = [], []
        for s in states:
            p = s.positions()
            missing = [n for n in self.names if n not in p]
            if missing:
                raise ValueError(f"message at t={s.stamp - t0:.3f} s lacks joints {missing}")
            if self.t and s.stamp - t0 <= self.t[-1]:
                continue                                    # duplicate stamp: keep the first
            self.t.append(s.stamp - t0)
            self.q.append([p[n] for n in self.names])

    @property
    def duration(self) -> float:
        return self.t[-1]

    def sample(self, t: float) -> dict[str, float]:
        if t <= 0 or len(self.t) == 1:
            return dict(zip(self.names, self.q[0]))
        if t >= self.t[-1]:
            return dict(zip(self.names, self.q[-1]))
        i = bisect.bisect_right(self.t, t)
        t0, t1 = self.t[i - 1], self.t[i]
        a = (t - t0) / (t1 - t0)
        return {n: q0 + a * (q1 - q0) for n, q0, q1 in zip(self.names, self.q[i - 1], self.q[i])}

    def resample(self, fps: float, speed: float = 1.0, max_seconds: float | None = None) -> list[dict]:
        """Frames at `fps` of playback time; `speed` > 1 plays faster. Capped at max_seconds of playback."""
        span = self.duration / speed
        if max_seconds is not None:
            span = min(span, max_seconds)
        n = int(math.floor(span * fps + 1e-9)) + 1
        return [self.sample(k / fps * speed) for k in range(n)]
