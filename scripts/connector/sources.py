"""Joint-state sources for the bridge: a Mecademic robot's RT data, or a recording played back.

Both yield ("info", dict) and ("joint_state", JointState) events (see jointstate.py).

MecademicRtSource is READ-ONLY: it connects in mecademicpy monitor mode (monitoring port only, no command
connection), so it never moves the robot, never changes its configuration, and can run while MecaPortal or
your program holds the control connection. Put the robot in simulation mode (ActivateSim) from the
controlling app; the connector reports the mode in /connector/info but does not set it.

Which RT field feeds `position` (--field):
  target  rt_target_joint_pos. Sent every monitoring cycle by default.
  actual  rt_joint_pos (encoder). Optional RT data: only present when the controlling app enabled it with
          SetRealTimeMonitoring('JointPos'); a monitor connection cannot send that command.
  auto    actual when the robot sends it, else target (default).
In simulation mode there are no encoders to read, so `target` is the simulated motion.
Velocities come from the matching *_joint_vel field when the robot sends it, else `velocity` is empty.

Timestamps: the robot stamps RT data in microseconds since its boot. The first sample is anchored to host
wall time, and later stamps follow the robot clock, so message spacing has no network jitter.

Verified against mecademicpy (github.com/Mecademic/mecademicpy, main): Connect(monitor_mode=...),
RobotCallbacks.on_end_of_cycle (once per monitoring interval, coherent data), RegisterCallbacks(callbacks,
run_callbacks_in_separate_thread) before Connect, GetRobotRtData() fields rt_[target_]joint_pos/vel as
TimestampedData(timestamp us, data, enabled), RobotStatus.simulation_mode (enum MxRobotSimulationMode),
RobotInfo(model, revision, serial, version, num_joints). Not yet run against a physical robot.
"""

from __future__ import annotations

import importlib
import queue
import time
from pathlib import Path
from types import SimpleNamespace

from jointstate import JointState, decode
from robot_model import JointMap

FIELDS = ("auto", "target", "actual")


def _sim_mode(status) -> tuple[str, bool | None]:
    v = getattr(status, "simulation_mode", None)
    if v is None:
        return "unknown", None
    if isinstance(v, bool):
        return ("enabled" if v else "disabled"), v
    name = getattr(v, "name", str(v))
    return name, not name.upper().endswith("DISABLED")


class MecademicRtSource:
    def __init__(self, address: str, field: str = "auto", stall_timeout_s: float = 5.0, api=None):
        """api: object with Robot and RobotCallbacks (tests pass a fake); default: mecademicpy."""
        if field not in FIELDS:
            raise ValueError(f"field must be one of {FIELDS}")
        self.address, self.field, self.stall_timeout_s = address, field, stall_timeout_s
        self._api = api
        self._q: queue.Queue = queue.Queue(maxsize=10_000)
        self._map: JointMap | None = None
        self._last_ts = None
        self._clock = None                      # (host epoch s, robot us) at the first sample
        self._sim = None
        self._error: BaseException | None = None
        self.robot = None
        self.robot_info: dict = {}
        self.dropped = 0

    # -------------------------------------------------------------- connection

    def open(self) -> dict:
        """Connect (monitor mode) and return the robot description. Samples flow only after start()."""
        api = self._api
        if api is None:
            try:
                robot_mod = importlib.import_module("mecademicpy.robot")
                classes = importlib.import_module("mecademicpy.robot_classes")
            except ImportError:
                raise SystemExit("mecademicpy not installed: pip install mecademicpy==3.0.3") from None
            api = SimpleNamespace(Robot=robot_mod.Robot, RobotCallbacks=classes.RobotCallbacks)
        self.robot = api.Robot()
        cb = api.RobotCallbacks()
        cb.on_end_of_cycle = self._on_cycle
        self.robot.RegisterCallbacks(cb, run_callbacks_in_separate_thread=True)   # must precede Connect
        self.robot.Connect(address=self.address, monitor_mode=True, disconnect_on_exception=False)
        info = self.robot.GetRobotInfo()
        self.robot_info = {"model": str(info.model), "revision": info.revision, "serial": str(info.serial),
                           "firmware": str(info.version), "num_joints": getattr(info, "num_joints", None),
                           "address": self.address}
        return self.robot_info

    def start(self, joint_map: JointMap):
        self._map = joint_map

    def close(self):
        if self.robot is not None:
            try:
                self.robot.Disconnect()
            finally:
                self.robot = None

    # -------------------------------------------------------------- callback thread

    def _pick(self, rt):
        actual = rt.rt_joint_pos
        use_actual = self.field == "actual" or (self.field == "auto" and getattr(actual, "enabled", False))
        if use_actual:
            return "rt_joint_pos", actual, rt.rt_joint_vel
        return "rt_target_joint_pos", rt.rt_target_joint_pos, rt.rt_target_joint_vel

    def _on_cycle(self):
        if self._map is None:
            return
        try:
            rt = self.robot.GetRobotRtData()
            src, pos, vel = self._pick(rt)
            if self.field == "actual" and not getattr(pos, "enabled", False):
                raise RuntimeError("--field actual: the robot does not send rt_joint_pos. Enable it from the "
                                   "controlling app with SetRealTimeMonitoring('JointPos'), or use --field auto")
            ts = int(pos.timestamp)
            if ts == self._last_ts:
                return
            self._last_ts = ts
            if self._clock is None:
                self._clock = (time.time(), ts)
            stamp = self._clock[0] + (ts - self._clock[1]) * 1e-6
            n = len(self._map.names)
            velocity = self._map.to_si(vel.data)[:n] if getattr(vel, "enabled", False) and len(vel.data) >= n else []
            js = JointState(stamp, list(self._map.names), self._map.to_si(pos.data)[:n], velocity)
            mode, _ = _sim_mode(self.robot.GetStatusRobot())
            if (src, mode) != self._sim:
                self._sim = (src, mode)
                self._put(("info", self._info(src, mode)))
            self._put(("joint_state", js))
        except BaseException as e:              # surfaced in the consumer thread
            self._error = e

    def _info(self, src, mode):
        return {"source": "mecademic_rt", "robot": self.robot_info, "asset": self._map.asset,
                "position_field": src, "simulation_mode": mode,
                "units": "rad (revolute), m (prismatic)", "joints": list(self._map.names)}

    def _put(self, ev):
        try:
            self._q.put_nowait(ev)
        except queue.Full:
            self.dropped += 1

    # -------------------------------------------------------------- consumer

    def __iter__(self):
        last = time.monotonic()
        while True:
            if self._error is not None:
                raise self._error
            try:
                ev = self._q.get(timeout=0.2)
            except queue.Empty:
                if time.monotonic() - last > self.stall_timeout_s:
                    raise TimeoutError(f"no RT data from {self.address} for {self.stall_timeout_s:g} s")
                continue
            last = time.monotonic()
            yield ev


class ReplaySource:
    """Play a recording back (for testing the TCP/ROS 2 paths without a robot).

    Stamps are shifted to the current time; spacing is kept (divided by `speed`). realtime=False emits as
    fast as possible.
    """

    def __init__(self, path: Path, realtime: bool = True, speed: float = 1.0, loop: bool = False):
        self.path, self.realtime, self.speed, self.loop = Path(path), realtime, speed, loop
        self.robot_info: dict = {}

    def open(self) -> dict:
        with self.path.open(encoding="utf-8") as fh:
            for line in fh:
                if line.strip():
                    kind, obj = decode(line)
                    if kind == "info":
                        self.robot_info = dict(obj.get("robot", {}))
                        break
        return self.robot_info

    def start(self, joint_map: JointMap):
        pass                                    # recordings are already in asset joints and SI units

    def close(self):
        pass

    def __iter__(self):
        while True:
            t_host0 = time.time()
            t_rec0 = None
            with self.path.open(encoding="utf-8") as fh:
                for line in fh:
                    if not line.strip():
                        continue
                    kind, obj = decode(line)
                    if kind == "info":
                        yield "info", obj | {"source": "replay", "replay_of": self.path.name}
                    elif kind == "joint_state":
                        t_rec0 = obj.stamp if t_rec0 is None else t_rec0
                        due = t_host0 + (obj.stamp - t_rec0) / self.speed
                        if self.realtime:
                            time.sleep(max(0.0, due - time.time()))
                        obj.stamp = due
                        yield "joint_state", obj
            if not self.loop:
                return
