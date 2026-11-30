"""Robot -> simulator connector: stream a Mecademic robot's RT joint data as standard joint states.

Source (one):
  --ip ADDRESS        a robot, read-only (mecademicpy monitor mode: never moves it, never changes settings,
                      runs alongside MecaPortal or your program). Put the robot in simulation mode from the
                      controlling app; the mode is reported in /connector/info.
  --replay FILE       a recording, played back in real time (test the stream without a robot)

Sinks (any combination, at least one):
  --record [FILE]     recording (.jsonl); default data/<asset>/rt/<UTC time>_<serial>.jsonl. Replay it in
                      Isaac Sim with the `replay_joint_states` GPU job task.
  --tcp [HOST:]PORT   TCP stream, rosbridge-framed JSON lines. scripts/gpu/follow_stream.py --source tcp://...
                      mirrors it live in Isaac Sim. Binds 127.0.0.1 unless HOST is given: reach a remote GPU
                      host with `ssh -R PORT:127.0.0.1:PORT <host>`.
  --ros2              ROS 2: sensor_msgs/JointState on /joint_states (needs a sourced ROS 2 install)

Message format and units: scripts/connector/jointstate.py (ROS 2 JointState; rad, m).

Examples:
  python scripts/connector/bridge.py --ip 192.168.0.100 --record --tcp 7701
  python scripts/connector/bridge.py --asset meca500 --replay data/meca500/rt/<file>.jsonl --tcp 7701 --loop

Needs mecademicpy==3.0.3 for --ip (robot side only, not in requirements.txt).
"""

from __future__ import annotations

import argparse
import datetime as dt
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from jointstate import JointState  # noqa: E402
from robot_model import REPO, JointMap  # noqa: E402
from sinks import JsonlSink, Ros2Sink, TcpServerSink  # noqa: E402
from sources import FIELDS, MecademicRtSource, ReplaySource  # noqa: E402


class Bridge:
    """Source -> sinks, with optional rate cap, limit monitoring and a periodic status line."""

    def __init__(self, source, joint_map: JointMap, sinks: list, max_rate_hz: float = 0.0, log=print):
        self.source, self.map, self.sinks = source, joint_map, sinks
        self.min_dt = 1.0 / max_rate_hz if max_rate_hz > 0 else 0.0
        self.log = log
        self.sent = 0
        self.outside = {}                       # joint -> samples outside the asset limits
        self.info: dict = {}

    def run(self, duration_s: float | None = None, status_every_s: float = 2.0):
        t_end = time.monotonic() + duration_s if duration_s else None
        last_stamp, t_status, n_status = None, time.monotonic(), 0
        self.source.start(self.map)
        for kind, obj in self.source:
            if kind == "info":
                self.info = obj
                for s in self.sinks:
                    s.send_info(obj)
                self.log(f"info: {obj.get('source')} {obj.get('robot', {}).get('model', '')} "
                         f"serial {obj.get('robot', {}).get('serial', '')}, position from "
                         f"{obj.get('position_field', '?')}, simulation mode {obj.get('simulation_mode', '?')}")
            elif kind == "joint_state":
                js: JointState = obj
                if last_stamp is not None and js.stamp - last_stamp < self.min_dt - 1e-6:   # epoch float resolution
                    continue
                last_stamp = js.stamp
                for n in self.map.outside_limits(js.position):
                    if n not in self.outside:
                        self.log(f"WARNING: {n} outside the {self.map.asset} asset limits "
                                 f"({js.positions()[n]:.4f}, limits {self.map.limits[n]}); check the asset/mapping")
                    self.outside[n] = self.outside.get(n, 0) + 1
                for s in self.sinks:
                    s.send(js)
                self.sent += 1
            now = time.monotonic()
            if status_every_s and now - t_status >= status_every_s:
                tcp = [s for s in self.sinks if isinstance(s, TcpServerSink)]
                self.log(f"{self.sent} msgs, {(self.sent - n_status) / (now - t_status):.0f} Hz"
                         + (f", {tcp[0].n_clients} TCP client(s)" if tcp else ""))
                t_status, n_status = now, self.sent
            if t_end and now >= t_end:
                break
        return self.sent


def parse_tcp(spec: str):
    host, _, port = spec.rpartition(":")
    return host or "127.0.0.1", int(port)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--ip", help="robot address (read-only monitor connection)")
    src.add_argument("--replay", type=Path, help="recording to play back")
    ap.add_argument("--asset", help="asset (sources/<asset>); default: from the robot model / recording")
    ap.add_argument("--field", choices=FIELDS, default="auto", help="RT field for positions (see sources.py)")
    ap.add_argument("--record", nargs="?", const="", metavar="FILE", help="write a recording")
    ap.add_argument("--tcp", metavar="[HOST:]PORT", help="serve a TCP stream")
    ap.add_argument("--ros2", action="store_true", help="publish ROS 2 /joint_states")
    ap.add_argument("--max-rate-hz", type=float, default=0.0, help="cap the output rate (0 = every RT cycle)")
    ap.add_argument("--duration", type=float, help="stop after this many seconds")
    ap.add_argument("--loop", action="store_true", help="--replay: loop forever")
    ap.add_argument("--speed", type=float, default=1.0, help="--replay: playback speed")
    a = ap.parse_args(argv)
    if a.record is None and not a.tcp and not a.ros2:
        ap.error("give at least one sink: --record, --tcp or --ros2")

    source = MecademicRtSource(a.ip, field=a.field) if a.ip else ReplaySource(a.replay, speed=a.speed, loop=a.loop)
    sinks = []
    try:
        robot = source.open()
        if a.asset:
            jm = JointMap.from_spec(a.asset)
        elif robot.get("model"):
            jm = JointMap.for_robot_model(robot["model"])
        else:
            sys.exit("cannot tell the asset from the source; pass --asset")
        if a.ip:
            err = jm.check_robot(robot["model"], robot.get("num_joints"))
            if err:
                sys.exit("refusing to stream: " + "; ".join(err))
            print(f"connected (monitor mode): {robot['model']} R{robot['revision']} serial {robot['serial']} "
                  f"fw {robot['firmware']} -> asset {jm.asset}")
        if a.record is not None:
            stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            path = Path(a.record) if a.record else REPO / "data" / jm.asset / "rt" / f"{stamp}_{robot.get('serial') or 'unknown'}.jsonl"
            sinks.append(JsonlSink(path))
            print(f"recording to {path}")
        if a.tcp:
            sink = TcpServerSink(*parse_tcp(a.tcp))
            sinks.append(sink)
            print(f"TCP stream on {sink.address[0]}:{sink.address[1]}")
        if a.ros2:
            sinks.append(Ros2Sink())
            print("ROS 2: publishing /joint_states and /connector/info")
        bridge = Bridge(source, jm, sinks, a.max_rate_hz)
        try:
            n = bridge.run(a.duration)
        except KeyboardInterrupt:
            n = bridge.sent
        print(f"stopped after {n} messages"
              + (f"; joints outside asset limits: {bridge.outside}" if bridge.outside else ""))
    finally:
        for s in sinks:
            s.close()
        source.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
