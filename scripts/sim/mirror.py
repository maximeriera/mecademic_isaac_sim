"""MuJoCo mirror of a Mecademic robot, on CPU: live from the connector, or replayed from a recording.

The robot controller runs the motion (a desk robot in simulation mode runs the cell's programs without
moving); this shows it in a cell scene and reports links touching, or coming closer than a clearance to,
the cell geometry.

  # live: robot -> bridge (read-only monitoring link) -> TCP -> mirror
  python scripts/connector/bridge.py --ip 192.168.0.100 --tcp 7701 --record   # -> data/meca500/rt/*.jsonl
  python scripts/sim/mirror.py --asset meca500 --source tcp://127.0.0.1:7701 --scene scripts/sim/scenes/example_cell.xml

  # replay a recording in the viewer (asset read from the recording's info message)
  python scripts/sim/mirror.py --replay data/meca500/rt/<run>.jsonl --scene ... --speed 2 --loop

  # check every frame of a recording, no viewer: exit 1 on a contact or a joint outside its limits
  python scripts/sim/mirror.py --replay data/meca500/rt/<run>.jsonl --scene ... --check --clearance-mm 5 --report out.json

--headless runs the live/replay loop without a window (status lines only). Kinematic only, see mj_scene.py.
Viewer: keys 0-5 toggle geom groups (0 robot collision hulls, 1 robot visual, 2 cell), contact points shown.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "connector")]

from mj_scene import RobotSim, load_scene  # noqa: E402

FPS = 60.0


class Mirror:
    """Applies joint frames to the sim and tracks contact episodes and limit violations."""

    def __init__(self, sim: RobotSim, log=print):
        self.sim, self.log = sim, log
        self.frames = 0
        self.t_last = 0.0
        self.active: dict[tuple[str, str], dict] = {}       # pair -> open episode
        self.episodes: list[dict] = []
        self.limit_hits: dict[str, dict] = {}
        self.missing_warned = False

    def apply(self, q: dict[str, float], t: float) -> bool:
        """Pose the robot at stream time t (s). Returns False (frame skipped) if joints are missing."""
        missing = [n for n in self.sim.joint_names if n not in q]
        if missing:
            if not self.missing_warned:
                self.log(f"WARNING: stream lacks joints {missing} (asset joints {self.sim.joint_names}); "
                         "frames skipped")
                self.missing_warned = True
            return False
        q = {n: q[n] for n in self.sim.joint_names}
        self.sim.set_q(q)
        self.frames += 1
        self.t_last = t
        for n in self.sim.outside_limits(q):
            lo, hi = self.sim.limits[n]
            hit = self.limit_hits.setdefault(n, {"joint": n, "first_t": t, "frames": 0, "worst": q[n],
                                                 "limits": [lo, hi]})
            hit["frames"] += 1
            if abs(q[n] - (lo + hi) / 2) > abs(hit["worst"] - (lo + hi) / 2):
                hit["worst"] = q[n]
            if hit["frames"] == 1:
                self.log(f"t={t:7.3f} s  LIMIT {n} = {q[n]:.4f} outside [{lo:.4f}, {hi:.4f}]")
        seen = set()
        for c in self.sim.contacts():
            seen.add(c.pair)
            ep = self.active.get(c.pair)
            if ep is None:
                ep = self.active[c.pair] = {"robot_link": c.robot_body, "cell_geom": c.cell_geom,
                                            "start_t": t, "end_t": None, "min_dist_mm": c.dist_mm}
                kind = "CONTACT" if c.dist_mm < 0 else "NEAR"
                self.log(f"t={t:7.3f} s  {kind} {c.robot_body} / {c.cell_geom}: {c.dist_mm:+.1f} mm")
            ep["min_dist_mm"] = min(ep["min_dist_mm"], c.dist_mm)
        for pair in [p for p in self.active if p not in seen]:
            self._close(pair, t)
        return True

    def _close(self, pair, t):
        ep = self.active.pop(pair)
        ep["end_t"] = t
        self.episodes.append(ep)
        self.log(f"t={t:7.3f} s  clear {ep['robot_link']} / {ep['cell_geom']} "
                 f"(min {ep['min_dist_mm']:+.1f} mm over {t - ep['start_t']:.3f} s)")

    def finish(self) -> dict:
        for pair in list(self.active):
            self._close(pair, self.t_last)
        eps = sorted(self.episodes, key=lambda e: e["start_t"])
        return {"asset": self.sim.asset, "frames": self.frames, "duration_s": self.t_last,
                "clearance_mm": self.sim.clearance_mm,
                "collisions": [e for e in eps if e["min_dist_mm"] < 0],
                "near_misses": [e for e in eps if e["min_dist_mm"] >= 0],
                "limit_violations": list(self.limit_hits.values())}


# ------------------------------------------------------------------ frame sources

class LiveFrames:
    """Latest joint state from the connector (TCP / ROS 2); one frame per new message."""

    def __init__(self, rx):
        self.rx, self.seq, self.t0 = rx, 0, None
        self.done = False

    def next(self):
        js, seq = self.rx.latest()
        if js is None or seq == self.seq:
            return None
        self.seq = seq
        if self.t0 is None:
            self.t0 = js.stamp
        return js.positions(), js.stamp - self.t0

    def status(self) -> str:
        js, _ = self.rx.latest()
        if js is None:
            return f"waiting for the stream ({getattr(self.rx, 'error', None) or 'no data'})"
        return f"message age {(time.time() - js.stamp) * 1e3:.0f} ms"

    def close(self):
        self.rx.close()


class ReplayFrames:
    """A recording played against the wall clock (x speed), optionally looped."""

    def __init__(self, traj, speed: float = 1.0, loop: bool = False, clock=time.monotonic):
        self.traj, self.speed, self.loop, self.clock = traj, speed, loop, clock
        self.t_start = None
        self.done = False

    def next(self):
        now = self.clock()
        if self.t_start is None:
            self.t_start = now
        t = (now - self.t_start) * self.speed
        if t > self.traj.duration:
            if self.loop:
                self.t_start, t = now, 0.0
            else:
                self.done = True
                t = self.traj.duration
        return self.traj.sample(t), t

    def status(self) -> str:
        return f"replay x{self.speed:g}"

    def close(self):
        pass


def run(mirror: Mirror, frames, step, seconds: float = 0.0, log=print, status_every_s: float = 1.0) -> None:
    """Pull frames until the source ends, `seconds` elapse, or step() returns False."""
    t0 = t_status = time.monotonic()
    n_status = 0
    while True:
        f = frames.next()
        if f is not None:
            mirror.apply(*f)
        if step() is False or frames.done or (seconds and time.monotonic() - t0 >= seconds):
            break
        now = time.monotonic()
        if status_every_s and now - t_status >= status_every_s:
            xyz = mirror.sim.flange_pose()[:3, 3] * 1e3
            log(f"{mirror.frames} frames, {(mirror.frames - n_status) / (now - t_status):.0f} Hz, flange "
                f"[{xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}] mm, {frames.status()}, "
                f"{len(mirror.active)} active contacts")
            t_status, n_status = now, mirror.frames


def check_recording(mirror: Mirror, traj) -> None:
    """Every recorded frame, as fast as possible (no interpolation, no clock)."""
    for t, q in zip(traj.t, traj.q):
        mirror.apply(dict(zip(traj.names, q)), t)


# ------------------------------------------------------------------ viewer

def viewer_step(sim: RobotSim):
    """Open MuJoCo's passive viewer; returns (step, close). step() syncs and paces to FPS, False when closed."""
    import mujoco
    import mujoco.viewer
    v = mujoco.viewer.launch_passive(sim.model, sim.data, show_left_ui=False, show_right_ui=False)
    with v.lock():
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = 1
        v.opt.geomgroup[0] = 0                  # robot collision hulls hidden (key 0 toggles)
        v.opt.sitegroup[3] = 1                  # flange
        v.cam.lookat[:] = sim.flange_pose()[:3, 3] * 0.5
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.2, 135, -25
    last = [time.monotonic()]

    def step():
        if not v.is_running():
            return False
        v.sync()
        dt = 1 / FPS - (time.monotonic() - last[0])
        if dt > 0:
            time.sleep(dt)
        last[0] = time.monotonic()
        return True

    return step, v.close


def headless_step():
    time.sleep(1 / FPS)
    return True


# ------------------------------------------------------------------ CLI

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--source", help="live: tcp://HOST:PORT | ros2[:/topic]")
    src.add_argument("--replay", type=Path, help="connector recording (.jsonl)")
    ap.add_argument("--asset", help="asset name (sources/<asset>); default: the recording's info message")
    ap.add_argument("--scene", type=Path, help="cell scene MJCF (default: floor only)")
    ap.add_argument("--clearance-mm", type=float, default=0.0, help="also report links closer than this")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--loop", action="store_true", help="replay in a loop")
    ap.add_argument("--check", action="store_true", help="replay: every frame, no viewer; exit 1 on findings")
    ap.add_argument("--headless", action="store_true", help="no viewer window")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0 = until done/closed)")
    ap.add_argument("--report", type=Path, help="write the contact / limit report (JSON) here")
    a = ap.parse_args(argv)
    if a.check and not a.replay:
        ap.error("--check needs --replay")

    from jointstate import Trajectory, read_recording

    rec = read_recording(a.replay) if a.replay else None
    asset = a.asset or (rec.info.get("asset") if rec else None)
    if not asset:
        ap.error("--asset is required (live source, or a recording without an asset in its info message)")
    sim = load_scene(asset, a.scene, a.clearance_mm)
    log = lambda m: print(m, flush=True)  # noqa: E731
    log(f"{asset}: joints {sim.joint_names}, scene {a.scene or 'default (floor)'}, "
        f"clearance {a.clearance_mm:g} mm")
    mirror = Mirror(sim, log)

    if a.check:
        traj = Trajectory(rec.states, sim.joint_names)
        check_recording(mirror, traj)
    else:
        if rec is not None:
            frames = ReplayFrames(Trajectory(rec.states, sim.joint_names), a.speed, a.loop)
        else:
            from receiver import open_receiver
            frames = LiveFrames(open_receiver(a.source))
        step, close = (headless_step, lambda: None) if a.headless else viewer_step(sim)
        t_end = time.monotonic() + a.seconds if a.seconds else None
        try:
            run(mirror, frames, step, a.seconds, log)
            if frames.done and not a.headless:       # replay over: keep the last pose on screen
                log("replay finished; close the window to exit")
                while step() is not False and (t_end is None or time.monotonic() < t_end):
                    pass
        except KeyboardInterrupt:
            pass
        finally:
            frames.close()
            close()

    report = mirror.finish()
    report["source"] = str(a.replay or a.source)
    report["scene"] = str(a.scene) if a.scene else None
    log(f"{report['frames']} frames over {report['duration_s']:.2f} s: {len(report['collisions'])} collisions, "
        f"{len(report['near_misses'])} near misses, {len(report['limit_violations'])} joints outside limits")
    if a.report:
        a.report.parent.mkdir(parents=True, exist_ok=True)
        a.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
        log(f"report: {a.report}")
    if a.check and (report["collisions"] or report["limit_violations"]):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
