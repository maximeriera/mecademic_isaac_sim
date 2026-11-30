"""Live mirror in Isaac Sim: pose the asset from the connector's joint-state stream, frame by frame.

  # on the GPU host, inside the Isaac Sim container (repo at /work), interactive session:
  /isaac-sim/python.sh scripts/gpu/follow_stream.py --usd usd/meca500/meca500.usda --source tcp://127.0.0.1:7701 --livestream
  # on the workstation, with the robot (in simulation mode) reachable:
  python scripts/connector/bridge.py --ip 192.168.0.100 --tcp 7701
  ssh -R 7701:127.0.0.1:7701 <gpu host>      # the container must use host networking to see the port

  # CPU check of the same loop (pxr only, no Isaac Sim): prints the flange pose it computes
  python scripts/gpu/follow_stream.py --dry-run --usd usd/meca500/meca500.usda --source tcp://127.0.0.1:7701 --seconds 10

--source ros2[:/topic] subscribes to sensor_msgs/JointState instead (rclpy inside Isaac Sim).

The robot is posed KINEMATICALLY (body transforms authored from the FK of the received joints, physics
disabled): the robot controller is the source of truth and the sim mirrors it. Driving the articulation
(position targets through PhysX drives, or Isaac Sim's ROS2 Subscribe Joint State -> Articulation Controller
graph) needs tuned drives and masses first (GPU session 2; MISSING M4/M5).
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "checks"), str(HERE.parent / "connector")]


def follow(stage, chain, rx, step, seconds: float = 0.0, log=print, status_every_s: float = 1.0) -> dict:
    """Poll rx once per step(); pose the robot on every new message. Returns run statistics."""
    from scene import pose_robot
    names = [j[0] for j in chain.movable]
    last_seq, applied, missing_warned = 0, 0, False
    t0 = t_status = time.monotonic()
    n_status, last_q, last_js = 0, None, None
    while not seconds or time.monotonic() - t0 < seconds:
        js, seq = rx.latest()
        if js is not None and seq != last_seq:
            last_seq = seq
            p = js.positions()
            missing = [n for n in names if n not in p]
            if missing:
                if not missing_warned:
                    log(f"WARNING: stream lacks joints {missing} (asset joints {names}); frames skipped")
                    missing_warned = True
            else:
                last_q, last_js = {n: p[n] for n in names}, js
                pose_robot(stage, chain, last_q)
                applied += 1
        step()
        now = time.monotonic()
        if status_every_s and now - t_status >= status_every_s:
            msg = f"{applied} poses, {(applied - n_status) / (now - t_status):.0f} Hz"
            if last_q is not None:
                xyz = chain.frame_pose(last_q)[:3, 3] * 1e3
                msg += (f", flange [{xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}] mm, message age "
                        f"{(time.time() - last_js.stamp) * 1e3:.0f} ms")
            elif getattr(rx, "error", None):
                msg += f", waiting for the stream ({rx.error})"
            log(msg)
            t_status, n_status = now, applied
    return {"applied": applied, "last_q": last_q, "seconds": time.monotonic() - t0}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--usd", required=True, help="asset entry USD (repo-relative or absolute)")
    ap.add_argument("--frame", default="flange", help="frame printed in the status line")
    ap.add_argument("--source", default="tcp://127.0.0.1:7701", help="tcp://HOST:PORT | ros2[:/topic]")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0 = until Ctrl+C)")
    ap.add_argument("--dry-run", action="store_true", help="pxr only, no Isaac Sim (CPU)")
    ap.add_argument("--gui", action="store_true", help="Isaac Sim with a window (default headless)")
    ap.add_argument("--livestream", action="store_true", help="enable WebRTC livestreaming (headless host)")
    a = ap.parse_args(argv)
    usd = Path(a.usd) if Path(a.usd).is_absolute() else HERE.parents[1] / a.usd
    usd = str(usd.resolve()).replace("\\", "/")

    app = None
    if not a.dry_run:
        try:
            from isaacsim import SimulationApp
        except ImportError:
            from omni.isaac.kit import SimulationApp
        app = SimulationApp({"headless": not a.gui})
        if a.livestream:
            # TODO(verify): extension name and client for Isaac Sim 6.2 livestreaming
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension("omni.kit.livestream.webrtc")

    from fk import UsdChain
    from pxr import Usd
    from receiver import open_receiver
    from scene import CAMERA, add_render_scene, disable_physics, frame_camera, sample_configs, setup_stage

    if app is None:
        stage = Usd.Stage.CreateInMemory()
    else:
        import omni.usd
        ctx = omni.usd.get_context()
        ctx.new_stage()
        app.update()
        stage = ctx.get_stage()
    setup_stage(stage, usd)
    chain = UsdChain(None, a.frame, stage=stage)
    disable_physics(stage)
    add_render_scene(stage)
    frame_camera(stage, chain, sample_configs(chain, 24, 0, 0.05), (1280, 720))
    if app is not None:
        try:                                     # TODO(verify): viewport API in Isaac Sim 6.2
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = CAMERA
        except Exception as e:
            print(f"could not set the viewport camera ({e}); pick {CAMERA} in the viewport", flush=True)
        step = app.update
    else:
        def step():
            time.sleep(1 / 60)

    rx = open_receiver(a.source)
    print(f"following {a.source} on {usd} (joints {[j[0] for j in chain.movable]})", flush=True)
    try:
        stats = follow(stage, chain, rx, step, a.seconds, log=lambda m: print(m, flush=True))
    except KeyboardInterrupt:
        stats = None
    finally:
        rx.close()
    if stats and stats["last_q"]:
        print("last pose (deg / mm): " + ", ".join(
            f"{n}={v * 1e3 if n in chain.prismatic else math.degrees(v):.3f}" for n, v in stats["last_q"].items()))
    if app is not None:
        app.close()
    return 0 if stats is None or stats["applied"] else 1


if __name__ == "__main__":
    sys.exit(main())
