"""Hardware-free tests for the robot -> simulator connector (fake mecademicpy, local TCP, pxr-only follower).

  python -m pytest -q scripts/connector/tests
"""

import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "scripts/connector"), str(REPO / "scripts/gpu"), str(REPO / "scripts/checks")]

from bridge import Bridge, main as bridge_main  # noqa: E402
from jointstate import (INFO, JOINT_STATES, JointState, Trajectory, decode, encode_info,  # noqa: E402
                        encode_joint_state, read_recording)
from receiver import TcpReceiver, wait_first  # noqa: E402
from robot_model import JointMap  # noqa: E402
from sinks import JsonlSink, TcpServerSink  # noqa: E402
from sources import MecademicRtSource, ReplaySource  # noqa: E402

MECA = [f"joint_{i}" for i in range(1, 7)]


# ------------------------------------------------------------------ message format

def test_joint_state_is_rosbridge_framed_ros_joint_state():
    js = JointState(1764500000.25, MECA, [0.1] * 6, [0.0] * 6)
    d = json.loads(encode_joint_state(js))
    assert d["op"] == "publish" and d["topic"] == JOINT_STATES
    assert d["msg"]["header"] == {"stamp": {"sec": 1764500000, "nanosec": 250000000}, "frame_id": ""}
    assert set(d["msg"]) == {"header", "name", "position", "velocity", "effort"}     # sensor_msgs/JointState
    kind, back = decode(encode_joint_state(js))
    assert kind == "joint_state" and back == js


def test_info_roundtrip_and_bad_lines():
    kind, info = decode(encode_info({"asset": "meca500"}))
    assert kind == "info" and info["asset"] == "meca500" and info["schema"].startswith("mecademic_isaac_sim/")
    assert json.loads(encode_info({}))["topic"] == INFO
    with pytest.raises(ValueError):
        decode('{"op": "subscribe", "topic": "/joint_states"}')
    with pytest.raises(ValueError):
        JointState(0.0, MECA, [0.0] * 5)
    with pytest.raises(ValueError):
        JointState(0.0, ["a"], [math.nan])


def test_trajectory_interpolates_and_resamples():
    states = [JointState(100.0 + t, ["b", "a"], [10 * t, t]) for t in (0.0, 1.0, 2.0)]
    tr = Trajectory(states[::-1] + [states[1]], names=["a", "b"])     # unsorted + duplicate stamp
    assert tr.t == [0.0, 1.0, 2.0] and tr.duration == 2.0
    assert tr.sample(0.5) == pytest.approx({"a": 0.5, "b": 5.0})
    assert tr.sample(-1) == {"a": 0.0, "b": 0.0} and tr.sample(9) == {"a": 2.0, "b": 20.0}
    frames = tr.resample(fps=4)
    assert len(frames) == 9 and frames[-1]["a"] == pytest.approx(2.0)
    assert len(tr.resample(fps=4, speed=2.0)) == 5
    assert len(tr.resample(fps=4, max_seconds=1.0)) == 5
    with pytest.raises(ValueError, match="lacks joints"):
        Trajectory(states + [JointState(103.0, ["a"], [0.0])], names=["a", "b"])


# ------------------------------------------------------------------ robot model

def test_joint_maps_from_specs():
    m = JointMap.from_spec("meca500")
    assert m.names == MECA and not m.prismatic and m.robot == "Meca500"
    assert m.to_si([90, 0, 0, 0, 0, -180]) == pytest.approx([math.pi / 2, 0, 0, 0, 0, -math.pi])
    s = JointMap.from_spec("mcs500")
    assert s.names == MECA[:4] and s.prismatic == {"joint_3"}
    assert s.to_si([90, 0, -50, 0]) == pytest.approx([math.pi / 2, 0, -0.05, 0])     # mm -> m
    assert s.limits["joint_3"] == pytest.approx((-0.102, 0.0))
    assert s.outside_limits([0, 0, 0.01, 0]) == ["joint_3"]


def test_robot_model_matching():
    assert JointMap.for_robot_model("MCS500").asset == "mcs500"
    assert JointMap.for_robot_model("meca-500").asset == "meca500"
    with pytest.raises(ValueError):
        JointMap.for_robot_model("Mca1000")
    m = JointMap.from_spec("meca500")
    assert m.check_robot("Meca500", 6) == []
    assert len(m.check_robot("MCS500", 4)) == 2


# ------------------------------------------------------------------ fake mecademicpy

def td(ts, data, enabled=True):
    return SimpleNamespace(timestamp=ts, data=list(data), enabled=enabled)


class FakeRobot:
    """Calls on_end_of_cycle from its own thread, like mecademicpy with run_callbacks_in_separate_thread."""
    cycles: list = []                          # list of RobotRtData-like objects, one per cycle
    sim = SimpleNamespace(name="MX_SIM_MODE_REAL_TIME")

    def __init__(self):
        self.connect_kwargs = None
        self._i = 0
        self._stop = threading.Event()
        self.go = threading.Event()            # set by the test once the source is started

    def RegisterCallbacks(self, callbacks, run_callbacks_in_separate_thread):
        assert run_callbacks_in_separate_thread and self.connect_kwargs is None   # before Connect
        self.cb = callbacks

    def Connect(self, **kw):
        self.connect_kwargs = kw
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        self.go.wait(10)
        while not self._stop.is_set():
            if self._i < len(self.cycles) and self.cb.on_end_of_cycle:
                self.cb.on_end_of_cycle()
                self._i += 1
            time.sleep(0.002)

    def GetRobotRtData(self):
        return self.cycles[min(self._i, len(self.cycles) - 1)]

    def GetStatusRobot(self):
        return SimpleNamespace(simulation_mode=self.sim)

    def GetRobotInfo(self):
        return SimpleNamespace(model="Meca500", revision=4, serial="m500-0001", version="11.1.0", num_joints=6)

    def Disconnect(self):
        self._stop.set()


def fake_api(cycles):
    FakeRobot.cycles = cycles
    return SimpleNamespace(Robot=FakeRobot, RobotCallbacks=lambda: SimpleNamespace(on_end_of_cycle=None))


def rt(ts, target, actual=None, vel=None):
    return SimpleNamespace(rt_target_joint_pos=td(ts, target), rt_joint_pos=td(ts, actual or [0] * 6, actual is not None),
                           rt_target_joint_vel=td(ts, vel or [0] * 6, vel is not None),
                           rt_joint_vel=td(ts, [0] * 6, False))


def started(src, asset="meca500"):
    info = src.open()
    src.start(JointMap.from_spec(asset))
    src.robot.go.set()
    return info


def collect(src, n):
    out = []
    for ev in src:
        out.append(ev)
        if sum(k == "joint_state" for k, _ in out) >= n:
            return out


def test_rt_source_is_monitor_only_and_converts():
    cycles = [rt(1_000_000, [10, 20, 30, 40, 50, 60], vel=[90] * 6), rt(1_000_000, [10] * 6),   # same stamp: dropped
              rt(1_015_000, [11, 20, 30, 40, 50, 60])]
    src = MecademicRtSource("10.0.0.1", api=fake_api(cycles))
    info = started(src)
    assert src.robot.connect_kwargs["monitor_mode"] is True                 # never a control connection
    assert info["model"] == "Meca500" and info["serial"] == "m500-0001"
    evs = collect(src, 2)
    src.close()
    kinds = [k for k, _ in evs]
    assert kinds == ["info", "joint_state", "joint_state"]
    assert evs[0][1]["position_field"] == "rt_target_joint_pos"
    assert evs[0][1]["simulation_mode"] == "MX_SIM_MODE_REAL_TIME"
    a, b = evs[1][1], evs[2][1]
    assert a.position == pytest.approx([math.radians(v) for v in (10, 20, 30, 40, 50, 60)])
    assert a.velocity == pytest.approx([math.radians(90)] * 6)
    assert b.velocity == []                                                  # not sent this cycle
    assert b.stamp - a.stamp == pytest.approx(0.015, abs=1e-6)                        # robot clock, not arrival time


def test_rt_source_auto_prefers_encoder_positions():
    src = MecademicRtSource("x", api=fake_api([rt(5, [1] * 6, actual=[2] * 6)]))
    started(src)
    evs = collect(src, 1)
    src.close()
    assert evs[0][1]["position_field"] == "rt_joint_pos"
    assert evs[1][1].position == pytest.approx([math.radians(2)] * 6)


def test_rt_source_actual_without_encoder_data_fails():
    src = MecademicRtSource("x", field="actual", api=fake_api([rt(5, [1] * 6)]))
    started(src)
    with pytest.raises(RuntimeError, match="SetRealTimeMonitoring"):
        collect(src, 1)
    src.close()


def test_rt_source_stall_times_out():
    src = MecademicRtSource("x", stall_timeout_s=0.3, api=fake_api([]))
    started(src)
    with pytest.raises(TimeoutError):
        collect(src, 1)
    src.close()


# ------------------------------------------------------------------ bridge end to end

def test_bridge_records_and_streams(tmp_path):
    cycles = [rt(1_000_000 + 10_000 * k, [k, 0, 0, 0, 0, 0]) for k in range(50)]
    src = MecademicRtSource("x", api=fake_api(cycles))
    started(src)
    rec = JsonlSink(tmp_path / "rec.jsonl")
    tcp = TcpServerSink("127.0.0.1", 0)
    rx = TcpReceiver(*tcp.address, retry_s=0.05)
    t0 = time.monotonic()
    while tcp.n_clients == 0 and time.monotonic() - t0 < 5:
        time.sleep(0.01)
    jm = JointMap.from_spec("meca500")
    try:
        events = collect(src, 50)      # the RT source never ends: take the 50 fake cycles, then bridge them
        sent = Bridge(_ListSource(events), jm, [rec, tcp], max_rate_hz=50, log=lambda m: None).run(status_every_s=0)
        js = wait_first(rx, 5)
        t0 = time.monotonic()
        while rx.latest()[0].position[0] < math.radians(49) - 1e-9 and time.monotonic() - t0 < 5:
            time.sleep(0.01)
    finally:
        rec.close()
        tcp.close()
        rx.close()
        src.close()
    assert sent == 25                                         # 100 Hz robot stream capped at 50 Hz
    assert rx.info["asset"] == "meca500"
    assert rx.latest()[0].position[0] == pytest.approx(math.radians(48))
    r = read_recording(tmp_path / "rec.jsonl")
    assert r.info["robot"]["serial"] == "m500-0001" and len(r.states) == 25
    assert r.states[1].stamp - r.states[0].stamp == pytest.approx(0.02, abs=1e-6)
    assert js.name == MECA


class _ListSource:
    def __init__(self, events):
        self.events = events

    def start(self, joint_map):
        pass

    def __iter__(self):
        return iter(self.events)


def write_recording(path, seconds=1.0, hz=100, names=MECA, amp_deg=20.0):
    with path.open("w", encoding="utf-8") as fh:
        fh.write(encode_info({"source": "test", "asset": "meca500", "robot": {"model": "Meca500", "serial": "t"},
                              "simulation_mode": "MX_SIM_MODE_REAL_TIME"}) + "\n")
        for k in range(int(seconds * hz) + 1):
            t = k / hz
            q = [math.radians(amp_deg) * math.sin(2 * math.pi * t / seconds + i) for i in range(len(names))]
            fh.write(encode_joint_state(JointState(1764500000 + t, list(names), q)) + "\n")
    return path


def test_cli_replay_to_record(tmp_path):
    src = write_recording(tmp_path / "in.jsonl", seconds=0.3)
    out = tmp_path / "out.jsonl"
    assert bridge_main(["--asset", "meca500", "--replay", str(src), "--record", str(out)]) == 0
    a, b = read_recording(src), read_recording(out)
    assert b.info["source"] == "replay" and len(b.states) == len(a.states)
    assert [s.position for s in b.states] == [s.position for s in a.states]
    with pytest.raises(FileExistsError):                                  # never overwrites a recording
        bridge_main(["--asset", "meca500", "--replay", str(src), "--record", str(out)])


def test_replay_source_paces_in_real_time(tmp_path):
    src = ReplaySource(write_recording(tmp_path / "r.jsonl", seconds=0.4))
    src.open()
    t0 = time.monotonic()
    evs = list(src)
    assert time.monotonic() - t0 >= 0.35
    assert evs[0][0] == "info" and evs[0][1]["replay_of"] == "r.jsonl"


# ------------------------------------------------------------------ simulator side (pxr only)

def test_follow_poses_the_asset_from_the_stream():
    from fk import UsdChain
    from follow_stream import follow
    from pxr import Usd
    from scene import disable_physics, setup_stage

    stage = Usd.Stage.CreateInMemory()
    setup_stage(stage, str(REPO / "usd/meca500/meca500.usda").replace("\\", "/"))
    chain = UsdChain(None, "flange", stage=stage)
    disable_physics(stage)
    q = [0.3, -0.2, 0.4, 0.5, -0.6, 0.7]
    rx = SimpleNamespace(latest=lambda: (JointState(time.time(), MECA, q), 1), error=None)
    stats = follow(stage, chain, rx, step=lambda: time.sleep(0.01), seconds=0.1, log=lambda m: None)
    assert stats["applied"] == 1                                           # same seq: posed once
    from pxr import UsdGeom
    from fk import gf_to_np
    W = chain.body_poses(dict(zip(MECA, q)))
    cache = UsdGeom.XformCache()
    for path, M in W.items():
        A = gf_to_np(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)))
        assert np.allclose(A, M, atol=1e-9), path


def test_follow_stream_dry_run_over_tcp(tmp_path):
    """bridge.py --replay --tcp  ->  follow_stream.py --dry-run, as two processes."""
    rec = write_recording(tmp_path / "r.jsonl", seconds=1.0)
    bridge = subprocess.Popen([sys.executable, str(REPO / "scripts/connector/bridge.py"), "--asset", "meca500",
                               "--replay", str(rec), "--loop", "--tcp", "127.0.0.1:0"],
                              stdout=subprocess.PIPE, text=True)
    try:
        port = None
        for line in bridge.stdout:
            if line.startswith("TCP stream on"):
                port = int(line.split(":")[-1])
                break
        assert port
        r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/follow_stream.py"), "--dry-run",
                            "--usd", "usd/meca500/meca500.usda", "--source", f"tcp://127.0.0.1:{port}",
                            "--seconds", "2.5"], capture_output=True, text=True, timeout=120)
    finally:
        bridge.terminate()
        bridge.wait(10)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "flange [" in r.stdout and "last pose (deg / mm)" in r.stdout


# ------------------------------------------------------------------ GPU job task (dry run)

def test_replay_task_in_job_dry_run(tmp_path):
    import jobfile
    rec = write_recording(tmp_path / "r.jsonl", seconds=1.0)
    job = jobfile.load(REPO / "jobs/session_01.yaml")
    job["tasks"] = [{"id": "replay", "kind": "replay_joint_states", "timeout_s": 300,
                     "params": {"recording": str(rec), "fps": 10}}]
    assert jobfile.validate(job) == []
    bad = json.loads(json.dumps(job))
    bad["tasks"][0]["params"]["recording"] = "data/nope.jsonl"
    assert any("recording not found" in e for e in jobfile.validate(bad))
    jf = tmp_path / "job.yaml"
    jf.write_text(yaml.safe_dump(job), encoding="utf-8")
    out = tmp_path / "out"
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(jf), "--dry-run",
                        "--out", str(out)], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    row = json.loads((out / "run.json").read_text())["tasks"][0]
    assert row["status"] == "DRY" and row["metrics"]["frames"] == 11 and row["metrics"]["samples"] == 101
    path = (out / "tasks/replay/flange_path.csv").read_text().splitlines()
    assert path[0].startswith("t_s,joint_1_deg") and len(path) == 12


def test_replay_task_rejects_out_of_limit_recording(tmp_path):
    import jobfile
    rec = write_recording(tmp_path / "r.jsonl", seconds=1.0, amp_deg=400.0)
    job = jobfile.load(REPO / "jobs/session_01.yaml")
    job["tasks"] = [{"id": "replay", "kind": "replay_joint_states", "timeout_s": 300,
                     "params": {"recording": str(rec), "fps": 5}}]
    jf = tmp_path / "job.yaml"
    jf.write_text(yaml.safe_dump(job), encoding="utf-8")
    r = subprocess.run([sys.executable, str(REPO / "scripts/gpu/run_job.py"), "--job", str(jf), "--dry-run",
                        "--out", str(tmp_path / "out")], capture_output=True, text=True, timeout=300)
    assert r.returncode == 1
    row = json.loads((tmp_path / "out/run.json").read_text())["tasks"][0]
    assert row["status"] == "FAIL" and "outside the asset limits" in row["summary"]
