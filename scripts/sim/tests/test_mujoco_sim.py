"""Hardware-free tests for the MuJoCo mirror (scripts/sim): model vs URDF kinematics, cell contacts,
contact episodes, replay/check CLI, live TCP stream.

  python -m pytest -q scripts/sim/tests

Needs the generated meshes (meshes/<asset>/visual, gitignored): skipped when they are absent.
"""

import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "scripts/sim"), str(REPO / "scripts/connector"), str(REPO / "scripts/checks")]

from fk import UrdfChain  # noqa: E402
from jointstate import JointState, Trajectory  # noqa: E402
from mirror import Mirror, ReplayFrames, main as mirror_main  # noqa: E402
from mj_scene import load_scene, load_spec_yaml  # noqa: E402
from robot_model import JointMap  # noqa: E402
from sinks import JsonlSink, TcpServerSink  # noqa: E402

ASSETS = ["meca500", "mcs500"]
MECA = [f"joint_{i}" for i in range(1, 7)]


def _meshes_ready(asset):
    return any((REPO / "meshes" / asset / "visual").glob("*.obj"))


pytestmark = pytest.mark.skipif(not all(_meshes_ready(a) for a in ASSETS),
                                reason="generated meshes missing: scripts/convert/build_asset.py --asset <a> --meshes")

# A box 90 deg of joint_1 away from the Meca500 flange at q=0 (flange at x=190 mm, z=308 mm).
POST_SCENE = """<mujoco><worldbody>
  <body name="robot_base"/>
  <geom name="floor" type="plane" size="1 1 0.01"/>
  <geom name="post" type="box" size="0.01 0.01 0.01" pos="0 0.19 0.308"/>
</worldbody></mujoco>"""


@pytest.fixture
def post_scene(tmp_path):
    p = tmp_path / "post.xml"
    p.write_text(POST_SCENE, encoding="utf-8")
    return p


# ------------------------------------------------------------------ model

@pytest.mark.parametrize("asset", ASSETS)
def test_model_joints_and_limits_match_the_urdf(asset):
    sim = load_scene(asset)
    jm = JointMap.from_spec(asset)
    assert sim.joint_names == jm.names
    for n in jm.names:
        assert sim.limits[n] == pytest.approx(jm.limits[n], abs=1e-9)


@pytest.mark.parametrize("asset", ASSETS)
def test_flange_matches_independent_urdf_fk(asset):
    sim = load_scene(asset)
    meta = load_spec_yaml(asset)
    urdf = UrdfChain(REPO / meta["build"]["urdf"])
    link = meta["build"]["flange"]["parent_link"]
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = {n: rng.uniform(*sim.limits[n]) for n in sim.joint_names}
        sim.set_q(q)
        ref = urdf.link_pose(link, q)
        got = sim.flange_pose()
        assert np.allclose(got[:3, 3], ref[:3, 3], atol=1e-6)
        assert np.allclose(got[:3, :3], ref[:3, :3], atol=1e-6)


def test_known_zero_pose_flanges():
    # Meca500: MISSING M13 (190, 0, 308 mm; the URDF's rounded pi/2 moves it 0.7 um, M17);
    # MCS500: spec build.flange.doc (x 225, z 109 mm).
    assert load_scene("meca500").flange_pose()[:3, 3] * 1e3 == pytest.approx([190, 0, 308], abs=1e-3)
    assert load_scene("mcs500").flange_pose()[:3, 3] * 1e3 == pytest.approx([225, 0, 109], abs=1e-3)


@pytest.mark.parametrize("asset", ASSETS)
def test_no_cell_contacts_at_zero_with_the_example_cell(asset):
    sim = load_scene(asset, REPO / "scripts/sim/scenes/example_cell.xml")
    assert sim.contacts() == []          # base on the table is not reported; robot vs robot is not checked


def test_robot_base_mount_moves_the_robot(tmp_path):
    p = tmp_path / "mount.xml"
    p.write_text('<mujoco><worldbody><body name="robot_base" pos="0.1 0.2 0.75" euler="0 0 90"/>'
                 '</worldbody></mujoco>', encoding="utf-8")
    sim = load_scene("meca500", p)
    # flange (190, 0, 308) mm in the base frame, base turned 90 deg about z and moved to (100, 200, 750)
    assert sim.flange_pose()[:3, 3] * 1e3 == pytest.approx([100, 390, 1058], abs=1e-3)


# ------------------------------------------------------------------ contacts

def test_link_into_cell_geometry_is_a_contact(post_scene):
    sim = load_scene("meca500", post_scene)
    assert sim.contacts() == []
    sim.set_q({"joint_1": math.radians(90)})
    hits = sim.contacts()
    assert hits and all(c.cell_geom == "post" and c.dist_mm < 0 for c in hits)
    assert {c.robot_body for c in hits} <= {"link_4", "link_5", "link_6"}


def test_clearance_reports_near_misses_without_contact(post_scene):
    q_near = {"joint_1": math.radians(70)}          # contact starts near 80 deg
    sim = load_scene("meca500", post_scene)
    sim.set_q(q_near)
    assert sim.contacts() == []
    sim = load_scene("meca500", post_scene, clearance_mm=60)
    sim.set_q(q_near)
    near = sim.contacts()
    assert near and all(0 <= c.dist_mm <= 60 for c in near)


def test_mcs500_spline_filter_applies():
    sim = load_scene("mcs500")
    for z in (0.0, sim.limits["joint_3"][0]):
        sim.set_q({"joint_3": z, "joint_4": 1.0})
        assert sim.contacts() == []


# ------------------------------------------------------------------ mirror

def _sweep(deg_from, deg_to, n=91, dt=0.02, t0=1764500000.0):
    out = []
    for k in range(n):
        a = math.radians(deg_from + (deg_to - deg_from) * k / (n - 1))
        out.append(JointState(t0 + k * dt, MECA, [a, 0, 0, 0, 0, 0]))
    return out


def test_mirror_records_contact_episode_and_limit_violation(post_scene):
    logs = []
    m = Mirror(load_scene("meca500", post_scene), logs.append)
    traj = Trajectory(_sweep(0, 170))                           # through the post, inside joint_1's limits
    for t, q in zip(traj.t, traj.q):
        m.apply(dict(zip(traj.names, q)), t)
    m.apply({**dict.fromkeys(MECA, 0.0), "joint_2": 2.0}, 2.0)  # joint_2 above its 1.57 rad limit
    rep = m.finish()
    assert len(rep["collisions"]) >= 1 and rep["collisions"][0]["cell_geom"] == "post"
    ep = rep["collisions"][0]
    assert 0.6 < ep["start_t"] < 0.95 < ep["end_t"] < 1.3        # 90 deg is t = 0.95 s of the 1.8 s sweep
    assert [v["joint"] for v in rep["limit_violations"]] == ["joint_2"]
    assert any("CONTACT" in line for line in logs) and any("LIMIT" in line for line in logs)


def test_mirror_skips_frames_missing_joints():
    logs = []
    m = Mirror(load_scene("meca500"), logs.append)
    assert m.apply({"joint_1": 0.1}, 0.0) is False
    assert m.frames == 0 and "lacks joints" in logs[0]


def test_replay_frames_follow_the_clock_and_end():
    now = [0.0]
    traj = Trajectory(_sweep(0, 90, n=11, dt=0.1))              # 1 s
    f = ReplayFrames(traj, speed=2.0, clock=lambda: now[0])
    assert f.next()[1] == 0.0
    now[0] = 0.25
    q, t = f.next()
    assert t == pytest.approx(0.5) and q["joint_1"] == pytest.approx(math.radians(45))
    now[0] = 0.6
    f.next()
    assert f.done


def _record(path, states, asset="meca500"):
    sink = JsonlSink(path)
    sink.send_info({"source": "test", "asset": asset})
    for s in states:
        sink.send(s)
    sink.close()


def test_check_cli_fails_on_a_collision_and_writes_a_report(tmp_path, post_scene):
    rec = tmp_path / "run.jsonl"
    _record(rec, _sweep(0, 120))
    out = tmp_path / "report.json"
    assert mirror_main(["--replay", str(rec), "--scene", str(post_scene), "--check", "--report", str(out)]) == 1
    rep = json.loads(out.read_text())
    assert rep["asset"] == "meca500" and rep["frames"] == 91 and rep["collisions"][0]["cell_geom"] == "post"


def test_check_cli_passes_a_clear_run(tmp_path, post_scene):
    rec = tmp_path / "run.jsonl"
    _record(rec, _sweep(0, -60))
    assert mirror_main(["--replay", str(rec), "--scene", str(post_scene), "--check"]) == 0


def test_live_tcp_stream_headless(tmp_path):
    sink = TcpServerSink("127.0.0.1", 0)
    port = sink.address[1]
    stop = threading.Event()

    def publish():
        k = 0
        while not stop.is_set():
            sink.send(JointState(time.time(), MECA, [0.01 * k, 0, 0, 0, 0, 0]))
            k += 1
            time.sleep(0.01)

    th = threading.Thread(target=publish, daemon=True)
    th.start()
    out = tmp_path / "live.json"
    try:
        rc = mirror_main(["--asset", "meca500", "--source", f"tcp://127.0.0.1:{port}", "--headless",
                          "--seconds", "1.5", "--report", str(out)])
    finally:
        stop.set()
        th.join()
        sink.close()
    assert rc == 0 and json.loads(out.read_text())["frames"] > 10
