"""FK check tests: Euler convention round trip and the log-comparison path on the built Meca500."""

import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fk  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
USD = REPO / "usd/meca500/meca500.usda"


@pytest.mark.parametrize("abc", [(10, 20, 30), (-170, 45, 95), (0, 90, 0), (5, -90, 40)])
def test_euler_round_trip(abc):
    R = fk.euler_mobile_xyz(*np.radians(abc))
    R2 = fk.euler_mobile_xyz(*np.radians(fk.euler_from_R(R)))
    assert fk.rot_err_deg(R, R2) < 1e-3


@pytest.mark.skipif(not USD.exists(), reason="build usd/meca500 first")
def test_logs_pass_and_fail(tmp_path):
    chain = fk.UsdChain(USD, "flange")
    names = [j[0] for j in chain.movable]
    rng = np.random.default_rng(1)

    def write(offset_mm):
        path = tmp_path / f"log_{offset_mm}.csv"
        with path.open("w", newline="") as fh:
            fh.write("# synthetic\n")
            w = csv.DictWriter(fh, fieldnames=fk_cols())
            w.writeheader()
            for _ in range(20):
                q = {n: float(rng.uniform(lo, hi)) for n, *_, lo, hi in chain.movable}
                W = chain.body_poses(q)
                base = next(b for b in W if str(b).endswith("/base_link"))
                M = np.linalg.inv(W[base]) @ chain.frame_pose(q)
                a, b, c = fk.euler_from_R(M[:3, :3])
                p = M[:3, 3] * 1e3 + [offset_mm, 0, 0]
                row = {f"j{i + 1}_deg": math.degrees(q[n]) for i, n in enumerate(names)}
                row |= {"x_mm": p[0], "y_mm": p[1], "z_mm": p[2], "alpha_deg": a, "beta_deg": b, "gamma_deg": c}
                w.writerow(row)
        return path

    d_ok, d_bad = tmp_path / "ok", tmp_path / "bad"
    d_ok.mkdir(), d_bad.mkdir()
    write(0.0).rename(d_ok / "a.csv")
    write(2.0).rename(d_bad / "a.csv")
    assert fk.check_logs(chain, d_ok)["status"] == "PASS"
    assert fk.check_logs(chain, d_bad)["status"] == "FAIL"


def fk_cols():
    return [f"j{i}_deg" for i in range(1, 7)] + ["x_mm", "y_mm", "z_mm", "alpha_deg", "beta_deg", "gamma_deg"]
