"""Record Meca500 joint positions + flange poses for the CPU FK check (scripts/checks/fk.py).

READ-ONLY on the robot: it never moves the robot, never changes TRF/WRF, never sets the robot clock.
You jog the robot (MecaPortal, teach pendant, your own program), release control so this script can
connect, then press Enter at each pose. One control connection is allowed at a time: disconnect
MecaPortal's control session (or other apps) before running this.

Requirements on the robot (the script checks and aborts otherwise):
  TRF = FRF (SetTrf(0,0,0,0,0,0))   so the recorded pose is the flange, not a tool
  WRF = BRF (SetWrf(0,0,0,0,0,0))   so the pose is in the base frame
Spread the poses over the workspace (all joints well away from zero) and include a few near limits.

Output: data/meca500/<date>_<serial>.csv, header comments with robot model/revision/serial/firmware
(this also answers sources/MISSING.md M1: R3 or R4).

Usage (needs `pip install mecademicpy==3.0.3`, not part of the CPU toolchain):
  python scripts/data/log_meca500_poses.py --ip 192.168.0.100
"""

import argparse
import csv
import datetime as dt
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
COLS = ["j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg",
        "x_mm", "y_mm", "z_mm", "alpha_deg", "beta_deg", "gamma_deg", "timestamp"]
STILL_DEG = 0.005


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.0.100")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    try:
        import mecademicpy.robot as mdr
        from mecademicpy.robot_classes import SetRtcMode
    except ImportError:
        sys.exit("mecademicpy not installed: pip install mecademicpy==3.0.3")

    robot = mdr.Robot()
    robot.Connect(address=a.ip, enable_synchronous_mode=True, set_rtc=SetRtcMode.DONT_SET_RTC)
    try:
        info = robot.GetRobotInfo()
        trf = robot.GetRtTrf(synchronous_update=True)
        wrf = robot.GetRtWrf(synchronous_update=True)
        if any(abs(v) > 1e-6 for v in list(trf) + list(wrf)):
            sys.exit(f"TRF {list(trf)} / WRF {list(wrf)} are not identity. Set TRF=FRF and WRF=BRF on the "
                     "robot yourself (this script does not change robot settings), then rerun.")
        out = a.out or REPO / "data/meca500" / f"{dt.date.today():%Y%m%d}_{info.serial or 'unknown'}.csv"
        out.parent.mkdir(parents=True, exist_ok=True)
        new = not out.exists()
        with out.open("a", newline="") as fh:
            if new:
                fh.write(f"# model={info.model} revision={info.revision} serial={info.serial} "
                         f"firmware={info.version} recorded_with=scripts/data/log_meca500_poses.py\n"
                         f"# TRF=FRF WRF=BRF; joints deg; pose mm + deg (Mecademic Euler)\n")
            w = csv.DictWriter(fh, fieldnames=COLS)
            if new:
                w.writeheader()
            print(f"Connected: {info.model} R{info.revision} serial {info.serial} fw {info.version}")
            print(f"Writing {out}")
            n = 0
            while True:
                if input("Pose ready (robot still)? Enter = record, q = quit: ").strip().lower() == "q":
                    break
                j1 = list(robot.GetRtJointPos(synchronous_update=True))
                time.sleep(0.2)
                j = list(robot.GetRtJointPos(synchronous_update=True))
                if max(abs(x - y) for x, y in zip(j, j1)) > STILL_DEG:
                    print("  robot is moving; not recorded")
                    continue
                p = list(robot.GetRtCartPos(synchronous_update=True))
                w.writerow(dict(zip(COLS, j + p + [dt.datetime.now().isoformat(timespec="seconds")])))
                fh.flush()
                n += 1
                print(f"  #{n} joints {[round(x, 3) for x in j]} pose {[round(x, 3) for x in p]}")
    finally:
        robot.Disconnect()


if __name__ == "__main__":
    main()
