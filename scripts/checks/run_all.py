"""Run every CPU check for every asset (sources/*/spec.yaml) and write results/checks/summary.md.

Gate for GPU sessions: exit 1 if any check FAILs or has ERRORs. SKIPPED checks (missing input
data) do not fail the run but are listed, so nothing silently passes.

Usage: python scripts/checks/run_all.py [asset ...]
"""

import datetime as dt
import json
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import audit  # noqa: E402
import fk  # noqa: E402

REPO = Path(__file__).resolve().parents[2]


def main(argv):
    specs = sorted(REPO.glob("sources/*/spec.yaml"))
    if argv:
        specs = [s for s in specs if s.parent.name in argv]
    rows, failed = [], False
    for spec_path in specs:
        spec = yaml.safe_load(spec_path.read_text())
        asset = spec["asset"]
        rc = audit.main([str(REPO / spec["usd"]), "--spec", str(spec_path)])
        a = json.loads((REPO / "results/checks" / asset / "audit.json").read_text())
        errs = sum(f["severity"] == "ERROR" for f in a["findings"])
        warns = sum(f["severity"] == "WARN" for f in a["findings"])
        rows.append((asset, "audit", "FAIL" if rc else "PASS", f"{errs} errors, {warns} warnings"))
        failed |= bool(rc)
        if "fk" in spec:
            rc = fk.main(["--spec", str(spec_path)])
            r = json.loads((REPO / "results/checks" / asset / "fk.json").read_text())
            for k in ("cad_zero_pose", "consistency", "urdf", "logs"):
                rows.append((asset, f"fk:{k}", r[k]["status"], r[k].get("reason", "")))
            failed |= bool(rc)
        else:
            rows.append((asset, "fk", "SKIPPED", "no `fk` section in spec"))
    L = [f"# CPU checks summary ({dt.datetime.now():%Y-%m-%d %H:%M})", "",
         f"**Overall: {'FAIL' if failed else 'PASS'}** (SKIPPED checks need input data; see sources/MISSING.md)", "",
         "| Asset | Check | Status | Detail |", "|---|---|---|---|"]
    L += [f"| {a} | {c} | {s} | {d} |" for a, c, s, d in rows]
    out = REPO / "results/checks/summary.md"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
