#!/usr/bin/env python3
"""Select stage23_900 launches hit by the progress-yardstick race and write a RE-RUN batch.

    python3 scripts/final_stage23_900_rerun.py --dir results/batches/261127_stage23_900_s3main [--write]

Defect (fixed in scripts/nav2_goal.py): when the first progress tick ran before the first
/plan arrived, best_distance was seeded with the straight-line distance; the route is longer,
so progress along it read as none until the robot had driven the difference. With no walker
moving (nothing resets the clock) AMR1 was cancelled at 12.0 s while driving.

Signature, applied mechanically to EVERY launch of the batch, whatever the policy:
  AMR1 result DEADLOCK, cause exactly "no progress for 12 s", travel time 12.0 s, and the
  console's stall clock never reset from the start ("t=   2.0s ... stuck= 2.0s").
The matching launches are re-run with the fixed harness into <dir>_rerun (a new batch; the
originals stay untouched). Analysis: final_stage23_900_report3.py --rerun <dir>_rerun.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def hit(t: Path) -> bool:
    f, c = t / "trials.csv", t / "console.log"
    if not (f.exists() and c.exists()):
        return False
    r = list(csv.DictReader(f.open()))[-1]
    if r.get("result") != "DEADLOCK" or (r.get("deadlock_cause") or "") != "no progress for 12 s":
        return False
    if abs(float(r.get("travel_time") or 0) - 12.0) > 0.5:
        return False
    return re.search(r"t=\s+2\.0s.*stuck=\s*2\.0s", c.read_text(errors="replace")) is not None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args()
    d = PROJECT_ROOT / a.dir
    lines = (d / "manifest.tsv").read_text().splitlines()
    head = [x for x in lines if x.startswith("#")]
    rows = [x for x in lines if x and not x.startswith("#")]
    sel = [x for x in rows if hit(d / "trials" / x.split("\t")[0])]
    ids = [x.split("\t")[0] for x in sel]
    print(f"{len(ids)} / {len(rows)} launches match the race signature")
    for i in ids:
        print("  ", i)
    if a.write and ids:
        o = PROJECT_ROOT / (a.dir.rstrip("/") + "_rerun")
        assert not (o / "trials").exists(), f"{o} already has trials; never overwritten"
        o.mkdir(parents=True, exist_ok=True)
        (o / "manifest.tsv").write_text("\n".join(head + sel) + "\n")
        plan = json.loads((d / "plan.json").read_text())
        plan["rerun_of"] = a.dir
        plan["rerun_reason"] = ("progress-yardstick race in scripts/nav2_goal.py (first tick before first /plan); "
                                "fixed harness; selection by mechanical signature, every policy")
        plan["rerun_trials"] = ids
        (o / "plan.json").write_text(json.dumps(plan, indent=1))
        print("written", o.relative_to(PROJECT_ROOT))
    return 0


if __name__ == "__main__":
    sys.exit(main())
