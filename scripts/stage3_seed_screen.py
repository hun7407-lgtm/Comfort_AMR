#!/usr/bin/env python3
"""Run the Stage 3 seed screen one candidate at a time until NEED contact-free seeds are kept.

    python3 scripts/stage3_seed_screen.py [--need 22]

Each run: scripts/final_run.py --dir results/batches/stage3_seed_screen --max 1 --no-record.
Kept = DONE without infra failure and no human-AMR contact for any AMR
(trials.csv contact_seconds, fleet_trials.csv contact_s; both person- and robot-closed).
Writes results/batches/stage3_seed_screen/screen.tsv (every screened seed, kept or why not).
"""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "results" / "batches" / "stage3_seed_screen"


def verdict(t: Path):
    done = json.loads((t / "DONE").read_text())
    if done.get("infra_failure") or done.get("result") in (None, "INVALID", "NO_ROW"):
        return False, f"infra/invalid ({done.get('result')})", None
    c = 0.0
    for name, col in (("trials.csv", "contact_seconds"), ("fleet_trials.csv", "contact_s")):
        f = t / name
        if f.exists():
            for r in csv.DictReader(f.open()):
                try:
                    c += float(r.get(col) or 0.0)
                except ValueError:
                    pass
    return c == 0.0, ("no contact" if c == 0.0 else f"contact {c:.2f} s"), done.get("result")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--need", type=int, default=22)
    a = ap.parse_args()
    ids = [l.split("\t")[0] for l in (D / "manifest.tsv").read_text().splitlines() if l and not l.startswith("#")]
    while True:
        rows = []
        for tid in ids:
            t = D / "trials" / tid
            if (t / "DONE").exists():
                keep, why, res = verdict(t)
                rows.append((tid, int(tid[1:5]), keep, why, res))
        kept = [r for r in rows if r[2]]
        (D / "screen.tsv").write_text("trial_id\tseed\tkept\treason\tAMR1_result\n" + "".join(
            f"{r[0]}\t{r[1]}\t{r[2]}\t{r[3]}\t{r[4]}\n" for r in rows))
        print(f"screened {len(rows)}, kept {len(kept)}", flush=True)
        if len(kept) >= a.need:
            return 0
        if len(rows) == len(ids):
            print(f"[WARN] manifest exhausted with {len(kept)} kept (< {a.need})", flush=True)
            return 1
        r = subprocess.run([sys.executable, "scripts/final_run.py", "--dir", str(D.relative_to(ROOT)), "--retries", "2",
                            "--max", "1", "--no-record"], cwd=ROOT)
        if r.returncode != 0:
            print(f"[ERROR] final_run exit {r.returncode}", flush=True)
            return 2


if __name__ == "__main__":
    sys.exit(main())
