#!/usr/bin/env python3
"""Stage 3 with 30 scenarios x beta 1.0-2.0 from the 30-repeat Stage 2 lower bounds (2026-11-30, user request).

    python3 scripts/make_stage3_x30_batch.py      # after stage2scale_report.py and the seed screen

Lower bound per state (rule of STAGE2_DESIGN_RESULTS_KO.md 1.6, unchanged): the smallest alpha
(0.0-1.0, step 0.1 = integer coefficient) whose joint pass rate J@5.0 >= 0.80 over its valid runs
in results/batches/stage2_alpha_x30_r1.40/analysis/scale_trials.csv.
    station_engaged <- EN-R, stationary <- ST-F, moving <- MV-S
No passing alpha in a context -> stop (no Stage 3 batch).

Scenarios (30): the 8 of stage3_beta_r1.40 (shift seeds 1001 1004 1005 1021 1024 1027 1030 without
human-AMR contact in stage23_900, plus 1011 without shift) + the first 22 kept seeds of
results/batches/stage3_seed_screen/screen.tsv in screen order.
Conditions: beta 1.0-2.0 (0.2) x 1.4 m template x alpha*_state; cost 98 (default, not lethal);
Each state's scale beta x alpha* is capped at 1.0 (its 1.4 m template = Stage 1 upper bound).
min_radius 0.05 so the lower-bound sizes are not raised by the 0.30 default floor (Comfort Space
floor only; the physical safety layer is untouched).
Manifest: seed-major (each scenario runs its 6 betas back to back). Writes
results/batches/stage3_beta_x30_r1.40/ (new folder; refuses to overwrite) and lower_bound.json.
"""

from __future__ import annotations

import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from make_repeat30_batches import TEMPLATE  # noqa: E402

B = ROOT / "results" / "batches"
OUT = B / "stage3_beta_x30_r1.40"
S2 = B / "stage2_alpha_x30_r1.40" / "analysis" / "scale_trials.csv"
SCREEN = B / "stage3_seed_screen" / "screen.tsv"
OLD = [1001, 1004, 1005, 1011, 1021, 1024, 1027, 1030]
CTX = {"station_engaged": "EN-R", "stationary": "ST-F", "moving": "MV-S"}
BETAS = [1.0, 1.2, 1.4, 1.6, 1.8, 2.0]
NEED_NEW = 22
CAP = 1.0   # Stage 1 upper bound: no state larger than its 1.4 m template (coefficient 10)


def lower_bounds():
    cells = defaultdict(list)
    for r in csv.DictReader(S2.open()):
        if r.get("excluded_infra") == "True":
            continue
        cells[(r["scenario"], round(float(r["alpha"]), 1))].append(r.get("J@5.0") == "1")
    out = {}
    for st, ctx in CTX.items():
        table = {a: (sum(v), len(v)) for (c, a), v in sorted(cells.items()) if c == ctx}
        passing = [a for a, (k, n) in table.items() if n and k / n >= 0.80 - 1e-9]
        out[st] = {"context": ctx, "alpha_star": min(passing) if passing else None,
                   "coefficient": round(min(passing) * 10) if passing else None,
                   "J_by_alpha": {f"{a:.1f}": f"{k}/{n}" for a, (k, n) in table.items()}}
    return out


def condition(beta: float, lb: dict) -> str:
    e, s, m = ([round(min(beta * lb[st]["alpha_star"], CAP) * v, 6) for v in TEMPLATE[st]]
               for st in ("station_engaged", "stationary", "moving"))

    def sp(v):
        return f"          intercept_m: {v}\n          gain_s: 0.0\n          min_m: {v}\n          max_m: {v}\n"
    coef = {st: lb[st]["coefficient"] for st in lb}
    return (f"# Stage 3 x30: beta {beta:.1f} x Stage 2 x30 lower bounds (1.4 m template; engaged coef "
            f"{coef['station_engaged']}, stationary {coef['stationary']}, moving {coef['moving']}; each capped at the 1.4 m "
            f"template). Cost 98 (default).\n"
            f"scenario:\n  name: stage3x30_beta{beta:.1f}\n  label: beta {beta:.1f} x Stage 2 x30 lower bound\n"
            f"comfort_space:\n  policy: state_directional\n  directional:\n"
            f"    station_engaged:\n      front_m: {e[0]}\n      side_m: {e[1]}\n      rear_m: {e[2]}\n      heading_source: body\n"
            f"    stationary:\n      front_m: {s[0]}\n      side_m: {s[1]}\n      rear_m: {s[2]}\n      heading_source: body\n"
            f"    moving:\n      heading_source: velocity\n      heading_min_speed_mps: 0.1\n      speed_mapping:\n"
            f"        front:\n{sp(m[0])}        side:\n{sp(m[1])}        rear:\n{sp(m[2])}"
            f"  min_radius: 0.05\n  aisle_scaling:\n    enabled: false\n    scale: 1.0\n")


def main() -> int:
    lb = lower_bounds()
    print(json.dumps(lb, indent=1))
    if any(v["alpha_star"] is None for v in lb.values()):
        print("[STOP] a context has no alpha with J@5.0 >= 0.80; no Stage 3 batch written")
        return 1
    if any(v["alpha_star"] == 0 for v in lb.values()):
        print("[NOTE] a state's lower bound is 0: beta leaves that state without Comfort Space")
    new = [int(r["seed"]) for r in csv.DictReader(SCREEN.open(), delimiter="\t") if r["kept"] == "True"][:NEED_NEW]
    if len(new) < NEED_NEW:
        print(f"[STOP] only {len(new)} screened seeds kept (< {NEED_NEW}); no Stage 3 batch written")
        return 1
    (OUT / "conditions").mkdir(parents=True, exist_ok=False)
    (OUT / "lower_bound.json").write_text(json.dumps(lb, indent=1))
    for b in BETAS:
        (OUT / "conditions" / f"beta{b:.1f}.yaml").write_text(condition(b, lb))
    cfg = {s: f"results/batches/stage3_beta_r1.40/seeds/s{s}.yaml" for s in OLD}
    cfg.update({s: f"results/batches/stage3_seed_screen/seeds/s{s}.yaml" for s in new})
    seeds = OLD + new
    rows = [f"s{s}_beta{b:.1f}\t{s}\tresults/batches/stage3_beta_x30_r1.40/conditions/beta{b:.1f}.yaml\t{cfg[s]}"
            for s in seeds for b in BETAS]
    (OUT / "manifest.tsv").write_text(
        f"# stage3_beta_x30_r1.40: 30 scenarios (8 earlier + 22 screened) x beta 1.0-2.0, one run each, seed-major\n"
        f"# seeds: {' '.join(map(str, seeds))}\n# trial_id\trepeat\tcondition\tconfig\n" + "\n".join(rows) + "\n")
    print(OUT, len(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
