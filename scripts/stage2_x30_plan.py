#!/usr/bin/env python3
"""Write plan.json for results/batches/stage2_alpha_x30_r1.40 so scripts/stage2scale_report.py can score it.

    python3 scripts/stage2_x30_plan.py

Reference curves, criteria, AMR / human sizes are copied from the stage23_900 s2main plan unchanged.
Geometries: EN-R / ST-F seed k = the s2main EN-R_w2.60_s{k} / ST-F_w2.60_s{k} entries (the same env
files); MV-S = the close map-only-divider layout (walker lane y +0.5, AMR lane y 0.0).
Templates: 1.4 m state templates (scripts/make_repeat30_batches.py) x alpha.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from make_repeat30_batches import TEMPLATE  # noqa: E402

D = ROOT / "results" / "batches" / "stage2_alpha_x30_r1.40"
SRC = ROOT / "results" / "batches" / "261127_stage23_900_s2main" / "plan.json"


def main() -> int:
    src = json.loads(SRC.read_text())
    alphas = [k / 10 for k in range(11)]
    ext = {f"{a:.2f}": {st: dict(zip(("front", "side", "rear"), (v * a for v in TEMPLATE[st]))) for st in TEMPLATE}
           for a in alphas}
    geoms = {}
    for k in range(1, 31):
        for ctx in ("EN-R", "ST-F"):
            g = dict(src["geometries"][f"{ctx}_w2.60_s{k:03d}"])
            geoms[f"{ctx}_s{k:03d}"] = g
    geoms["MV-S"] = {"scenario": "MV-S", "geometry": "w3.00_close", "seed": 1, "width_m": 3.0, "lane_gap_m": 0.5,
                     "human_lane_y": 0.5, "amr_lane_y": 0.0, "start": [-5.5, 0.0], "goal": [5.5, 0.0],
                     "person": {"position": [7.0, 0.5], "state": "moving", "route": [[-7.0, 0.5]],
                                "avoid_robot": False},
                     "physical_signature": "stage2_mvs_divider_close_r1.40/env_MV-S.yaml"}
    conds = {f"a{a:.1f}": {"alpha": a, "label": f"alpha {a:.1f} of R_ref 1.40 (coefficient {round(a * 10)})"}
             for a in alphas}
    scen = {
        "EN-R": {**src["scenarios"]["EN-R"], "run_conditions": list(conds)},
        "ST-F": {**src["scenarios"]["ST-F"], "run_conditions": list(conds)},
        "MV-S": {"state": "moving", "context": None, "intended_sector": "side", "primary": True,
                 "label": "Counter-walking side pass, walker lane +0.5 m, map-only divider (walker does not avoid)",
                 "status": "RUN", "run_conditions": list(conds)},
    }
    plan = {k: src[k] for k in ("reference", "criteria", "references", "amr_half_length_m", "amr_half_width_m",
                                "human_radius_m", "moving_reference_speed_mps", "control_mode")}
    plan.update({"version": "stage2_alpha_x30_r1.40", "phase": "x30", "stage": 2, "anchor_m": 1.4, "templates_1.40": TEMPLATE,
                 "min_radius_m": 0.05, "extents_by_alpha": ext,
                 "templates_raw": {st: dict(zip(("front", "side", "rear"), v)) for st, v in TEMPLATE.items()},
                 "templates_normalised": {st: dict(zip(("front", "side", "rear"), v)) for st, v in TEMPLATE.items()}, "scenarios": scen, "geometries": geoms,
                 "conditions": conds, "alphas": alphas, "n_trials": 990,
                 "lower_bound_rule": "per context (STAGE2_DESIGN_RESULTS_KO.md 1.6, unchanged): smallest alpha with "
                                     "joint pass rate (J@5.0) >= criteria.joint_min (0.80); "
                                     "J = completed, no human contact, intended side/sector/state, C >= 5.0"})
    (D / "plan.json").write_text(json.dumps(plan, indent=1))
    print(D / "plan.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
