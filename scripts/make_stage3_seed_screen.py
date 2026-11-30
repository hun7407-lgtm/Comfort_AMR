#!/usr/bin/env python3
"""Candidate shift scenarios for the 30-scenario Stage 3 (2026-11-30, user request). Configs only.

    python3 scripts/make_stage3_seed_screen.py

The earlier Stage 3 used 8 scenarios: the 7 shift seeds of stage23_900 (1001-1030) with no
human-AMR contact in any of its 5 policies, plus 1011 (no shift). 22 more contact-free shift
scenarios are needed. New seeds are drawn exactly like stage23_900 (scripts/final_stage23_900_plan.py
stage3_seed_doc, same families, same generator), numbered
    NOMINAL  3001-3050  (generator exchange timing)
    CROSSING 3051-3100  (north exchange +3..6 s, south +22..28 s)
and screened ONCE each with the stage23_900 B2 0.95 m condition (C1 of the earlier screen,
not one of the beta conditions), under the current Stage 3 setup (AMR awareness, recovery
Wait 1 s, start 25 s). A candidate is kept when no human-AMR contact of any kind (person- or
robot-closed, any AMR) occurs. Manifest order alternates NOMINAL / CROSSING; the screen stops
once 22 are kept (scripts/stage3_seed_screen.py).

Writes results/batches/stage3_seed_screen/ (new folder; refuses to overwrite). New cross campaign
files configs/campaigns/cross/campaign_h8_a3_cross_s3xxx.yaml are created by make_cross_campaign.py
(new files only).
"""

from __future__ import annotations

import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
import final_stage23_900_plan as P  # noqa: E402

D = ROOT / "results" / "batches" / "stage3_seed_screen"
NOM, CRO = list(range(3001, 3051)), list(range(3051, 3101))
OVERLAY = ("fleet_awareness:\n  enabled: true\n  margin_m: 0.1\n  rate_hz: 10.0\n"
           "nav2:\n  navigate_to_pose_bt_xml: configs/nav2/bt/navigate_to_pose_w_replanning_and_recovery_wait1s.xml\n"
           "navigation:\n  trial_start_sim_time: 25.0\n")


def main() -> int:
    S = yaml.safe_load((ROOT / "configs/final_nav2only_stage23_900/stage23_900.yaml").read_text())
    fam = S["stage3"]["families"]
    fam["NOMINAL"] = {**fam["NOMINAL"], "seeds": [NOM[0], NOM[-1]]}
    fam["CROSSING"] = {**fam["CROSSING"], "seeds": [CRO[0], CRO[-1]]}
    control = yaml.safe_load((ROOT / S["control_overlay"]).read_text())
    (D / "gen").mkdir(parents=True, exist_ok=False)
    (D / "seeds").mkdir()
    order = [s for pair in zip(NOM, CRO) for s in pair]
    rows = []
    for seed in order:
        text, meta = P.stage3_seed_doc(S, seed, control)
        (D / "gen" / f"s{seed}.yaml").write_text(text)
        (D / "seeds" / f"s{seed}.yaml").write_text(
            f"# Stage 3 candidate seed {seed} ({meta['family']}): generated like stage23_900 + AMR awareness, "
            f"recovery Wait 1 s, start 25 s (same overlay as stage3_beta_r1.40)\n"
            f"base: results/batches/stage3_seed_screen/gen/s{seed}.yaml\n" + OVERLAY)
        rows.append(f"s{seed}_screen\t{seed}\tconfigs/final_nav2only_stage23_900/generated/conditions/B2_r0.950.yaml\t"
                    f"results/batches/stage3_seed_screen/seeds/s{seed}.yaml")
    (D / "manifest.tsv").write_text(
        "# stage3_seed_screen: 100 candidate shift seeds (NOMINAL 3001-3050 / CROSSING 3051-3100 alternating), "
        "B2 0.95 screen run, keep if no human-AMR contact\n# trial_id\trepeat\tcondition\tconfig\n"
        + "\n".join(rows) + "\n")
    print(D, len(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
