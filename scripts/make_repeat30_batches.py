#!/usr/bin/env python3
"""Write the 30-repeat Stage 1 and Stage 2 batches (2026-11-30, user request). Configs only; runs nothing.

    python3 scripts/make_repeat30_batches.py

Stage 1  results/batches/stage1_upper_x30_s1011
    The quick_lethal_vis_s1011 condition (seed 1011, static circle, lethal 100, AMR awareness),
    radii 0.80-1.60 m, 30 runs each = 150. Only change: start at 25 s sim (approved fast start).
Stage 2  results/batches/stage2_alpha_x30_r1.40
    1.4 m state templates (per-state normalisation) x alpha 0.0-1.0 (0.1), contexts EN-R / ST-F
    (12 m x 2.6 m corridor, seeded envs s001-s030 of stage23_900) and MV-S (16 m x 3.0 m, the
    close map-only-divider layout, same env every run) = 3 x 11 x 30 = 990.
Manifests are repeat-major, so the first rows are repeat 1 of every condition (recorded on video).
Existing batches and configs are only referenced, never written.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
B = ROOT / "results" / "batches"
REPS = 30

# 1.4 m templates (docs/STAGE2_DESIGN_RESULTS_R1.40_KO.md): front / side / rear at alpha = 1
TEMPLATE = {"station_engaged": (1.40, 1.225, 1.05), "stationary": (1.4 * 0.80 / 1.05, 1.4 * 0.90 / 1.05, 1.40),
            "moving": (1.40, 1.05, 1.05)}


def stage1() -> None:
    d = B / "stage1_upper_x30_s1011"
    (d / "conditions").mkdir(parents=True, exist_ok=False)
    (d / "seed_s1011_fleet_aware_start25.yaml").write_text(
        "# stage1_upper_x30_s1011 (2026-11-30): the Stage 1 seed config unchanged (quick_lethal_vis_s1011),\n"
        "# only the trial starts at 25 s sim instead of 45 s (approved fast start; people are static).\n"
        "base: results/batches/quick_lethal_vis_s1011/seed_s1011_fleet_aware.yaml\n"
        "navigation:\n  trial_start_sim_time: 25.0\n")
    radii = ("0.80", "1.00", "1.20", "1.40", "1.60")
    for r in radii:
        src = B / "quick_lethal_vis_s1011" / "conditions" / f"B2_r{r}_lethal.yaml"
        (d / "conditions" / src.name).write_text(f"# copied unchanged from {src.relative_to(ROOT)}\n" + src.read_text())
    rows = [f"s1011_r{r}_rep{k:02d}\t{k}\tresults/batches/stage1_upper_x30_s1011/conditions/B2_r{r}_lethal.yaml\t"
            f"results/batches/stage1_upper_x30_s1011/seed_s1011_fleet_aware_start25.yaml"
            for k in range(1, REPS + 1) for r in radii]
    (d / "manifest.tsv").write_text(
        "# stage1_upper_x30_s1011: seed 1011, static circle lethal, AMR awareness, 5 radii x 30 runs (repeat-major)\n"
        "# trial_id\trepeat\tcondition\tconfig\n" + "\n".join(rows) + "\n")


def condition(a: float) -> str:
    if a == 0:
        return ("# alpha 0: no Comfort Space\nscenario:\n  name: stage2_x30_a0.0\n  label: 'alpha 0: no Comfort Space'\n"
                "comfort_space:\n  policy: none\n")
    e, s, m = ([round(v * a, 6) for v in TEMPLATE[k]] for k in ("station_engaged", "stationary", "moving"))

    def sp(v):
        return f"          intercept_m: {v}\n          gain_s: 0.0\n          min_m: {v}\n          max_m: {v}\n"
    return (f"# min_radius 0.05 (Comfort Space floor only, not the safety layer) so small alpha is not clipped.\n"
            f"scenario:\n  name: stage2_x30_a{a:.1f}\n"
            f"  label: alpha {a:.1f} of R_ref 1.40 (coefficient {round(a * 10)})\n"
            f"comfort_space:\n  policy: state_directional\n  directional:\n"
            f"    station_engaged:\n      front_m: {e[0]}\n      side_m: {e[1]}\n      rear_m: {e[2]}\n      heading_source: body\n"
            f"    stationary:\n      front_m: {s[0]}\n      side_m: {s[1]}\n      rear_m: {s[2]}\n      heading_source: body\n"
            f"    moving:\n      heading_source: velocity\n      heading_min_speed_mps: 0.1\n      speed_mapping:\n"
            f"        front:\n{sp(m[0])}        side:\n{sp(m[1])}        rear:\n{sp(m[2])}"
            f"  min_radius: 0.05\n  aisle_scaling:\n    enabled: false\n    scale: 1.0\n")


def stage2() -> None:
    d = B / "stage2_alpha_x30_r1.40"
    for sub in ("conditions", "envs"):
        (d / sub).mkdir(parents=True, exist_ok=False)
    alphas = [k / 10 for k in range(11)]
    for a in alphas:
        (d / "conditions" / f"a{a:.1f}.yaml").write_text(condition(a))
    gen = "configs/final_nav2only_stage23_900/generated/stage2/envs"
    for ctx in ("EN-R", "ST-F"):
        for k in range(1, REPS + 1):
            (d / "envs" / f"{ctx}_s{k:03d}.yaml").write_text(
                f"# {ctx} seed {k}: stage23_900 env unchanged, start at 25 s sim (approved fast start)\n"
                f"base: {gen}/{ctx}_w2.60_s{k:03d}.yaml\nnavigation:\n  trial_start_sim_time: 25.0\n")
    (d / "envs" / "MV-S.yaml").write_text(
        "# MV-S close layout (results/batches/stage2_mvs_divider_close_r1.40/env_MV-S.yaml) unchanged; same env every repeat\n"
        "base: results/batches/stage2_mvs_divider_close_r1.40/env_MV-S.yaml\n")
    rows = []
    for k in range(1, REPS + 1):
        for ctx in ("EN-R", "ST-F", "MV-S"):
            env = f"{ctx}_s{k:03d}.yaml" if ctx != "MV-S" else "MV-S.yaml"
            for a in alphas:
                rows.append(f"{ctx}_a{a:.1f}_rep{k:02d}\t{k}\tresults/batches/stage2_alpha_x30_r1.40/conditions/a{a:.1f}.yaml\t"
                            f"results/batches/stage2_alpha_x30_r1.40/envs/{env}")
    (d / "manifest.tsv").write_text(
        "# stage2_alpha_x30_r1.40: 1.4 m templates x alpha 0.0-1.0, EN-R / ST-F (seeded envs) / MV-S, 30 runs (repeat-major)\n"
        "# trial_id\trepeat\tcondition\tconfig\n" + "\n".join(rows) + "\n")


if __name__ == "__main__":
    stage1()
    stage2()
    sys.exit(0)
