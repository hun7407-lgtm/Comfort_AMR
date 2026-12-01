#!/usr/bin/env python3
"""Stage 3 x30 figure, all runs (the user's choice of main analysis, 2026-12-01).

    python3 scripts/stage3_x30_figure.py

Reads results/batches/stage3_beta_x30_r1.40/analysis/selection.json ("sensitivity" = every run) and
writes docs/figures/stage3_x30_beta_all_runs.png: (a) mean predicted Comfort score by beta, (b) mean
AMR travel time by beta (failures counted as 120 s), each with its 95 % CI over the 30 scenarios.
Filled marker = eligible beta, open = not eligible; ring = knee beta*.
"""

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
d = json.loads((ROOT / "results/batches/stage3_beta_x30_r1.40/analysis/selection.json").read_text())
S, sel = d["sensitivity"], d["sensitivity_selection"]
bs = sorted(S, key=float)
x = [float(b) for b in bs]
C = "#2a6cb8"
fig, axs = plt.subplots(1, 2, figsize=(10, 4))
for ax, key, lab in ((axs[0], "comfort", "Mean predicted Comfort score (1-7)"),
                     (axs[1], "time", "Mean AMR travel time (s, failure = 120 s)")):
    m = [S[b][key][0] for b in bs]
    lo = [S[b][key][0] - S[b][key][1] for b in bs]
    hi = [S[b][key][2] - S[b][key][0] for b in bs]
    ax.errorbar(x, m, yerr=[lo, hi], color=C, lw=2, capsize=4, zorder=1)
    for xi, b, mi in zip(x, bs, m):
        el = S[b]["eligible"]
        ax.plot(xi, mi, "o", ms=8, mfc=C if el else "white", mec=C, mew=2, zorder=2)
        if float(b) == sel["knee"]:
            ax.plot(xi, mi, "o", ms=17, mfc="none", mec="#1f2328", mew=1.5, zorder=3)
    ax.set_xlabel("beta (scale of the Stage 2 lower bound)")
    ax.set_ylabel(lab)
    ax.set_xticks(x)
    ax.grid(color="#e5e7eb")
    ax.spines[["top", "right"]].set_visible(False)
axs[0].set_title("(a) Predicted Comfort score", loc="left")
axs[1].set_title("(b) Navigation time", loc="left")
fig.suptitle(f"Stage 3, 30 scenarios x 6 beta, all runs (n = 30 per beta). Filled = eligible, "
             f"open = not eligible, ring = knee beta* {sel['knee']}", fontsize=10)
fig.tight_layout()
out = ROOT / "docs/figures/stage3_x30_beta_all_runs.png"
fig.savefig(out, dpi=150)
print(out)
