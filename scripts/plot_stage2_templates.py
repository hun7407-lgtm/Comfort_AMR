#!/usr/bin/env python3
"""Draw the Stage 2 state templates (R_ref 1.4 m, per-state normalisation).

    python3 scripts/plot_stage2_templates.py [--rref 1.4] [--out docs/figures/stage2_templates_R1.40.png]

Shapes use comfort_core.shapes.ComfortShape (the offset ellipse the simulation
paints). Dotted line = Neggers et al. 2022 literature-predicted comfort 5.0
boundary as a Comfort Space extent (person centre -> AMR edge, AMR side toward
the person): comfort_reference.distance_for(...) - AMR half width.
Engineering templates, not validated comfort distances.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle, FancyArrowPatch  # noqa: E402

from comfort_core.comfort_reference import DEFAULT_STATE_REFERENCE, distance_for  # noqa: E402
from comfort_core.shapes import ComfortShape  # noqa: E402

from matplotlib import font_manager  # noqa: E402
for _f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",):
    try:
        font_manager.fontManager.addfont(_f)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=_f).get_name()
    except Exception:
        pass
RAW = {"station_engaged": (0.80, 0.70, 0.60), "stationary": (0.80, 0.90, 1.05), "moving": (1.20, 0.90, 0.90)}
TITLE = {"station_engaged": "작업 중 (engaged)", "stationary": "정지 (stationary)", "moving": "걷는 중 (moving)"}
TEST = {"station_engaged": "EN-R: AMR이 뒤로 통과", "stationary": "ST-F: AMR이 앞으로 통과",
        "moving": "MV-S: 마주 오며 옆으로 통과"}
HW, HL = 0.24, 0.35          # AMR half width / half length
FILL, EDGE, INK, MUTED, AMR = "#cfe0f5", "#2a6cb8", "#1f2328", "#6b7280", "#d9822b"


def outline(F, S, R, n=360):
    """Boundary of the offset ellipse, person at origin, heading +y."""
    sh = ComfortShape("p", 0.0, 0.0, (F + R) / 2, S, math.pi / 2, (F - R) / 2)
    cx, cy = sh.centre
    ts = [2 * math.pi * k / n for k in range(n + 1)]
    pts = [(cx + sh.across * math.sin(t), cy + sh.along * math.cos(t)) for t in ts]
    return [p[0] for p in pts], [p[1] for p in pts]


def comfort5(state, n=360):
    ref = DEFAULT_STATE_REFERENCE[state]
    xs, ys = [], []
    for k in range(n + 1):
        rel = 2 * math.pi * k / n                    # 0 = straight ahead (+y), + = person's left
        theta = (rel + math.pi / 2) % (2 * math.pi)  # N22a convention
        d = distance_for(ref, 5.0, theta)
        r = (d - HW) if d is not None else float("nan")
        xs.append(-r * math.sin(rel))
        ys.append(r * math.cos(rel))
    return xs, ys


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rref", type=float, default=1.4)
    ap.add_argument("--out", default=None)
    ap.add_argument("--coef-legend", action="store_true",
                    help="label the scales as integer coefficients 10 / 7 / 4 (= alpha 1.0 / 0.7 / 0.4) "
                         "and call the dotted line the predicted Comfort score boundary (thesis figure)")
    ap.add_argument("--minimal", action="store_true",
                    help="figure only: no suptitle, footnote, context text or extents; state names and a "
                         "short legend remain (implies --coef-legend)")
    a = ap.parse_args()
    if a.minimal:
        a.coef_legend = True
    out = PROJECT_ROOT / (a.out or f"docs/figures/stage2_templates_R{a.rref:.2f}.png")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig, axs = plt.subplots(1, 3, figsize=(15, 6.2))
    lim = 2.3
    for ax, st in zip(axs, ("station_engaged", "stationary", "moving")):
        F, S, R = (v * a.rref / max(RAW[st]) for v in RAW[st])
        x, y = outline(F, S, R)
        ax.fill(x, y, color=FILL, zorder=1)
        lab1 = ("계수 10" if a.minimal else "계수 10 (기준 1.4 m)") if a.coef_legend else "α = 1.0 (기준 1.4 m)"
        ax.plot(x, y, color=EDGE, lw=2, zorder=2, label=lab1)
        for al, ls in ((0.7, (0, (6, 3))), (0.4, (0, (2, 2)))):
            x2, y2 = outline(al * F, al * S, al * R)
            ax.plot(x2, y2, color=EDGE, lw=1.2, ls=ls, zorder=2,
                    label=(f"계수 {round(al * 10)}" if a.coef_legend else f"α = {al}"))
        cx, cy = comfort5(st)
        ax.plot(cx, cy, color=INK, lw=1.4, ls=":", zorder=3,
                label=(("예측 Comfort 점수 5.0" if a.minimal else "예측 Comfort 점수 5.0 경계 (Neggers)") if a.coef_legend else "쾌적 점수 5.0 경계 (Neggers)"))
        # person + heading
        ax.add_patch(plt.Circle((0, 0), 0.25, color="#9aa3ad", zorder=4))
        ax.add_patch(FancyArrowPatch((0, 0.05), (0, 0.42), arrowstyle="-|>", mutation_scale=14,
                                     color=INK, lw=1.5, zorder=5))
        if st == "station_engaged":
            ax.add_patch(Rectangle((-1.2, 0.45), 2.4, 0.25, facecolor="#8b929b", edgecolor="none", alpha=0.85, zorder=3))
            if not a.minimal:
                ax.text(0, 0.575, "작업대 (사람이 바라봄)", ha="center", va="center", fontsize=8, color="white", zorder=6)
            path_y = -(R + HW + 0.05)
        elif st == "stationary":
            path_y = F + HW + 0.05
        if st in ("station_engaged", "stationary"):
            ax.axhline(path_y, color=AMR, lw=1, ls="--", zorder=1)
            ax.add_patch(Rectangle((-1.6 - HL, path_y - HW), 2 * HL, 2 * HW, color=AMR, zorder=4))
            ax.annotate("", xy=(-0.6, path_y), xytext=(-1.15, path_y),
                        arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.2), zorder=6)
        else:
            path_x = S + HW + 0.05
            ax.axvline(path_x, color=AMR, lw=1, ls="--", zorder=1)
            ax.add_patch(Rectangle((path_x - HW, 1.5 - HL), 2 * HW, 2 * HL, color=AMR, zorder=4))
            ax.annotate("", xy=(path_x, 0.75), xytext=(path_x, 1.1),
                        arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.2), zorder=6)
        if a.minimal:
            ax.set_title({"station_engaged": "작업 중", "stationary": "정지", "moving": "이동 중"}[st], fontsize=13, color=INK)
        else:
            ax.set_title(f"{TITLE[st]}\n정면 {F:.2f} / 측면 {S:.2f} / 후면 {R:.2f} m", fontsize=12, color=INK)
            ax.text(0, -lim + 0.12, TEST[st] + " (주황 = AMR, 점선 = 경로)", ha="center", fontsize=9, color=MUTED)
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.grid(color="#e5e7eb", lw=0.6)
        for s in ax.spines.values():
            s.set_color("#d1d5db")
        ax.tick_params(colors=MUTED, labelsize=8)
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=4, frameon=False, fontsize=10)
    if a.minimal:
        fig.tight_layout(rect=(0, 0.07, 1, 1))
        fig.savefig(out, dpi=150)
        print(out)
        return 0
    fig.text(0.5, 0.075, ("좌표: m, 사람 중심 기준, 위쪽 = 사람이 향한(걷는) 방향. 점선 경계 = AMR 옆면이 이 선에 닿으면 "
                          + ("예측 Comfort 점수 5.0 (Neggers 2022). 계수 10 = 템플릿 최대 방향 1.4 m" if a.coef_legend
                             else "Neggers 2022 예측 쾌적 점수 5.0")),
             ha="center", fontsize=9, color=MUTED)
    fig.suptitle("Stage 2 상태별 Comfort Space 템플릿 (상태별 정규화, 최대 방향 = 1.4 m) — 공학적 가정, 검증된 쾌적 거리 아님",
                 fontsize=12, color=INK)
    fig.tight_layout(rect=(0, 0.1, 1, 0.95))
    fig.savefig(out, dpi=150)
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
