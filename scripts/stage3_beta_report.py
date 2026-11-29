#!/usr/bin/env python3
"""Stage 3 beta analysis (design fixed in docs/STAGE3_DESIGN_KO.md before the data).

    python3 scripts/stage3_beta_report.py --dir results/batches/stage3_beta_r1.40 [--radius 2.5]

Per launch (scripts/final_stage23_900_report3.score_trial, unchanged scoring):
  encounters = (AMR, worker) pairs whose centre distance came within --radius m while that
  AMR was on its mission, scored with the literature-predicted comfort at the closest point.
  worker score = lowest predicted comfort over that worker's encounters; trial comfort =
  mean over the workers with >= 1 encounter. AMR 1/2/3 = AMR1/a1/a2: class, success,
  travel time (failures capped at the run limit), path, idle, protective stop; contact split
  into person-closed / robot-closed; AMR-AMR footprint gap from the logged poses.
Per beta (8 scenarios, one launch each; mean and t-based 95 % CI over scenarios):
  PRIMARY drops launches with person-closed contact; SENSITIVITY keeps them.
  Eligible: robot-closed contact 0, AMR-AMR overlap 0, all-AMR success >= 7/8 of the kept
  scenarios (>= 0.875). Balanced beta* = knee of (mean capped AMR travel time, mean comfort),
  both min-max normalised over eligible betas: farthest point from the chord joining the
  smallest and largest eligible beta. Secondary: argmax(norm comfort - norm time).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics as st
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "scripts"))

import final_stage23_900_report3 as r3  # noqa: E402
from quick_s1011_summary import amr_gaps  # noqa: E402

LABEL = {"AMR1": "AMR 1", "a1": "AMR 2", "a2": "AMR 3"}
T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306}


def ci(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None, None, None
    m = st.mean(xs)
    if len(xs) < 2:
        return m, None, None
    h = T95.get(len(xs) - 1, 1.96) * st.stdev(xs) / math.sqrt(len(xs))
    return m, m - h, m + h


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--radius", type=float, default=2.5)
    a = ap.parse_args()
    d = PROJECT_ROOT / a.dir
    plan = {"amr_half_length_m": 0.35, "amr_half_width_m": 0.24, "human_radius_m": 0.25,
            "encounter": {"radius_m": a.radius},
            "reference": {"stationary": "N22a_B", "station_engaged": "N22a_B", "moving": "N22b_E1"}}
    rows, encs_all = [], []
    for t in sorted((d / "trials").glob("s*_beta*")):
        if not (t / "DONE").exists():
            continue
        done = json.loads((t / "DONE").read_text())
        m = re.match(r"s(\d+)_beta([\d.]+)", t.name)
        seed, beta = int(m.group(1)), float(m.group(2))
        if done.get("infra_failure") or done.get("result") == "INVALID":
            rows.append({"trial": t.name, "seed": seed, "beta": beta, "invalid": True})
            continue
        row, encs, an = r3.score_trial(t, plan)
        workers = {}
        for e in encs:
            if e["scorable"]:
                workers[e["human"]] = min(workers.get(e["human"], 9.0), e["predicted_comfort"])
            encs_all.append({"trial": t.name, "seed": seed, "beta": beta, **e})
        gaps, overlaps = amr_gaps(t)
        cap = 120.0
        out = {"trial": t.name, "seed": seed, "beta": beta, "invalid": False,
               "all_success": row["nav"], "amr_success_k": row["amr_success_k"],
               "contact_person_s": row["contact_person_closed_s"], "contact_robot_s": row["contact_robot_closed_s"],
               "amr_overlap_ticks": sum(overlaps.values()),
               "amr_gap_min_m": min((v[0] for v in gaps.values()), default=None),
               "comfort_mean": round(st.mean(workers.values()), 4) if workers else None,
               "workers_met": len(workers),
               "workers_below5": sum(v < 5.0 for v in workers.values()),
               "protective_stop_s": row["protective_stop_s"], "idle_s": row["idle_s"],
               "path_length_m": row["path_length_m"]}
        times = []
        for n, A in an["amrs"].items():
            ok = A["class"] in r3.fm.SUCCESS_CLASSES
            tt = A.get("travel_time") if ok and A.get("travel_time") is not None else cap
            times.append(tt)
            L = LABEL.get(n, n).replace(" ", "")
            out[f"{L}_class"] = A["class"]
            out[f"{L}_success"] = ok
            out[f"{L}_time_capped_s"] = round(float(tt), 2)
            out[f"{L}_idle_s"] = A.get("idle_s")
            out[f"{L}_path_m"] = A.get("path_length")
        out["mean_time_capped_s"] = round(st.mean(times), 2)
        rows.append(out)

    def table(keep_person_contact: bool):
        res = {}
        for b in sorted({r["beta"] for r in rows}):
            rs = [r for r in rows if r["beta"] == b and not r["invalid"]
                  and (keep_person_contact or r["contact_person_s"] == 0)]
            if not rs:
                continue
            cm = ci([r["comfort_mean"] for r in rs])
            tm = ci([r["mean_time_capped_s"] for r in rs])
            succ = sum(r["all_success"] for r in rs)
            res[b] = {"n": len(rs), "all_success": succ, "success_rate": succ / len(rs),
                      "comfort": cm, "time": tm,
                      "below5_share": sum(r["workers_below5"] for r in rs) / max(1, sum(r["workers_met"] for r in rs)),
                      "robot_contact": sum(r["contact_robot_s"] > 0 for r in rs),
                      "person_contact": sum(r["contact_person_s"] > 0 for r in rs),
                      "amr_overlap": sum(r["amr_overlap_ticks"] > 0 for r in rs),
                      "per_amr_success": {k: sum(r.get(f"{k}_success", False) for r in rs) for k in ("AMR1", "AMR2", "AMR3")},
                      "per_amr_time": {k: st.mean(r[f"{k}_time_capped_s"] for r in rs) for k in ("AMR1", "AMR2", "AMR3")},
                      "idle_s": st.mean(r["idle_s"] for r in rs), "ps_s": st.mean(r["protective_stop_s"] for r in rs)}
            res[b]["eligible"] = (res[b]["robot_contact"] == 0 and res[b]["amr_overlap"] == 0
                                  and res[b]["success_rate"] >= 0.875 - 1e-9)
        return res

    def pick(res):
        el = [b for b in sorted(res) if res[b]["eligible"] and res[b]["comfort"][0] is not None]
        if len(el) < 3:
            return {"eligible": el, "knee": el[0] if len(el) == 1 else None, "secondary": None,
                    "note": "fewer than 3 eligible betas: knee undefined"}
        ts = [res[b]["time"][0] for b in el]
        cs = [res[b]["comfort"][0] for b in el]
        nt = [(x - min(ts)) / ((max(ts) - min(ts)) or 1) for x in ts]
        nc = [(x - min(cs)) / ((max(cs) - min(cs)) or 1) for x in cs]
        (x0, y0), (x1, y1) = (nt[0], nc[0]), (nt[-1], nc[-1])
        L = math.hypot(x1 - x0, y1 - y0) or 1
        dist = [abs((y1 - y0) * x - (x1 - x0) * y + x1 * y0 - y1 * x0) / L for x, y in zip(nt, nc)]
        sec = [c - t for c, t in zip(nc, nt)]
        return {"eligible": el, "knee": el[dist.index(max(dist))], "knee_dist": [round(v, 3) for v in dist],
                "secondary": el[sec.index(max(sec))], "norm_time": [round(v, 3) for v in nt],
                "norm_comfort": [round(v, 3) for v in nc]}

    prim, sens = table(False), table(True)
    sel_p, sel_s = pick(prim), pick(sens)
    an = d / "analysis"
    an.mkdir(exist_ok=True)
    keys = sorted({k for r in rows for k in r})
    with (an / "per_trial.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    if encs_all:
        with (an / "per_encounter.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(encs_all[0]))
            w.writeheader()
            w.writerows(encs_all)
    (an / "selection.json").write_text(json.dumps({"radius_m": a.radius, "primary": {str(k): v for k, v in prim.items()},
                                                   "primary_selection": sel_p,
                                                   "sensitivity": {str(k): v for k, v in sens.items()},
                                                   "sensitivity_selection": sel_s}, indent=1, default=str))

    def f2(x):
        return "—" if x is None else f"{x:.2f}"

    def tab(res):
        out = ["| β | n | 세 AMR 모두 성공 | AMR 1 / 2 / 3 성공 | 평균 쾌적 점수 (95 % CI) | 점수 < 5 작업자 비율 | 평균 주행시간 s (95 % CI) | AMR 1 / 2 / 3 시간 s | 사람 접촉 회차 (사람 / AMR이 닫음) | AMR 겹침 | 자격 |",
               "|---|---|---|---|---|---|---|---|---|---|---|"]
        for b, v in res.items():
            c, t = v["comfort"], v["time"]
            pa = " / ".join(str(v["per_amr_success"][k]) for k in ("AMR1", "AMR2", "AMR3"))
            pt = " / ".join(f"{v['per_amr_time'][k]:.1f}" for k in ("AMR1", "AMR2", "AMR3"))
            out.append(f"| {b:.1f} | {v['n']} | {v['all_success']}/{v['n']} | {pa} | {f2(c[0])} ({f2(c[1])}–{f2(c[2])}) | "
                       f"{v['below5_share']:.2f} | {f2(t[0])} ({f2(t[1])}–{f2(t[2])}) | {pt} | "
                       f"{v['person_contact']} / {v['robot_contact']} | {v['amr_overlap']} | {'✔' if v['eligible'] else '✘'} |")
        return out

    L = [f"# Stage 3 β 결과 — {d.name}", "",
         "설계: `docs/STAGE3_DESIGN_KO.md` (데이터 전 고정). 쾌적 점수 = 문헌 기반 예측(Neggers 2022a/b), "
         f"작업자별 최저값의 평균, 만남 반경 {a.radius} m. 주행시간 = 세 AMR 평균, 실패는 120 s로 대체.", "",
         "## 주분석 (보행자가 닿은 회차 제외)", ""] + tab(prim) + [
         "", f"균형 β\\* (knee): **{sel_p.get('knee')}**, 보조(정규화 쾌적 − 정규화 시간 최대): {sel_p.get('secondary')}, "
         f"자격 β: {sel_p.get('eligible')}", "",
         "## 민감도 (모든 회차 포함)", ""] + tab(sens) + [
         "", f"균형 β\\* (knee): **{sel_s.get('knee')}**, 보조: {sel_s.get('secondary')}, 자격 β: {sel_s.get('eligible')}", "",
         "## 회차별", "", "| trial | 세 AMR 성공 | 쾌적 평균 | 만난 작업자 | <5 | 평균 시간 s | AMR 1 / 2 / 3 | 접촉 (사람 / AMR) s |",
         "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if r["invalid"]:
            L.append(f"| {r['trial']} | INVALID | | | | | | |")
            continue
        L.append(f"| {r['trial']} | {r['all_success']} | {f2(r['comfort_mean'])} | {r['workers_met']} | {r['workers_below5']} | "
                 f"{r['mean_time_capped_s']} | {r.get('AMR1_class')} / {r.get('AMR2_class')} / {r.get('AMR3_class')} | "
                 f"{r['contact_person_s']} / {r['contact_robot_s']} |")
    (an / "STAGE3_BETA_RESULTS.md").write_text("\n".join(L) + "\n")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6.5, 5))
        bs = list(prim)
        ax.plot([prim[b]["time"][0] for b in bs], [prim[b]["comfort"][0] for b in bs], "-o", color="#2a6cb8", lw=2)
        for b in bs:
            ax.annotate(f"β {b:.1f}" + ("" if prim[b]["eligible"] else " (x)"),
                        (prim[b]["time"][0], prim[b]["comfort"][0]), textcoords="offset points", xytext=(6, -10), fontsize=9)
        if sel_p.get("knee") is not None:
            k = sel_p["knee"]
            ax.plot([prim[k]["time"][0]], [prim[k]["comfort"][0]], "o", ms=14, mfc="none", mec="#1f2328", mew=1.5)
        ax.set_xlabel("mean AMR travel time, capped (s)")
        ax.set_ylabel("mean worker comfort (predicted, 1-7)")
        ax.set_title("Stage 3: comfort vs navigation (primary)")
        ax.grid(color="#e5e7eb")
        fig.tight_layout()
        fig.savefig(an / "S3_beta_tradeoff.png", dpi=150)
    except Exception as e:  # figure is optional
        print("figure skipped:", e)
    print("\n".join(L[:20]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
