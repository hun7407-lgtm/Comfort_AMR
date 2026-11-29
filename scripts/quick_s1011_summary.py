#!/usr/bin/env python3
"""Summarise a quick seed-1011 single-run batch (one launch per Comfort Space radius).

    python3 scripts/quick_s1011_summary.py --dir results/batches/quick_lethal_vis_s1011

Per launch: AMR 1 / AMR 2 / AMR 3 (= AMR1 / a1 / a2) result and failure class
(comfort_core.final_metrics.analyse_trial, unchanged rules), travel time, idle,
human-AMR contact (person-closed / robot-closed), closest person, Comfort Space
penetration against each person's own space, AMR-AMR footprint gap from the logged
poses (Nav2 footprint 0.70 x 0.48 m; negative = overlap; final_metrics has no
such metric). Copies the camera / costmap videos to
<dir>/videos/seed1011_<cond>_{camera,costmap}.mp4 and writes <dir>/SUMMARY.md + .json.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import shutil
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
from comfort_core.final_metrics import analyse_trial  # noqa: E402

LABEL = {"AMR1": "AMR 1", "a1": "AMR 2", "a2": "AMR 3"}


def rect(x, y, yaw, hl=0.35, hw=0.24):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def _pen(A, B):
    m = math.inf
    for P in (A, B):
        for i in range(4):
            (x1, y1), (x2, y2) = P[i], P[(i + 1) % 4]
            nx, ny = y2 - y1, x1 - x2
            n = math.hypot(nx, ny)
            nx, ny = nx / n, ny / n
            pa = [nx * x + ny * y for x, y in A]
            pb = [nx * x + ny * y for x, y in B]
            o = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if o <= 0:
                return 0.0
            m = min(m, o)
    return m


def _segd(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def gap(A, B):
    pen = _pen(A, B)
    if pen > 0:
        return -pen
    return min(min(_segd(p, Q[i], Q[(i + 1) % 4]) for i in range(4)) for P, Q in ((A, B), (B, A)) for p in P)


def amr_gaps(tdir: Path):
    best, overlap_ticks = {}, {}
    for line in (tdir / "trial_log.jsonl").open():
        d = json.loads(line)
        if d.get("ev") != "tick":
            continue
        a = {k: v for k, v in d["amr"].items() if v and v[2] is not None}
        ks = sorted(a)
        for i in range(len(ks)):
            for j in range(i + 1, len(ks)):
                g = gap(rect(*a[ks[i]]), rect(*a[ks[j]]))
                key = f"{LABEL.get(ks[i], ks[i])}-{LABEL.get(ks[j], ks[j])}"
                if key not in best or g < best[key][0]:
                    best[key] = (round(g, 3), d["t"])
                if g < 0:
                    overlap_ticks[key] = overlap_ticks.get(key, 0) + 1
    return best, overlap_ticks


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    a = ap.parse_args()
    d = PROJECT_ROOT / a.dir
    out, vids = [], d / "videos"
    vids.mkdir(exist_ok=True)
    for t in sorted((d / "trials").glob("*")):
        if not (t / "DONE").exists():
            continue
        done = json.loads((t / "DONE").read_text())
        rec = analyse_trial(t)
        cond = t.name.replace("s1011_", "")
        for kind in ("camera", "costmap"):
            src = sorted(glob.glob(str(t / f"*_{kind}.mp4")))
            if src:
                dst = vids / f"seed1011_{cond}_{kind}.mp4"
                if not dst.exists():
                    shutil.copy2(src[-1], dst)
        amr1 = list(csv.DictReader((t / "trials.csv").open()))[-1]
        fleet = {r["robot"]: r for r in csv.DictReader((t / "fleet_trials.csv").open())} \
            if (t / "fleet_trials.csv").exists() else {}
        best, ov = amr_gaps(t)
        row = {"trial": t.name, "result_done": done.get("result"), "attempts": len(done.get("attempts", [])),
               "radius": amr1.get("static_radius"), "comfort_deadlock": rec.get("comfort_deadlock"),
               "amrs": {}, "amr_gap_min_m": best, "amr_overlap_ticks": ov,
               "penetration_max": {}, "videos": sorted(p.name for p in vids.glob(f"seed1011_{cond}_*"))}
        for k, m in rec["amrs"].items():
            src = amr1 if k == "AMR1" else fleet.get(k, {})
            row["amrs"][LABEL.get(k, k)] = {
                "result": m.get("result"), "class": m.get("class"), "detail": m.get("class_detail"),
                "time_s": m.get("travel_time"), "idle_s": m.get("idle_s"),
                "contact_s": m.get("contact_s"),
                "contact_person_s": float(src.get("contact_person_seconds") or src.get("contact_person_s") or 0),
                "contact_robot_s": float(src.get("contact_robot_seconds") or src.get("contact_robot_s") or 0),
                "protective_stop_s": m.get("protective_stop_s"), "min_human_m": m.get("min_human_m"),
                "nav2_abort": m.get("nav2_abort")}
        for e in rec.get("interactions", []):
            k = LABEL.get(e["amr"], e["amr"])
            if e.get("penetration", 0) > row["penetration_max"].get(k, (0,))[0]:
                row["penetration_max"][k] = (e["penetration"], e["human"], round(e.get("intrusion_s", 0), 2))
        out.append(row)
    (d / "SUMMARY.json").write_text(json.dumps(out, indent=1, default=str))
    L = [f"# {d.name} — summary (scripts/quick_s1011_summary.py)", "",
         "AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2`. Times in s, distances in m. AMR gap = closest Nav2 "
         "footprint gap from logged poses (negative = overlap).", "",
         "| radius | AMR 1 | AMR 2 | AMR 3 | human contact (person / robot closed) s | closest person | "
         "Comfort Space penetration (max) | AMR-AMR min gap | comfort deadlock |",
         "|---|---|---|---|---|---|---|---|---|"]
    for r in out:
        am = r["amrs"]
        cell = lambda k: (f"{am[k]['class']} {am[k]['time_s']}" if k in am else "—")
        cp = sum(v["contact_person_s"] for v in am.values())
        cr = sum(v["contact_robot_s"] for v in am.values())
        mh = min((v["min_human_m"] for v in am.values() if v["min_human_m"] is not None), default=None)
        pen = "; ".join(f"{k} {v[0]:.3f} ({v[1]}, {v[2]} s)" for k, v in r["penetration_max"].items()) or "none"
        g = "; ".join(f"{k} {v[0]}" for k, v in sorted(r["amr_gap_min_m"].items(), key=lambda x: x[1][0])[:1])
        L.append(f"| {r['radius']} | {cell('AMR 1')} | {cell('AMR 2')} | {cell('AMR 3')} | {cp:.2f} / {cr:.2f} | "
                 f"{mh} | {pen} | {g} | {r['comfort_deadlock']} |")
    (d / "SUMMARY.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
