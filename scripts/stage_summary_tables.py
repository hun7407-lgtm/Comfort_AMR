#!/usr/bin/env python3
"""Per-stage summary tables of the 30-repeat batches: one CSV per stage + one workbook (one sheet per stage).

    python3 scripts/stage_summary_tables.py

Stage 1: results/batches/stage1_upper_x30_s1011 (radius x 30). AMR result = comfort_core.final_metrics
         analyse_trial result (unchanged rules); report labels: SUCCESS -> 성공, DEADLOCK -> Deadlock,
         PLANNING_FAILURE -> 출발 불가 (start pose inside a Comfort Space). Human-AMR contact from
         trials.csv / fleet_trials.csv; AMR-AMR footprint gap from the logged poses
         (scripts/quick_s1011_summary.py amr_gaps).
Stage 2: results/batches/stage2_alpha_x30_r1.40/analysis/scale_trials.csv (scripts/stage2scale_report.py).
         Lower bound = smallest alpha with J@5.0 rate >= 0.80 (STAGE2_DESIGN_RESULTS_KO.md 1.6).
Writes results/summary/stage1_upper_x30.csv, stage2_alpha_x30.csv, stage_results_x30.xlsx.
"""

from __future__ import annotations

import csv
import json
import statistics as st
import sys
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
from comfort_core.final_metrics import analyse_trial  # noqa: E402
from quick_s1011_summary import LABEL, amr_gaps  # noqa: E402

OUT = ROOT / "results" / "summary"
KO = {"SUCCESS": "성공", "DEADLOCK": "Deadlock", "PLANNING_FAILURE": "출발 불가"}
AMRS = ("AMR 1", "AMR 2", "AMR 3")
CTX = {"EN-R": "작업 중 (station_engaged)", "ST-F": "정지 (stationary)", "MV-S": "이동 중 (moving)"}


def cell(c: Counter) -> str:
    order = ["SUCCESS", "DEADLOCK", "PLANNING_FAILURE"]
    keys = order + sorted(k for k in c if k not in order)
    return ", ".join(f"{KO.get(k, k)} {c[k]}" for k in keys if c[k])


def stage1():
    D = ROOT / "results/batches/stage1_upper_x30_s1011/trials"
    agg = defaultdict(lambda: {"n": 0, "res": defaultdict(Counter), "t": defaultdict(list), "cp": 0.0, "cr": 0.0,
                               "nc": 0, "gap": [], "ov": 0, "retry": 0})
    for t in sorted(D.glob("s1011_r*")):
        if not (t / "DONE").exists():
            continue
        r = float(t.name.split("_")[1][1:])
        a = agg[r]
        a["n"] += 1
        a["retry"] += max(0, len(json.loads((t / "DONE").read_text()).get("attempts", [])) - 1)
        rec = analyse_trial(t)
        amr1 = list(csv.DictReader((t / "trials.csv").open()))[-1]
        fl = {x["robot"]: x for x in csv.DictReader((t / "fleet_trials.csv").open())} \
            if (t / "fleet_trials.csv").exists() else {}
        c = 0.0
        for k, m in rec["amrs"].items():
            L = LABEL.get(k, k)
            a["res"][L][m.get("result")] += 1
            if m.get("result") == "SUCCESS" and m.get("travel_time"):
                a["t"][L].append(float(m["travel_time"]))
            s = amr1 if k == "AMR1" else fl.get(k, {})
            cp = float(s.get("contact_person_seconds") or s.get("contact_person_s") or 0)
            cr = float(s.get("contact_robot_seconds") or s.get("contact_robot_s") or 0)
            a["cp"] += cp
            a["cr"] += cr
            c += cp + cr
        a["nc"] += c > 0
        best, ov = amr_gaps(t)
        if best:
            a["gap"].append(min(v[0] for v in best.values()))
        a["ov"] += sum(ov.values()) > 0
    hdr = ["반경 (m)", "실행 수", "AMR 1", "AMR 2", "AMR 3"]
    for L in AMRS:
        hdr += [f"{L} 성공", f"{L} Deadlock", f"{L} 출발 불가", f"{L} 주행 시간 평균 (s)", f"{L} 주행 시간 표준편차 (s)"]
    hdr += ["사람–AMR 접촉 실행 수", "사람이 다가온 접촉 합 (s)", "AMR이 다가간 접촉 합 (s)",
            "AMR–AMR 최소 footprint 간격 (m)", "AMR–AMR footprint 겹침 실행 수", "인프라 재시도 수"]
    rows = []
    for r, a in sorted(agg.items()):
        row = [r, a["n"]] + [cell(a["res"][L]) for L in AMRS]
        for L in AMRS:
            tt = a["t"][L]
            row += [a["res"][L]["SUCCESS"], a["res"][L]["DEADLOCK"], a["res"][L]["PLANNING_FAILURE"],
                    round(st.mean(tt), 1) if tt else "", round(st.pstdev(tt), 1) if tt else ""]
        row += [a["nc"], round(a["cp"], 2), round(a["cr"], 2), min(a["gap"]) if a["gap"] else "", a["ov"], a["retry"]]
        rows.append(row)
    return hdr, rows


def stage2():
    f = ROOT / "results/batches/stage2_alpha_x30_r1.40/analysis/scale_trials.csv"
    cells = defaultdict(list)
    for r in csv.DictReader(f.open()):
        if r["excluded_infra"] == "True":
            continue
        cells[(r["scenario"], round(float(r["alpha"]), 1))].append(r)
    hdr = ["상태 (시나리오)", "계수 (α×10)", "α", "실행 수", "통과 (J@5.0)", "통과율", "하한",
           "완주", "사람–AMR 접촉", "AMR이 다가간 접촉", "예측 Comfort 점수 5.0 미만", "예측 Comfort 점수 평균",
           "주행 시간 평균 (s)"]
    rows = []
    for ctx in CTX:
        al = sorted(a for c, a in cells if c == ctx)
        passing = [a for a in al if sum(x["J@5.0"] == "1" for x in cells[(ctx, a)]) / len(cells[(ctx, a)]) >= 0.8 - 1e-9]
        star = min(passing) if passing else None
        for a in al:
            v = cells[(ctx, a)]
            pc = [float(x["predicted_comfort_at_closest"]) for x in v if x["predicted_comfort_at_closest"]]
            tt = [float(x["travel_time_s"]) for x in v if x["completed"] == "True" and x["travel_time_s"]]
            rows.append([f"{CTX[ctx]} ({ctx})", round(a * 10), a, len(v), sum(x["J@5.0"] == "1" for x in v), None,
                         "하한" if a == star else "", sum(x["completed"] == "True" for x in v),
                         sum(x["contact"] == "True" for x in v), sum(x["contact_robot_closed"] == "True" for x in v),
                         sum(1 for x in v if x["predicted_comfort_at_closest"] and float(x["predicted_comfort_at_closest"]) < 5.0),
                         round(st.mean(pc), 2) if pc else "", round(st.mean(tt), 1) if tt else ""])
    return hdr, rows


def write_csv(path, hdr, rows, rate_col=None):
    with path.open("w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(hdr)
        for r in rows:
            r = list(r)
            if rate_col is not None:
                r[rate_col] = round(r[rate_col - 2] and r[rate_col - 1] / r[rate_col - 2], 3)
            w.writerow(r)


def write_xlsx(path, sheets):
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
    from openpyxl.utils import get_column_letter
    wb = Workbook()
    wb.remove(wb.active)
    thin = Side(style="thin", color="BFBFBF")
    for name, title, notes, hdr, rows, rate_col in sheets:
        ws = wb.create_sheet(name)
        ws["A1"] = title
        ws["A1"].font = Font(name="Arial", bold=True, size=12)
        for i, n in enumerate(notes):
            ws.cell(row=2 + i, column=1, value=n).font = Font(name="Arial", size=9, color="595959")
        h = 3 + len(notes)
        for j, v in enumerate(hdr, 1):
            c = ws.cell(row=h, column=j, value=v)
            c.font = Font(name="Arial", bold=True, color="FFFFFF")
            c.fill = PatternFill("solid", fgColor="404040")
            c.alignment = Alignment(wrap_text=True, vertical="center", horizontal="center")
            c.border = Border(top=thin, bottom=thin, left=thin, right=thin)
        ws.row_dimensions[h].height = 45
        for i, r in enumerate(rows, h + 1):
            for j, v in enumerate(r, 1):
                c = ws.cell(row=i, column=j, value=v)
                c.font = Font(name="Arial")
                c.border = Border(top=thin, bottom=thin, left=thin, right=thin)
                c.alignment = Alignment(vertical="center", wrap_text=isinstance(v, str))
            if rate_col is not None:
                n, k = get_column_letter(rate_col - 1), get_column_letter(rate_col)
                c = ws.cell(row=i, column=rate_col + 1, value=f"=IF({n}{i}=0,\"\",{k}{i}/{n}{i})")
                c.number_format = "0%"
                c.font = Font(name="Arial")
                c.border = Border(top=thin, bottom=thin, left=thin, right=thin)
            if name == "Stage 2" and r[6] == "하한":
                for j in range(1, len(r) + 1):
                    ws.cell(row=i, column=j).fill = PatternFill("solid", fgColor="FFF2CC")
                    ws.cell(row=i, column=j).font = Font(name="Arial", bold=True)
        for j, v in enumerate(hdr, 1):
            w = max([len(str(v)) * 0.9] + [len(str(r[j - 1])) * (1.6 if isinstance(r[j - 1], str) else 1.1) for r in rows])
            ws.column_dimensions[get_column_letter(j)].width = min(max(9, w + 2), 34)
        ws.freeze_panes = ws.cell(row=h + 1, column=2)
    wb.save(path)


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    h1, r1 = stage1()
    h2, r2 = stage2()
    write_csv(OUT / "stage1_upper_x30.csv", h1, r1)
    write_csv(OUT / "stage2_alpha_x30.csv", h2, r2, rate_col=5)
    write_xlsx(OUT / "stage_results_x30.xlsx", [
        ("Stage 1", "Stage 1 — Comfort Space 상한 (seed 1011, 반경당 30회)",
         ["static 원형 Comfort Space, 통과 불가(100), AMR 상호 인지, Nav2-only(NavFn + DWB). 사람 8명 모두 정지.",
          "출발 불가 = AMR 1 출발 위치가 작업자 Comfort Space 안(작업자에서 1.353 m). 상한 판단은 통로 폐쇄 Deadlock(AMR 2·3) 기준.",
          "데이터: results/batches/stage1_upper_x30_s1011 (생성: scripts/stage_summary_tables.py)"], h1, r1, None),
        ("Stage 2", "Stage 2 — 상태별 하한 (1.4 m 템플릿 × α, 조건당 30회)",
         ["통과(J@5.0) = 완주 ∧ 사람–AMR 접촉 없음 ∧ 의도한 측면·구역·상태 ∧ 예측 Comfort 점수 ≥ 5.0.",
          "하한 = 통과율 ≥ 80 %인 가장 작은 계수 (STAGE2_DESIGN_RESULTS_KO.md 1.6, 변경 없음). 인프라 실패 실행은 제외.",
          "데이터: results/batches/stage2_alpha_x30_r1.40/analysis/scale_trials.csv (생성: scripts/stage_summary_tables.py)"],
         h2, r2, 5),
    ])
    print(OUT)
    return 0


if __name__ == "__main__":
    sys.exit(main())
