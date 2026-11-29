# quick_lethal_vis_shift_s1011 — summary (scripts/quick_s1011_summary.py)

AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2`. Times in s, distances in m. AMR gap = closest Nav2 footprint gap from logged poses (negative = overlap).

| radius | AMR 1 | AMR 2 | AMR 3 | human contact (person / robot closed) s | closest person | Comfort Space penetration (max) | AMR-AMR min gap | comfort deadlock |
|---|---|---|---|---|---|---|---|---|
| 0.8 | NAV2_ABORT 11.95 | SUCCESS_IDLE 20.95 | SUCCESS_IDLE 22.95 | 0.40 / 0.00 | 0.21 | AMR 1 0.153 (N3, 0.4 s); AMR 2 0.210 (N3, 1.02 s); AMR 3 0.590 (E2, 2.05 s) | AMR 1-AMR 2 2.191 | False |
