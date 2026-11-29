# quick_lethal_vis_wait1_shift_s1011 — summary (scripts/quick_s1011_summary.py)

AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2`. Times in s, distances in m. AMR gap = closest Nav2 footprint gap from logged poses (negative = overlap).

| radius | AMR 1 | AMR 2 | AMR 3 | human contact (person / robot closed) s | closest person | Comfort Space penetration (max) | AMR-AMR min gap | comfort deadlock |
|---|---|---|---|---|---|---|---|---|
| 0.8 | NAV2_ABORT 24.18 | SUCCESS_IDLE 17.1 | SUCCESS_IDLE 18.88 | 1.02 / 0.00 | 0.21 | AMR 1 0.553 (N3, 2.02 s); AMR 2 0.229 (N3, 1.22 s); AMR 3 0.590 (E2, 2.0 s) | AMR 1-AMR 2 3.202 | False |
| 1.0 | NAV2_ABORT 21.33 | SUCCESS_IDLE 17.52 | NAV2_ABORT 13.05 | 0.80 / 0.00 | 0.191 | AMR 1 0.571 (E1, 2.2 s); AMR 2 0.477 (N3, 2.42 s); AMR 3 0.809 (E2, 3.6 s) | AMR 1-AMR 2 3.103 | False |
| 1.2 | NAV2_ABORT 17.7 | SUCCESS_IDLE 17.72 | SUCCESS_IDLE 25.87 | 2.65 / 0.00 | 0.201 | AMR 1 0.955 (E1, 3.0 s); AMR 2 0.621 (N3, 3.02 s); AMR 3 0.999 (E2, 5.4 s) | AMR 1-AMR 2 3.549 | False |
| 1.4 | NAV2_ABORT 5.85 | SUCCESS_IDLE 18.4 | SUCCESS_IDLE 25.4 | 1.60 / 0.00 | 0.198 | AMR 1 0.051 (E1, 5.8 s); AMR 2 0.744 (N3, 3.4 s); AMR 3 1.202 (S1, 4.8 s) | AMR 1-AMR 2 3.912 | False |
| 1.6 | NAV2_ABORT 0.0 | NAV2_ABORT 7.9 | NAV2_ABORT 5.2 | 0.30 / 0.00 | 1.36 | AMR 1 0.240 (E1, 0.0 s) | AMR 1-AMR 2 3.458 | False |
