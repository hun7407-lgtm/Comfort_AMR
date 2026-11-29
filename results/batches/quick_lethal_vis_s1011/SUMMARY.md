# quick_lethal_vis_s1011 — summary (scripts/quick_s1011_summary.py)

AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2`. Times in s, distances in m. AMR gap = closest Nav2 footprint gap from logged poses (negative = overlap).

| radius | AMR 1 | AMR 2 | AMR 3 | human contact (person / robot closed) s | closest person | Comfort Space penetration (max) | AMR-AMR min gap | comfort deadlock |
|---|---|---|---|---|---|---|---|---|
| 0.8 | SUCCESS 41.03 | SUCCESS 14.63 | SUCCESS 17.2 | 0.00 / 0.00 | 0.928 | none | AMR 1-AMR 2 0.743 | False |
| 1.0 | SUCCESS 42.33 | SUCCESS 14.6 | SUCCESS 17.3 | 0.00 / 0.00 | 1.108 | none | AMR 1-AMR 2 0.533 | False |
| 1.2 | SUCCESS 44.92 | SUCCESS 14.68 | SUCCESS 17.33 | 0.00 / 0.00 | 1.284 | none | AMR 1-AMR 2 0.399 | False |
| 1.4 | SINGLE_HUMAN_COMFORT_BLOCK 12.0 | SUCCESS 14.52 | SINGLE_HUMAN_COMFORT_BLOCK 22.38 | 0.00 / 0.30 | 0.173 | AMR 1 0.051 (E1, 11.65 s); AMR 2 0.012 (N2, 0.2 s); AMR 3 1.227 (S1, 11.38 s) | AMR 1-AMR 2 3.931 | True |
| 1.6 | NAV2_ABORT 0.0 | UNKNOWN 12.02 | UNKNOWN 12.02 | 0.00 / 0.00 | 1.907 | none | AMR 1-AMR 2 3.616 | False |
