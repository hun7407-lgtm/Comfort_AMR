# quick_lethal_vis_s1011_r1.40_rerun — summary (scripts/quick_s1011_summary.py)

AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2`. Times in s, distances in m. AMR gap = closest Nav2 footprint gap from logged poses (negative = overlap).

| radius | AMR 1 | AMR 2 | AMR 3 | human contact (person / robot closed) s | closest person | Comfort Space penetration (max) | AMR-AMR min gap | comfort deadlock |
|---|---|---|---|---|---|---|---|---|
| 1.4 | SINGLE_HUMAN_COMFORT_BLOCK 12.0 | SUCCESS 14.67 | SUCCESS 18.22 | 0.00 / 0.00 | 1.349 | AMR 1 0.051 (E1, 11.83 s); AMR 2 0.010 (N2, 0.2 s) | AMR 1-AMR 2 3.92 | True |
