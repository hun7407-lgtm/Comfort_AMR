# STAGE 3 RESULTS — stage23_900 s3main

> 8 people / 3 Nav2 AMRs, five policies on the same seeds. Predicted comfort = literature curve at the ACTUAL closest distance / bearing / state per encounter (not a subjective rating). One global alpha across states with state-specific template ratios -- this does NOT test separately optimised state-wise alphas.

Launches 150; valid 150; infra-excluded 0. Encounter = (AMR, person) with min d_cc < 1.5 m during that AMR's mission.

| case | policy | n | nav | safe nav | joint@5.0 (95 % CI) | joint@4.5 | joint@5.5 | contact | AMR completion | comfort DL | robot block | Nav2 abort | PS trials | med time succ s | med time capped s | med path m | med replans | med idle s | coverage | med C | P10 C |
|---|---|---:|---|---|---|---|---|---|---|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| C1 | B2_r0.950 | 30 | 27/30 (0.74–0.97) | 20/30 (0.49–0.81) | 19/30 (0.46–0.78) | 20/30 | 18/30 | 9/30 (0.17–0.48) | 87/90 | 0 | 0 | 1 | 5 | 41.35 | 41.37 | 43.424 | 0.0 | 0.62 | 1.0 | 5.5815 | 5.4359 |
| C2 | S3_a0.60 | 30 | 29/30 (0.83–0.99) | 21/30 (0.52–0.83) | 18/30 (0.42–0.75) | 21/30 | 0/30 | 9/30 (0.17–0.48) | 89/90 | 0 | 0 | 0 | 8 | 41.28 | 41.29 | 42.948 | 0.0 | 0.62 | 1.0 | 5.1985 | 4.695 |
| C3 | S3_a0.70 | 30 | 29/30 (0.83–0.99) | 21/30 (0.52–0.83) | 21/30 (0.52–0.83) | 21/30 | 0/30 | 9/30 (0.17–0.48) | 89/90 | 0 | 0 | 1 | 8 | 41.25 | 41.25 | 42.99 | 0.0 | 0.6 | 1.0 | 5.266 | 4.6302 |
| C4 | S3_a0.80 | 30 | 29/30 (0.83–0.99) | 21/30 (0.52–0.83) | 21/30 (0.52–0.83) | 21/30 | 0/30 | 9/30 (0.17–0.48) | 89/90 | 0 | 0 | 0 | 7 | 41.42 | 41.435 | 43.101 | 0.0 | 0.62 | 1.0 | 5.3795 | 4.7652 |
| C5 | S3_a0.90 | 30 | 27/30 (0.74–0.97) | 18/30 (0.42–0.75) | 18/30 (0.42–0.75) | 18/30 | 0/30 | 12/30 (0.25–0.58) | 86/90 | 0 | 0 | 1 | 8 | 41.3 | 41.35 | 43.132 | 0.0 | 0.62 | 1.0 | 5.451 | 4.0788 |

Primary categories @5.0:

| policy | JOINT_PASS | FAIL_NAV | FAIL_CONTACT | NOT_SCORABLE | FAIL_COMFORT |
|---|---:|---:|---:|---:|---:|
| B2_r0.950 | 19 | 3 | 7 | 0 | 1 |
| S3_a0.60 | 18 | 1 | 8 | 0 | 3 |
| S3_a0.70 | 21 | 1 | 8 | 0 | 0 |
| S3_a0.80 | 21 | 1 | 8 | 0 | 0 |
| S3_a0.90 | 18 | 2 | 10 | 0 | 0 |

Per state (scorable encounters):

| policy | state | n | med d_cc | med C | P10 C | C >= 5.0 |
|---|---|---:|---:|---:|---:|---|
| B2_r0.950 | stationary | 21 | 1.3075 | 6.55 | 6.543 | 21/21 (0.85–1.00) |
| B2_r0.950 | station_engaged | 78 | 1.3466 | 5.5735 | 5.565 | 78/78 (0.95–1.00) |
| B2_r0.950 | moving | 35 | 0.8107 | 5.648 | 3.5646 | 23/35 (0.49–0.79) |
| S3_a0.60 | stationary | 22 | 0.9124 | 5.9565 | 5.8587 | 22/22 (0.85–1.00) |
| S3_a0.60 | station_engaged | 50 | 0.8208 | 5.074 | 5.0453 | 50/50 (0.93–1.00) |
| S3_a0.60 | moving | 36 | 0.7449 | 5.33 | 3.5125 | 21/36 (0.42–0.73) |
| S3_a0.70 | stationary | 22 | 0.9456 | 6.053 | 5.8153 | 22/22 (0.85–1.00) |
| S3_a0.70 | station_engaged | 51 | 0.8791 | 5.215 | 5.189 | 51/51 (0.93–1.00) |
| S3_a0.70 | moving | 36 | 0.7557 | 5.3865 | 3.332 | 24/36 (0.50–0.80) |
| S3_a0.80 | stationary | 22 | 0.9534 | 6.074 | 6.0282 | 22/22 (0.85–1.00) |
| S3_a0.80 | station_engaged | 51 | 0.9539 | 5.349 | 5.323 | 51/51 (0.93–1.00) |
| S3_a0.80 | moving | 35 | 0.7394 | 5.301 | 3.6502 | 22/35 (0.46–0.77) |
| S3_a0.90 | stationary | 21 | 1.0074 | 6.206 | 6.174 | 21/21 (0.85–1.00) |
| S3_a0.90 | station_engaged | 51 | 1.023 | 5.433 | 5.408 | 51/51 (0.93–1.00) |
| S3_a0.90 | moving | 36 | 0.7504 | 5.3585 | 3.366 | 20/36 (0.40–0.70) |

Joint @5.0 per family:

| policy | NOMINAL | BOTTLENECK | CROSSING |
|---|---|---|---|
| B2_r0.950 | 3/10 (0.11–0.60) | 10/10 (0.72–1.00) | 6/10 (0.31–0.83) |
| S3_a0.60 | 4/10 (0.17–0.69) | 10/10 (0.72–1.00) | 4/10 (0.17–0.69) |
| S3_a0.70 | 4/10 (0.17–0.69) | 10/10 (0.72–1.00) | 7/10 (0.40–0.89) |
| S3_a0.80 | 4/10 (0.17–0.69) | 10/10 (0.72–1.00) | 7/10 (0.40–0.89) |
| S3_a0.90 | 4/10 (0.17–0.69) | 10/10 (0.72–1.00) | 4/10 (0.17–0.69) |

## Selection (rule fixed before the data)

```
Eligible policy: contact trials <= 1/30, nav completion (all 3 AMRs) >= 0.80, primary joint
>= 0.80, encounter scoring coverage >= 0.90. None eligible -> NO_ACCEPTABLE_SCALE.
Among eligible: highest observed joint is the reference; every other eligible policy is
compared with it by exact paired McNemar (Holm over the comparisons). Policies not
significantly worse (adjusted p >= 0.05) form the top set; the top set's Pareto front on
(joint, nav, median capped system time) is reported; tie-break = smallest median capped
system time (failures capped at the run limit). All comparisons are exploratory at n = 30.
```

Eligible: none. **Decision: NO_ACCEPTABLE_SCALE**

| vs best | best only | other only | pairs | p | p (Holm) |
|---|---:|---:|---:|---:|---:|

### SECONDARY sensitivity (declared before the main data): robot-closed contact only

Scripted people never avoid the AMR (configs/common.yaml `avoid_robot: false`), so a person can walk into an AMR that has already stopped. The PRIMARY endpoint counts every human-AMR contact; this secondary analysis repeats the same rule counting only contacts the AMR closed. It does not replace the primary decision.

| policy | contact (all) | contact (robot-closed) | joint@5.0 primary | joint@5.0 robot-closed |
|---|---|---|---|---|
| B2_r0.950 | 9/30 (0.17–0.48) | 0/30 (0.00–0.11) | 19/30 (0.46–0.78) | 19/30 (0.46–0.78) |
| S3_a0.60 | 9/30 (0.17–0.48) | 1/30 (0.01–0.17) | 18/30 (0.42–0.75) | 18/30 (0.42–0.75) |
| S3_a0.70 | 9/30 (0.17–0.48) | 1/30 (0.01–0.17) | 21/30 (0.52–0.83) | 21/30 (0.52–0.83) |
| S3_a0.80 | 9/30 (0.17–0.48) | 0/30 (0.00–0.11) | 21/30 (0.52–0.83) | 21/30 (0.52–0.83) |
| S3_a0.90 | 12/30 (0.25–0.58) | 1/30 (0.01–0.17) | 18/30 (0.42–0.75) | 18/30 (0.42–0.75) |

Secondary eligible: none. Secondary decision: NO_ACCEPTABLE_SCALE

### Harness correction: launches re-run after the progress-yardstick fix

21 launches (s1011_S3_a0.70, s1012_S3_a0.80, s1012_S3_a0.90, s1013_S3_a0.80, s1013_S3_a0.90, s1014_B2_r0.950, s1014_S3_a0.60, s1014_S3_a0.70, s1014_S3_a0.90, s1016_S3_a0.90, s1017_S3_a0.70, s1017_S3_a0.90, s1018_S3_a0.60, s1018_S3_a0.70, s1018_S3_a0.90, s1019_B2_r0.950, s1019_S3_a0.70, s1019_S3_a0.80, s1020_B2_r0.950, s1020_S3_a0.80, s1020_S3_a0.90) were cancelled at 12.0 s by the harness while AMR1 was driving (first progress tick before the first /plan; see docs/STAGE23_900_RUN_LOG.md). They are replaced by their re-run with the fixed harness (selected by a mechanical signature, every policy). Uncorrected (originals counted as navigation failures):

| policy | nav | joint@5.0 | contact |
|---|---|---|---|
| B2_r0.950 | 0.8 | 0.5333 | 9 |
| S3_a0.60 | 0.9 | 0.5333 | 9 |
| S3_a0.70 | 0.8 | 0.5333 | 9 |
| S3_a0.80 | 0.8333 | 0.5667 | 9 |
| S3_a0.90 | 0.6667 | 0.3667 | 12 |

Uncorrected decision: NO_ACCEPTABLE_SCALE (eligible none).

### Sensitivity: launches that diverged after a human-AMR contact

s1026_S3_a0.90: the simulator marked the launch INVALID (physics diverged) after a logged human-AMR contact. PRIMARY keeps them as contact + navigation failure (a contact is never hidden). Excluding them instead: eligible none, decision NO_ACCEPTABLE_SCALE.


Paired vs B2 (exploratory): joint McNemar, nav McNemar, bootstrap median capped-time difference:

| policy | pairs | joint B2-only / policy-only | p (Holm) | nav B2-only / policy-only | p | Δ capped time s (95 % CI) |
|---|---:|---|---:|---|---:|---|
| S3_a0.60 | 30 | 3 / 2 | 1.0 | 0 / 2 | 0.5 | 0.0 [-0.1, 0.12] |
| S3_a0.70 | 30 | 2 / 4 | 1.0 | 1 / 3 | 0.625 | -0.02 [-0.16, 0.17] |
| S3_a0.80 | 30 | 2 / 4 | 1.0 | 0 / 2 | 0.5 | 0.07 [-0.1, 0.27] |
| S3_a0.90 | 30 | 3 / 2 | 1.0 | 1 / 1 | 1.0 | 0.0 [-0.22, 0.12] |

## Duplicate-control diagnostic (outside the 150; same seed + same B2 config repeated)

| seed | runs | nav | joint@5.0 | capped time s | disagree (nav / joint) |
|---|---:|---|---|---|---|
| 2001 | 3 | [True, True, True] | [False, False, False] | [41.33, 41.15, 41.18] | False / False |
| 2002 | 3 | [True, True, True] | [True, True, True] | [41.22, 41.42, 41.2] | False / False |
| 2003 | 3 | [True, True, True] | [True, True, True] | [41.98, 42.05, 41.68] | False / False |

Figures: `figures/S3_rates.png`, `figures/S3_time_path_comfort.png`, `figures/S3_pareto.png`.

