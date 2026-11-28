# ETA_REPORT — stage23_900 (generated 2026-11-29 05:09:50 KST)

**Estimate from measured wall-clock time, not a guarantee.** One Isaac Sim worker, trials in sequence.
Hardware: NVIDIA GeForce RTX 5080, 580.173.02; 12th Gen Intel(R) Core(TM) i9-12900.

all runs finished

**MAIN progress 99.9 %** (899/900 valid)

| stage | target | done | valid | invalid | retried | timeouts | remaining | main started | live trials/h |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|
| Stage 2 | 750 | 750 | 750 | 0 | 0 | 0 | 0 | 2026-11-28 00:24 | 43.97 |
| Stage 3 | 150 | 150 | 149 | 1 | 12 | 0 | 1 | 2026-11-28 17:28 | 13.28 |

Measured wall time per launch (all launches so far, pilot + main, every outcome):

| stage | samples | mean s | median s | P25 s | P90 s | min–max s | runner gap median / P90 s | trials/h (mean) |
|---|---:|---:|---:|---:|---:|---|---|---:|
| Stage 2 | 810 | 81.9 | 77.0 | 77.0 | 82.0 | 75–146 | 0.0 / 1.0 | 44.0 |
| Stage 3 | 171 | 268.1 | 241.0 | 239.0 | 327.0 | 202–1103 | 0.0 / 1.0 | 13.4 |

| scenario | Stage 2 MAIN end | Stage 3 MAIN end | all runs (incl. duplicate control) | final analysis |
|---|---|---|---|---|
| optimistic | 2026-11-29 05:24 KST | 2026-11-29 05:24 KST | 2026-11-29 05:24 KST | **2026-11-29 05:54 KST** (0.75 h) |
| central | 2026-11-29 05:24 KST | 2026-11-29 05:24 KST | 2026-11-29 05:24 KST | **2026-11-29 05:54 KST** (0.75 h) |
| conservative | 2026-11-29 05:24 KST | 2026-11-29 05:24 KST | 2026-11-29 05:24 KST | **2026-11-29 05:54 KST** (0.75 h) |

Batches:

| batch | manifest | done | invalid |
|---|---:|---:|---:|
| s2pilot | 60 | 60 | 0 |
| s3pilot | 15 | 15 | 0 |
| s2main | 750 | 750 | 0 |
| s3main | 150 | 150 | 1 |
| s3dup | 6 | 6 | 0 |

Method:

```
wall-clock time is used: every trial's DONE `wall_s` (Isaac Sim start,
ROS 2 bring-up, the run, teardown and data writing, all retries of that trial) and
the gap between one trial's end and the next one's start (runner overhead). One Isaac
Sim worker on one GPU: trials run one after another (no parallelism is assumed).

Per stage, from all of its launches so far (pilot + main, every outcome incl. timeouts):
    optimistic   = P25 wall + median gap        per remaining trial
    central      = mean wall + median gap
    conservative = P90 wall + P90 gap, + 5 % retry / infra margin
Once >= 30 MAIN trials of a stage exist, central also reports the live throughput
(trials/hour over the main run's elapsed wall time). Remaining work is executed in the
campaign order below; a fixed allowance covers freeze / commit / analysis steps.
No sample -> that stage's ETA is NOT computed (stated as such).
```


## Harness-correction re-run (added 2026-11-29, measured)

| batch | launches | started (KST) | finished (KST) | infra retries |
|---|---:|---|---|---:|
| 261127_stage23_900_s3main_rerun | 21 | 2026-11-29 05:16:04 | 2026-11-29 06:46:00 | 1 (s1020_S3_a0.90, did not come up) |
| 261127_stage23_900_s3dup_rerun | 1 | 2026-11-29 06:46:00 | 2026-11-29 06:50:05 | 0 |

All experiment runs ended 2026-11-29 06:50:05 KST (measured, `rerun.log`).
Whole campaign wall-clock: MAIN 2026-11-28 00:24:53 → re-run end 2026-11-29 06:50:05 (30.4 h).
