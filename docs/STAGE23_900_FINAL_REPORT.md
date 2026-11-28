# STAGE23_900 FINAL REPORT — Nav2-only Stage 2 (750) + Stage 3 (150)

Protocol: `docs/FINAL_STAGE2_STAGE3_NAV2_ONLY_PROTOCOL_20261127.md`; run log: `docs/STAGE23_900_RUN_LOG.md`;
ETA / measured times: `results/batches/261127_stage23_900_status/ETA_REPORT.md`. Written 2026-11-29 from the
committed data only (Stage 2 commit 7d74235, Stage 3 commit bf9d40e).

> Predicted comfort C = Neggers 2022 comfort–distance curves evaluated at the ACTUAL closest centre distance,
> bearing and person state of each encounter. It is not a measurement of anyone's comfort and the distances below
> are not experimentally validated comfort distances. R_ref = 0.95 m (earlier Nav2-only Stage 1 check, seeds 1–10)
> is used as a reference size, not as a confirmed upper bound.

## 1. Design (frozen before the MAIN data)

| item | value |
|---|---|
| control | `control.mode: nav2_only` for every AMR: Nav2 controller → `cmd_vel_safe` → collision_monitor → `cmd_vel`; no comfort_gate, yield, evade, backoff or off-lane recovery. Nav2, DWB and MPPI are unmodified |
| physical safety layer | collision_monitor and the costmap safety settings (buffer 0.10, mask 98) identical in every condition; never scaled with α |
| Comfort Space | uniform scale E(α) = α · E(1); E(1) state templates (front / side / rear, m): engaged 0.95 / 0.8312 / 0.7125, stationary 0.7238 / 0.8143 / 0.95, moving 0.95 / 0.7125 / 0.7125 |
| Stage 2 | 5 contexts (ST-F, ST-S, ST-R, EN-R: corridor width 2.6 m; MV-P: width 3.0 m, lane gap 0.4 m, frozen UNIDENTIFIABLE_GEOMETRY by the pilot) × α 0.50 / 0.60 / 0.70 / 0.80 / 0.90 × 30 = **750** |
| Stage 3 | 8 people / 3 AMRs, families NOMINAL / BOTTLENECK / CROSSING (10 seeds each, seeds 1001–1030); B2 circle 0.95 m + α 0.60 / 0.70 / 0.80 / 0.90 on the same seeds = **150** |
| diagnostics outside the 900 | pilots (s2pilot, s3pilot 15), duplicate control (seeds 2001–2003, B2, 2 extra runs each, + the pilot run) |
| Stage 2 pass | completed ∧ no contact ∧ correct side / sector / state ∧ C ≥ C\* (C\* = 5.0; sensitivity 4.5, 5.5) |
| Stage 3 primary joint | all 3 AMRs succeed ∧ no human–AMR contact (person-closed or robot-closed) ∧ ≥ 1 encounter, all scorable ∧ C ≥ 5.0 |
| Stage 3 winner rule | eligible: contact ≤ 1/30, nav ≥ 0.80, joint ≥ 0.80, coverage ≥ 0.90; none → NO_ACCEPTABLE_SCALE; else McNemar (Holm) vs best → Pareto (joint, nav, median capped time) → smallest capped time |
| declared before MAIN | secondary sensitivity counting only robot-closed contact (scripted people never avoid the AMR, `configs/common.yaml avoid_robot: false`) |

Hashes (commit 1f0f36a, before the first MAIN launch at 2026-11-28 00:24:53 KST): s2main manifest 76eeb062b9be4298,
s3main 82c1e3bba664ba49, s3dup 3d9ef1007f467238, config cd654c19b78810dc.

## 2. Execution (measured)

| batch | launches | valid | infra retries | notes |
|---|---:|---:|---:|---|
| s2main | 750 | 750 | 0 | 2026-11-28 00:24:53 → 17:28:20 KST (17.06 h, 44.0 trials/h) |
| s3main | 150 | 150 (1 INVALID kept as contact + nav failure) | 11 launches | 17:28:20 → 2026-11-29 04:45:56 |
| s3dup | 6 | 6 | 0 | → 05:09:50 |
| s3main_rerun | 21 | 21 | 1 | harness correction, 05:16:04 → 06:46:00 |
| s3dup_rerun | 1 | 1 | 0 | → 06:50:05 |

**All experiment runs ended 2026-11-29 06:50:05 KST (measured).**

Deviations:

- **Harness race (measurement code, not Nav2).** In `scripts/nav2_goal.py`, when the first progress tick ran before the first `/plan`, the stall reference was seeded with the straight-line distance (≈ 14.9 m) instead of the route (≈ 25.6 m), so AMR1 was cancelled at 12.0 s while driving. It mattered only in BOTTLENECK, where no walker resets the stall clock: 21 MAIN launches (B2 4, α0.60 2, α0.70 5, α0.80 4, α0.90 8) and s2002_B2_dup1.
  - Fixed in 1da91db.
  - The affected launches were selected by a mechanical signature over every policy (`scripts/final_stage23_900_rerun.py`) and re-run into new batches. The originals are untouched.
  - 22/22 re-runs succeeded, and none matches the signature.
  - PRIMARY = originals with these launches replaced; the uncorrected screen is reported (`per_trial_uncorrected.csv`).
- **s1026_S3_a0.90.** The physics diverged right after walker E1 walked into AMR1 (0.72 s contact). It is kept as contact + navigation failure; a sensitivity analysis excludes it.
- **Infra retries.** "did not activate" / "no odometry" / "did not come up" failures were retried at most twice and always ran on a later attempt. The `/dev/shm` Fast DDS zombie cleanup is logged, but it is not proven to be the cause.

## 3. Stage 2 results (750 launches)

Source: `results/batches/261127_stage23_900_s2main/analysis/STAGE2_RESULTS.md`.

| context | status @5.0 | α\* | joint@5.0 by α 0.50 / 0.60 / 0.70 / 0.80 / 0.90 | med d_cc 0.50 → 0.90 m | med C 0.50 → 0.90 | contact (robot-closed) |
|---|---|---|---|---|---|---|
| ST-F | FLOOR_LIMITED_BOUND_NOT_OBSERVED | — (0.50 passes) | 30 / 30 / 30 / 30 / 30 | 0.762 → 1.049 | 5.35 → 6.29 | 0 |
| ST-S | FLOOR_LIMITED_BOUND_NOT_OBSERVED | — | 30 / 30 / 30 / 30 / 30 | 0.801 → 1.151 | 5.19 → 6.15 | 0 |
| ST-R | FLOOR_LIMITED_BOUND_NOT_OBSERVED | — | 30 / 30 / 30 / 30 / 30 | 0.877 → 1.270 | 5.21 → 5.56 | 0 |
| EN-R | **IDENTIFIED_BRACKET** | **0.60** | 0 / 30 / 30 / 30 / 30 | 0.746 → 1.050 | 4.84 → 5.46 | 0 |
| MV-P | UNIDENTIFIABLE_GEOMETRY | — | 0 / 0 / 0 / 0 / 0 | 0.494 → 0.577 (response 0.083) | 3.65 → 4.28 | 28 / 27 / 28 / 26 / 23 (all 0 robot-closed) |

Navigation was 30/30 in all 25 cells. Comfort deadlock 0, terminal protective stop 0. Median travel time was 15.9–16.5 s and median path 9.80–9.97 m (MV-P 10.80–10.87 m), flat in α.

At C\* = 5.5, ST-F and ST-S bracket at 0.60 and ST-R at 0.80; EN-R has no feasible α in the tested range.

## 4. Stage 3 results (150 launches, corrected)

Source: `results/batches/261127_stage23_900_s3main/analysis/STAGE3_RESULTS.md`, `stage3_selection.json`, figures `S3_rates.png`, `S3_pareto.png`, `S3_time_path_comfort.png`.

| policy | nav (all 3 AMRs) | joint@5.0 (95 % CI) | joint@4.5 | joint@5.5 | contact trials (robot-closed) | PS trials (Σ s) | comfort deadlock | med capped time s | med AMR1 path m | med C (P10) |
|---|---|---|---|---|---|---|---|---:|---:|---|
| B2 0.95 | 27/30 | 19/30 (0.46–0.78) | 20 | 18 | 9 (0) | 5 (8.0) | 0 | 41.37 | 26.72 | 5.58 (5.44) |
| α 0.60 | 29/30 | 18/30 (0.42–0.75) | 21 | 0 | 9 (1) | 8 (10.3) | 0 | 41.29 | 26.45 | 5.20 (4.70) |
| α 0.70 | 29/30 | 21/30 (0.52–0.83) | 21 | 0 | 9 (1) | 8 (6.8) | 0 | 41.25 | 26.48 | 5.27 (4.63) |
| α 0.80 | 29/30 | 21/30 (0.52–0.83) | 21 | 0 | 9 (0) | 7 (6.8) | 0 | 41.44 | 26.53 | 5.38 (4.77) |
| α 0.90 | 27/30 | 18/30 (0.42–0.75) | 18 | 0 | 12 (1) | 8 (72.4) | 0 | 41.35 | 26.55 | 5.45 (4.08) |

**Decision (frozen rule): NO_ACCEPTABLE_SCALE.** No policy meets contact ≤ 1/30. The same decision comes from:

- the secondary analysis that counts robot-closed contact only (joint stays below 0.80);
- the analysis excluding the diverged launch;
- the uncorrected (pre-re-run) screen.

Paired vs B2 (exploratory):

| comparison | joint B2-only / α-only | Holm p | nav McNemar p | Δ median capped time |
|---|---|---|---|---|
| α 0.60 | 3 / 2 | 1.0 | 0.5 | within [−0.22, 0.27] s |
| α 0.70 | 2 / 4 | 1.0 | 0.625 | within [−0.22, 0.27] s |
| α 0.80 | 2 / 4 | 1.0 | 0.5 | within [−0.22, 0.27] s |
| α 0.90 | 3 / 2 | 1.0 | 1.0 | within [−0.22, 0.27] s |

Other findings:

- **Failure categories.** FAIL_CONTACT 7 / 8 / 8 / 8 / 10, FAIL_NAV 3 / 1 / 1 / 1 / 2 and FAIL_COMFORT 1 / 3 / 0 / 0 / 0 (B2, 0.60, 0.70, 0.80, 0.90).
- **Contacts.** Contacts occurred only in NOMINAL and CROSSING, on 13 of 30 seeds; 7 seeds have a contact under all five policies. Almost all contact time is person-closed. Robot-closed contact was 0.05–0.2 s in 3 launches (α 0.60, 0.70, 0.90).
- **Per state.** Stationary and engaged encounters reach C ≥ 5.0 in every encounter for every policy. Moving encounters reach it in 20–24 of 35–36 (≈ 0.56–0.67), and those decide the comfort part of the joint rate.
- **α 0.90 stop time.** Its Σ protective-stop time (72.4 s) is dominated by two launches (s1023 38.9 s, s1025 28.4 s).
- **Duplicate control.** Seeds 2001–2003 were each run 3 times with B2. After the correction there is no nav / joint disagreement, and the capped time varies by ≤ 0.37 s.

## 5. Hypothesis "α 0.70 or 0.80 is the most balanced"

**Not supported by the measured data.**

- α 0.70 and 0.80 have the highest observed joint rate (21/30) and the shortest / longest median capped time respectively. However, neither is eligible, because contact is 9/30 against a limit of 1/30.
- Their joint difference from B2 (+2/30) is not significant (Holm p = 1.0). With n = 30, the Wilson 95 % interval spans about 0.3.
- The observed ordering (0.70 ≈ 0.80 ≥ B2 ≥ 0.60 ≈ 0.90) is descriptive only.

## 6. Limitations

1. Scripted walkers never avoid AMRs, so most contacts are walkers stepping into AMRs. The contact screen is therefore largely set by scenario walking paths, not by Comfort Space size. This is why the robot-closed secondary analysis was declared before the data.
2. Predicted comfort is a literature-curve surrogate. station_engaged uses the standing-person curve (transfer), and the curves were measured at about 0.35 m/s robot speed.
3. A single global α with fixed state-template ratios was tested. This does not show that a state-wise optimal α exists, nor what it would be.
4. Stage 2 lower bounds for stationary people lie below the tested range (FLOOR_LIMITED). MV-P is unidentifiable in the frozen geometry.
5. There is a harness defect plus a re-run (22 launches), 1 physics divergence after contact, and 12 infra retries. All are logged and the raw originals are kept.
6. n = 30 per cell; differences of 2–3 trials are within the noise.

## 7. Reproduce

```
./scripts/final_stage23_900_main.sh                                   # s2main → s3main → s3dup (resumable)
python3 scripts/final_stage23_900_rerun.py --dir results/batches/261127_stage23_900_s3main [--write]
python3 scripts/final_run.py --dir results/batches/261127_stage23_900_s3main_rerun
python3 scripts/final_run.py --dir results/batches/261127_stage23_900_s3dup_rerun
python3 scripts/final_stage23_900_report2.py --dir results/batches/261127_stage23_900_s2main
P=results/batches/261127_stage23_900
python3 scripts/final_stage23_900_report3.py --dir ${P}_s3main --rerun ${P}_s3main_rerun \
    --dup ${P}_s3dup --dup-rerun ${P}_s3dup_rerun --pilot ${P}_s3pilot
```

## 8. 논문용 국문 서술 (실측 데이터 기반)

### 실험 설계

본 실험은 Isaac Sim 5.1, ROS 2 Jazzy, Nav2로 구성한 디지털 트윈에서 수행하였으며, 모든 AMR은 Nav2 controller 출력이 collision_monitor를 거쳐 구동되는 Nav2-only 구조로 고정하고 물리 안전층은 어떤 조건에서도 축소하지 않았다. Comfort Space는 상태별 템플릿의 모양을 유지한 채 전체 크기만 E(α) = α·E(1)로 줄이는 균일 축척으로 정의하였고, 기준 반경 R_ref는 이전 Nav2-only 검증에서 얻은 0.95 m를 사용하되 확정된 상한으로 간주하지 않았다. 사람의 쾌적성은 실측이 아니라 Neggers 등(2022)의 거리–쾌적도 곡선을 실제 최근접 거리, 방위, 사람 상태에 적용한 예측 쾌적도로 평가하였으며, 판정 기준 C* = 5.0과 민감도 기준 4.5, 5.5를 사용하였다.

Stage 2에서는 정지한 사람의 정면·측면·후면(ST-F, ST-S, ST-R), 작업 중인 사람의 후면(EN-R), 걷는 사람과의 평행 통과(MV-P)의 다섯 맥락에 α 0.50–0.90의 다섯 수준을 조건당 30회씩 적용하여 총 750회를 수행하였다. Stage 3에서는 사람 8명과 AMR 3대가 공존하는 공장 시나리오(NOMINAL, BOTTLENECK, CROSSING)에서 원형 B2 0.95 m와 α 0.60, 0.70, 0.80, 0.90을 동일한 30개 seed로 비교하여 총 150회를 수행하였다. 통로 폭 등 기하 조건과 판정 규칙(접촉 ≤ 1/30, 항법 성공률 ≥ 0.80, 항법·쾌적 동시 성공률 ≥ 0.80, 측정 coverage ≥ 0.90, 적격 정책 간 McNemar–Holm 비교와 Pareto 선택)은 본 데이터 수집 전에 고정하여 커밋하였다.

### 실험 결과

Stage 2의 750회는 모두 유효하였으며, EN-R에서는 동시 성공이 α 0.50에서 0/30, α 0.60 이상에서 30/30으로 나타나 α* = 0.60이 구간으로 식별되었다(중앙 최근접 거리 0.746 → 0.831 m, 예측 쾌적도 4.84 → 5.10). ST-F, ST-S, ST-R은 시험한 최소 수준인 α 0.50에서도 30/30이 통과하여 하한이 관찰되지 않았고, MV-P는 α에 따른 거리 반응이 0.083 m에 그치고 보행자가 AMR에 다가와 생긴 접촉이 23–28/30 발생하여 식별 불가로 판정되었다. 다섯 맥락 모두 항법 성공은 30/30이었고 중앙 주행 시간은 15.9–16.5 s, 경로 길이는 9.8–10.9 m로 α에 따른 효율 차이는 관찰되지 않았다.

Stage 3에서 B2, α 0.60, 0.70, 0.80, 0.90의 항법 성공은 각각 27, 29, 29, 29, 27/30, 동시 성공(C* = 5.0)은 19, 18, 21, 21, 18/30, 사람–AMR 접촉 trial은 9, 9, 9, 9, 12/30이었다. 접촉 기준을 만족한 정책이 없어 사전 규칙에 따른 판정은 NO_ACCEPTABLE_SCALE이었으며, AMR이 접근하여 생긴 접촉만 센 2차 분석, 물리 발산 trial을 제외한 분석, 측정 하네스 보정 전 분석에서도 결론은 같았다. α 0.70과 0.80의 동시 성공 21/30이 관측값 중 가장 높았으나 B2 대비 paired McNemar 검정의 Holm 보정 p는 모든 α에서 1.0이었고, 중앙 시스템 시간의 차이도 0.2 s 이내였다.

### 결론

측정 데이터는 α 0.70 또는 0.80이 가장 균형적이라는 가설을 지지하지 않았으며, 그 이유는 두 수준이 관측 동시 성공률에서 가장 높았지만 어떤 정책도 적격 기준을 충족하지 못했고 B2와의 차이가 통계적으로 유의하지 않았기 때문이다. Stage 3의 접촉은 대부분 AMR을 회피하지 않도록 스크립트된 보행자가 AMR에 다가와 발생하였고(AMR이 접근한 접촉은 정책당 0–1회), 7개 seed에서는 다섯 정책 모두 접촉이 발생하여 Comfort Space 크기보다 시나리오의 보행 경로가 접촉을 좌우했음을 시사한다. Stage 2에서는 작업 중인 사람의 후면에서만 α* = 0.60이 식별되었고, 정지한 사람의 하한은 시험 범위(α ≥ 0.50)에서 관찰되지 않았으며, 걷는 사람과의 평행 통과는 현재 기하에서 식별할 수 없었다.

본 결과는 상태별 템플릿 비율을 고정한 하나의 전역 α를 비교한 것으로 상태별로 최적화된 α의 존재를 보여주지 않으며, 쾌적도는 문헌 곡선에 기반한 예측값이지 실제 사람의 주관적 평가가 아니다. 측정 하네스의 진행 판정 결함 때문에 BOTTLENECK 21회와 중복 대조 1회를 수정된 하네스로 재실행하였고 원자료와 보정 전 분석을 함께 보존하였으며, 조건당 n = 30에서는 95 % 신뢰구간의 폭이 약 0.3이어서 2–3회 수준의 차이를 판별할 수 없다. 따라서 후속 연구에서는 AMR을 회피하는 보행자 모델, 상태별 독립 α 탐색, 실제 참가자 기반 쾌적도 측정과 더 큰 표본이 필요하다.
