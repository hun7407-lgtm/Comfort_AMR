# Seed 1011 단일 실행 — 통과 불가 Comfort Space + AMR 상호 인지 (2026-11-29)

표기: AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2` (내부 ROS namespace / CSV id는 그대로).
조건마다 1회 실행. 반복이 아니므로 확률이 아니라 관찰된 사례입니다.

## 공통 조건

- 시나리오: `configs/final_nav2only_stage23_900/generated/stage3/seeds/s1011.yaml` (BOTTLENECK, 사람 8명, AMR 3대).
  - AMR 출발지, 목적지, 임무는 고정입니다.
  - 주행은 nav2_only(NavFn + DWB)이고, costmap buffer 0.10, collision_monitor는 켜져 있습니다.
- Comfort Space: static 원형, 반경 0.80 / 1.00 / 1.20 / 1.40 / 1.60 m.
  - **costmap 값 100(통과 불가)** 으로 칠합니다: `comfort_space.costmap.lethal: true`, `scripts/comfort_publisher.py`.
  - `mask_value`는 98 그대로라, 이 값에서 계산되는 DWB 가중치는 이전 실험과 같습니다.
- **AMR 상호 인지:** `scripts/fleet_awareness.py`.
  - 이유: LiDAR는 위쪽으로만 쏘기 때문에(+1.9°–86°, 0.31 m 높이) 낮은 AMR을 보지 못합니다.
  - 방식: 다른 AMR의 footprint(+0.10 m)를 각 AMR의 costmap에 통과 불가 마스크로 넣고(세 번째 KeepoutFilter), collision_monitor에 point-cloud source로 추가합니다.
  - Nav2 코드는 수정하지 않았고, 표준 파라미터만 추가했습니다(`scripts/generate_nav2_params.py`). 이 기능을 끄면 생성되는 파라미터 파일은 이전과 byte 단위로 같습니다.
- 영상: 각 배치의 `videos/seed1011_<조건>_{camera,costmap}.mp4`. 실험 PC에만 있고 mp4는 git에서 제외됩니다.
- 집계: `scripts/quick_s1011_summary.py --dir <batch>` → `SUMMARY.md` / `SUMMARY.json`.
  - 실패 분류는 `comfort_core/final_metrics.py` 기존 규칙을 따릅니다.
  - AMR끼리의 간격은 기록된 위치와 Nav2 footprint(0.70 × 0.48 m)로 따로 계산합니다.

## 1. 교대 없음 — `results/batches/quick_lethal_vis_s1011` (+ 1.40 m 재실행 `..._r1.40_rerun`)

| 반경 | AMR 1 | AMR 2 | AMR 3 | 사람 접촉 | AMR끼리 최소 간격 |
|---|---|---|---|---|---|
| 0.80 | 성공 41.0 s | 성공 | 성공 | 0 | 0.743 m |
| 1.00 | 성공 42.3 s | 성공 | 성공 | 0 | 0.533 m |
| 1.20 | 성공 44.9 s | 성공 | 성공 | 0 | 0.399 m |
| 1.40 (1차) | **출발 불가** | 성공 | **무효** (물리 엔진 오류) | 0.30 s (오류 중) | 3.9 m |
| 1.40 (재실행) | **출발 불가** | 성공 | 성공 | 0 | 3.9 m |
| 1.60 | **출발 불가** (경로 생성 실패) | **통로 폐쇄** | **통로 폐쇄** | 0 | 3.5 m |

- **출발 불가:** AMR 1의 출발 위치는 작업자 E1에서 1.353 m(사람 중심 → AMR 외곽)입니다. 반경이 1.35 m보다 크면 출발 시점부터 E1의 Comfort Space 안에 있습니다.
  - 기존 판정으로는 DEADLOCK(1.40 m) 또는 PLANNING_FAILURE(1.60 m)로 기록됩니다.
  - 배치 자체로 생기는 문제라 Deadlock과 따로 분류해야 합니다.
- **1.40 m 1차의 AMR 3 (무효):** t = 63–65 s에 물리 엔진 오류로 회전하며 약 3 m 튕겨 나갔습니다(주행 최대 속도 0.8 m/s). 재실행에서는 정상으로 성공했습니다.
- **1.60 m의 AMR 2와 AMR 3:** 출발은 가능했지만, Comfort Space가 통로를 완전히 덮어 갈 길이 없었습니다(12 s 동안 진전 없음).
- AMR 상호 인지를 넣은 뒤 AMR끼리 접촉은 0이고, footprint가 겹친 적도 없습니다.
  - 넣기 전에는 1.60 m에서 AMR 1이 AMR 2 뒤를 들이받았습니다(`quick_upper_s1011`).

→ 교대가 없는 배치에서 통로 폐쇄는 1.20 m에서는 없었고 1.60 m에서 관찰됐습니다. 출발 가능 한계는 1.35 m입니다.

## 2. 교대 있음 + 복구 대기 1 s — `results/batches/quick_lethal_vis_wait1_shift_s1011`

추가로 바뀐 조건은 두 가지입니다.
- **교대:** N3 → E1 자리, E1 → N3 자리, S1 ↔ E2. 시작 시각은 7.4 / 9.55 / 14.9 / 17.14 s(seed 원래 값)입니다.
- **Nav2 복구 Wait 5 s → 1 s:** `configs/nav2/bt/navigate_to_pose_w_replanning_and_recovery_wait1s.xml`. Jazzy 기본 트리와 이 한 줄만 다릅니다.

| 반경 | AMR 1 | AMR 2 | AMR 3 | 사람 접촉 (사람이 닫음 / AMR이 닫음) s |
|---|---|---|---|---|
| 0.80 | Nav2 중단 | 성공 | 성공 | 1.02 / 0 |
| 1.00 | Nav2 중단 | 성공 | Nav2 중단 | 0.80 / 0 |
| 1.20 | Nav2 중단 | 성공 | 성공 | 2.65 / 0 |
| 1.40 | Nav2 중단 (출발 불가) | 성공 | 성공 | 1.60 / 0 |
| 1.60 | Nav2 중단 (출발 불가) | Nav2 중단 | Nav2 중단 | 0.30 / 0 |

- AMR 1은 **0.80 m를 포함한 모든 반경에서** 실패했습니다.
  - 교대 중인 작업자가 같은 통로를 걷는 동안, 그 사람의 통과 불가 Comfort Space가 통로를 막거나 AMR 위치를 덮었습니다.
  - 그 결과 경로 계획이 계속 실패합니다("Failed to create plan").
  - Nav2 기본 트리의 복구 재시도 6회(clear → spin 실패 → wait 1 s → backup 실패 …)가 소진되자 목표가 중단됐습니다.
  - 반경 크기가 아니라 **걷는 사람에 의해 막힘/갇힘**이 원인입니다.
- 사람 접촉은 모든 반경에서 있었습니다(0.30–2.65 s). **전부 사람이 AMR에 다가와 닫은 접촉**이고, AMR이 닫은 접촉은 0입니다.
  - 시나리오의 보행자는 AMR을 피하지 않습니다(`configs/common.yaml` `avoid_robot: false`, 실제 구현은 없음).
- 이번 교대 조건에서는 실패가 반경과 무관하게 일어나므로, Upper bound 판정에 그대로 쓸 수 없습니다.
- 중단한 배치(기본 5 s 대기, 0.80 m 1회만 완료): `results/batches/quick_lethal_vis_shift_s1011`.
  - 그 1회도 AMR 1이 같은 방식으로 Nav2 중단됐습니다.

## 실패 분류 제안 (판정 규칙 변경이 아니라 보고용 구분)

1. **출발 불가:** 출발 또는 도착 지점이 처음부터 누군가의 Comfort Space 안에 있음. 실행 전에 배치만으로 계산됩니다.
2. **사람에 의해 갇힘:** 걷는 사람의 Comfort Space가 AMR 위치나 앞 통로를 덮어 진행하지 못함.
3. **통로 폐쇄 Deadlock:** 출발과 도착은 가능하지만, 정지한 사람들의 Comfort Space가 통로를 막아 진전이 없음. Stage 1에서 찾으려는 현상입니다.
4. **무효:** 물리 엔진 오류 등.

## 기타

- `scripts/final_run.py --record-costmap`: 기존 `run_scenario.sh --record-costmap`을 그대로 전달합니다.
- `run_scenario.sh`가 로그를 trial 폴더로 복사하는 단계가 condition 경로에 `/`가 들어가면 실패합니다. 그래서 `/tmp`에 남은 로그를 각 trial의 `logs/`로 직접 복사했습니다.
- 다음 실행부터는 새 config에 `navigation.trial_start_sim_time: 25.0`을 넣습니다(사용자 승인, 기존 45 s).
  - Nav2는 시뮬레이션 시간 10.9–16.1 s에 준비됩니다(과거 159회).
  - 사람, AMR 2/3 출발, 녹화, 분석이 모두 같은 값을 기준으로 하므로 상대 타이밍은 같습니다.
