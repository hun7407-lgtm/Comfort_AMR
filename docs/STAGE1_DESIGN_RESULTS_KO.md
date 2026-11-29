# Stage 1 실험 설계 및 결과 — Comfort Space 상한 (최종본)

작성 2026-11-29. Stage 1은 **Comfort Space를 키워 갈 때 통로가 막혀 Deadlock이 생기기 직전의 크기(상한)** 를 찾는다.

> **⚠ 2026-11-30 확인: 아래 표의 실행 중 깨끗한 것은 0.80 m 1회뿐이다.**
>
> - `scripts/stop_all.sh`가 `fleet_awareness.py`를 종료하지 않았다. 그래서 AMR 상호 인지를 켠 회차마다 노드가 하나씩 남아, 이전 회차의 AMR 위치(유령 AMR)를 계속 발행했다.
> - 남은 노드 수:
>   - 0.80 m(첫 회차): 0개
>   - 1.00 / 1.20 / 1.40 / 1.60 m: 각각 1 / 2 / 3 / 4개
>   - 1.40 m 재실행과 교대 시나리오 실행: 그보다 많음
> - 1.40 m에서 AMR 1이 출발하지 못한 이유는 배치(출발 위치가 Comfort Space 안)라서 이 문제와 무관하다.
> - 1.60 m 통로 폐쇄와 교대 시나리오의 AMR 1 실패는 다시 확인해야 한다.
> - 노드 종료 문제를 고친 뒤의 30회 반복(`results/batches/stage1_upper_x30_s1011`)이 이 결과를 대체한다.

| 데이터 | 내용 | commit |
|---|---|---|
| `results/batches/quick_lethal_vis_s1011` | 본 결과. 반경 0.80–1.60 m 각 1회 | 1df9434 |
| `results/batches/quick_lethal_vis_s1011_r1.40_rerun` | 1.40 m 재실행 | 1df9434 |
| `results/batches/quick_upper_s1011` | AMR 상호 인지 도입 전 1.60 m 실행 (설계 변경의 근거) | 476c57e |
| `results/batches/quick_lethal_vis_wait1_shift_s1011` | 교대 시나리오 (한계 근거) | 1df9434 |

---

## 1. 실험 설계

### 1.1 시나리오

- **공장 디지털 트윈:** Isaac Sim 5.1 + ROS 2 Jazzy + Nav2.
- **seed:** 1011 (BOTTLENECK 배치).
- **사람:** 8명, **실험 중 모두 정지**.
  - 작업대 작업자 6명은 작업 중, 가장자리 작업자 2명은 정지 상태이다.
  - Stage 1은 통로가 Comfort Space로 막히는지를 보는 실험이라 정지한 사람만 둔다.
- **AMR:** 3대(AMR 1, AMR 2, AMR 3). 출발지 · 목적지 · 임무는 고정이다.
  - AMR 1: 북쪽 출발 → 동쪽 교차로 → 남쪽 목적지, 약 28 m
  - AMR 2: 북쪽 통로 직진
  - AMR 3: 남쪽 통로 직진

### 1.2 제어와 안전

- **주행:** Nav2-only(NavFn + DWB). 모든 AMR이 controller → collision_monitor → 구동 순서이다. 실행 중 ROS graph 검사로 확인한다.
- **비활성:** yield / evade / backoff / off-lane 같은 Nav2 밖의 회피 동작은 쓰지 않는다.
- **안전 설정:** costmap 여유 0.10 m, collision_monitor 활성. 물리 안전층은 Comfort Space와 함께 줄이지 않는다.

### 1.3 Comfort Space

- **형태:** static 원형. 모든 사람에게 같은 반경을 쓴다.
- **반경:** 0.80, 1.00, 1.20, 1.40, 1.60 m.
- **costmap 표현:** **통과 불가(100)** (`comfort_space.costmap.lethal: true`). AMR은 어떤 경우에도 Comfort Space 안으로 들어가지 않는다.
  - DWB 가중치를 정하는 `mask_value`(98)는 그대로 두어 제어 파라미터가 바뀌지 않게 했다.

### 1.4 AMR 상호 인지

- **문제:** AMR의 LiDAR(Unitree L1 모델)는 위쪽(+1.9°–86°, 높이 0.31 m)만 보기 때문에 낮은 AMR을 감지하지 못한다.
  - 상호 인지 도입 전 1.60 m 실행에서 AMR 1이 AMR 2의 뒤에 붙었다. footprint가 최대 3.1 cm 겹쳤고 영상에서도 범퍼 접촉이 보였다.
- **해결:** 다른 AMR의 위치와 footprint(+0.10 m)를 각 AMR의 costmap(세 번째 KeepoutFilter)과 collision_monitor(point-cloud source)에 넣었다(`scripts/fleet_awareness.py`).
  - 플릿 서버가 위치를 공유하는 것에 해당하며, Nav2 코드는 수정하지 않았다.

### 1.5 판정

AMR별 결과를 다음 네 가지로 구분한다. 기존 판정 규칙(`comfort_core/final_metrics.py`)은 바꾸지 않고, 보고용으로만 나눈다.

| 구분 | 의미 |
|---|---|
| 성공 | 목적지 도달 |
| **통로 폐쇄 Deadlock** | 출발과 도착은 가능하지만, Comfort Space가 통로를 막아 12 s 이상 진전이 없음. **상한 판단의 기준** |
| 출발 불가 | 출발 위치가 처음부터 누군가의 Comfort Space 안에 있음. 배치의 문제로 따로 분류 |
| 무효 | 물리 엔진 오류 등 |

## 2. 결과

### 2.1 반경별 결과 (AMR 상호 인지 + 통과 불가 Comfort Space, 각 1회)

| 반경 | AMR 1 | AMR 2 | AMR 3 | 사람–AMR 접촉 | AMR–AMR 최소 footprint 간격 |
|---|---|---|---|---|---|
| 0.80 m | 성공 (41.0 s) | 성공 | 성공 | 없음 | 0.743 m |
| 1.00 m | 성공 (42.3 s) | 성공 | 성공 | 없음 | 0.533 m |
| 1.20 m | 성공 (44.9 s) | 성공 | 성공 | 없음 | 0.399 m |
| 1.40 m (1차) | **출발 불가** | 성공 | **무효** (물리 엔진 오류) | 0.30 s (오류 중) | 3.9 m |
| 1.40 m (재실행) | **출발 불가** | **성공** | **성공** | 없음 | 3.9 m |
| 1.60 m | **출발 불가** (경로 생성 실패) | **통로 폐쇄 Deadlock** | **통로 폐쇄 Deadlock** | 없음 | 3.5 m |

- **출발 불가 (AMR 1):** AMR 1의 출발 위치는 작업자 E1에서 1.353 m(사람 중심 → AMR 외곽)이다. 반경 1.35 m를 넘으면 출발 시점부터 E1의 Comfort Space 안에 있다.
  - 이는 통로 폭이 아니라 이 seed의 출발 위치 배치 때문이다.
- **무효 (1.40 m 1차의 AMR 3):** t = 63–65 s에 물리 엔진 오류로 로봇이 회전하며 약 3 m 튕겨 나갔다(최대 주행 속도 0.8 m/s로는 불가능). 재실행에서는 정상 성공했다.
- **통로 폐쇄 (1.60 m의 AMR 2 · 3):** 출발은 가능했지만, 정지한 작업자들의 Comfort Space가 통로를 완전히 덮어 경로가 없었다.
- **AMR–AMR:** 상호 인지 도입 후 모든 실행에서 접촉 0, footprint 겹침 0이었다.

### 2.2 상한 판정

| 반경 | 통로 폐쇄 Deadlock |
|---|---|
| 0.80–1.20 m | 없음 (모든 AMR 성공) |
| **1.40 m** | **없음.** AMR 2 · 3 성공(재실행). AMR 1의 실패는 출발 불가로, 통로 폐쇄가 아님 |
| 1.60 m | **발생** (AMR 2 · 3) |

**→ Comfort Space 상한 = 1.4 m.** 통로 폐쇄 Deadlock이 나타나기 직전의 시험 반경이다.
- Stage 2는 각 상태 템플릿의 가장 긴 방향을 1.4 m에 맞춘다(α = 1).
- 단, 이 배치에서는 1.35 m를 넘으면 AMR 1의 출발 위치가 Comfort Space 안에 들어간다. 실제 적용 시 정차·출발 위치를 사람에게서 1.4 m 이상 떨어뜨려야 한다.

## 3. 결과 서술 (본문용)

정지한 작업자 8명과 AMR 3대가 있는 공장 시나리오에서 static Comfort Space 반경을 0.80 m부터 1.60 m까지 키우며 주행을 관찰하였다. 반경 1.20 m까지는 세 AMR이 모두 목적지에 도달하였고, 사람–AMR 및 AMR–AMR 접촉은 없었다. 1.40 m에서는 AMR 2와 AMR 3이 목적지에 도달하였으며, AMR 1은 출발 위치가 작업자의 Comfort Space 안(1.353 m)에 있어 출발하지 못하였다. 1.60 m에서는 Comfort Space가 통로를 완전히 덮어 AMR 2와 AMR 3에 통로 폐쇄 Deadlock이 발생하였다. 따라서 통로 폐쇄 Deadlock이 나타나기 직전의 반경인 1.4 m를 Comfort Space의 상한으로 정하였다.

## 4. 한계

1. **반복 없음:** 반경별 1회 실행이다. 확정된 상한이 아니라 예비 실험에 근거한 기준값이다.
   - 시험 간격이 0.2 m라, 실제 통로 폐쇄 시작점은 1.40–1.60 m 사이 어딘가이다.
2. **하나의 배치:** seed 1011(BOTTLENECK) 하나의 공장 배치, 출발지 · 목적지 고정이다.
3. **정지한 사람만:** 교대 시나리오(작업자가 걸어서 자리를 바꿈)를 넣으면, 반경과 무관하게 실패가 발생했다.
   - 걷는 작업자의 통과 불가 Comfort Space가 AMR 위치나 앞 통로를 덮었고, 보행자는 AMR을 피하지 않는다.
   - 0.80 m에서도 AMR 1이 Nav2 중단으로 실패했고, 보행자가 닿는 접촉이 0.30–2.65 s 있었다.
   - 그래서 상한 판정에는 정지한 사람 조건만 사용하였다.
4. **물리 엔진 오류:** 1회 발생하였고 재실행으로 대체하였다(원 기록 보존).
5. **조건 차이:** 통과 불가(100) Comfort Space와 AMR 상호 인지는 이전 Stage 1–3 실험(높은 유한 비용 98, 상호 인지 없음)과 다른 조건이다.

## 5. 재현

```
python3 scripts/final_run.py --dir results/batches/quick_lethal_vis_s1011 --retries 2 --record-costmap
python3 scripts/quick_s1011_summary.py --dir results/batches/quick_lethal_vis_s1011
```

- 조건 파일: `results/batches/quick_lethal_vis_s1011/conditions/B2_r*_lethal.yaml`
- seed config: `results/batches/quick_lethal_vis_s1011/seed_s1011_fleet_aware.yaml`
- 영상(카메라 + costmap): 각 배치의 `videos/` (실험 PC에만 있음)
