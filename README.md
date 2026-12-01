# Comfort_AMR — 실험 설계 및 결과 (Stage 1 · 2 최종본, Stage 3 결과)

이 브랜치에는 **실험 설계와 결과 문서만** 있다. 코드, 설정, 원자료는 `feature/b1-baseline-and-yield` 브랜치에 있으며, 각 문서의 데이터 경로와 commit 번호는 그 브랜치 기준이다(Stage 1 · 2 원본 commit b34c919, Stage 3 설계 원본 commit e6787fa, Stage 3 결과 원본 commit fe3c8f06).

| 문서 | 내용 |
|---|---|
| [results/summary/stage_results_x30.xlsx](results/summary/stage_results_x30.xlsx) | **30회 반복 요약표.** 시트: Stage 1 · 2 · 3 요약 + 단계별 모든 회차(150 / 990 / 180회). 같은 내용의 CSV: `stage{1,2,3}_*_x30.csv`(요약), `stage{1,2,3}_trials_x30.csv`(모든 회차). Stage 1: 1.60 m에서 AMR 2·3 통로 폐쇄 Deadlock 60/60, 접촉·AMR 겹침 0. Stage 2 하한 계수: 작업 중 4 · 정지 3 · 이동 중 8. Stage 3: 균형 β\* 1.2(모든 회차) / 1.8(사람이 다가온 접촉 회차 제외) — 해석 미확정 |
| [STAGE1_DESIGN_RESULTS_KO.md](STAGE1_DESIGN_RESULTS_KO.md) | **⚠ 0.80 m 외 실행은 남은 노드의 영향 가능 — 30회 반복으로 대체 예정.** Comfort Space **상한 1.4 m**. 공장 시나리오, 정지한 작업자 8명, AMR 3대, 반경 0.80–1.60 m. 통로 폐쇄 Deadlock이 1.60 m에서 발생 |
| [STAGE2_DESIGN_RESULTS_KO.md](STAGE2_DESIGN_RESULTS_KO.md) | 상태별 **하한**. 문헌 기반 예측 쾌적 점수 ≥ 5.0 기준. 1.4 m 기준 하한 스케일: 작업 중 0.5, 정지 0.4, 걷는 중 0.5, 공통 0.5 |
| [STAGE3_DESIGN_KO.md](STAGE3_DESIGN_KO.md) | Stage 3 **설계** (데이터 전 고정): Stage 2 하한 크기 × β 1.0–2.0 (0.2 간격), 교대 포함 공장 8개 시나리오, 작업자 쾌적 점수 평균과 AMR 3대 주행 성능의 균형 β\* (knee 규칙) |
| [STAGE3_X30_RESULTS_KO.md](STAGE3_X30_RESULTS_KO.md) | **Stage 3 결과 (최종, 모든 회차 기준).** 30개 교대 시나리오 × β 1.0–2.0 = 180회. 자격 β 1.0 · 1.2 · 1.4 · 2.0, **균형 β\* = 1.2** (세 AMR 30/30 성공). 예측 Comfort 점수 5.53 → 5.74, 주행시간은 β와 일정한 추세 없음. AMR이 다가간 사람 접촉 1회(β 1.6), AMR 겹침 1회(β 1.8), 사람이 다가온 접촉 73회 |
| [STAGE3_RESULTS_KO.md](STAGE3_RESULTS_KO.md) | **⚠ 오염된 결과 — STAGE3_X30_RESULTS_KO.md로 대체됨** (남은 fleet_awareness 노드가 유령 AMR을 발행). Stage 3 결과 (48회). 사전 규칙상 자격 β 없음 → β\* 정의 안 됨. 민감도 분석에서는 β 1.2만 자격. 예측 Comfort 점수 5.73 → 5.90 (β 1.0 → 2.0), β 1.6 이상에서 s1030 실패와 AMR 간 겹침. AMR이 닫은 사람 접촉 0 |
| [figures/stage3_beta_tradeoff.png](figures/stage3_beta_tradeoff.png) | Stage 3 주분석의 β별 평균 주행시간–예측 Comfort 점수 (x = 자격 탈락) |
| [figures/stage2_templates_R1.40.png](figures/stage2_templates_R1.40.png) | 상태별 Comfort Space 템플릿과 쾌적 점수 5.0 경계 |

**요약: Comfort Space 스케일 α ∈ [0.5, 1.0] (1.4 m 기준)**
- α = 1.0: Stage 1 상한. 각 상태의 가장 긴 방향이 1.4 m이다.
- α = 0.5: Stage 2 공통 하한(0.1 단위 올림).

쾌적 점수는 Neggers et al. (2022a/b) 곡선을 적용한 **예측값**이며, 실측 주관 평가나 검증된 쾌적 거리가 아니다. 물리 안전층은 Comfort Space와 함께 줄이지 않았다.

## 논문 제3장 그림 (`thesis_figures/chapter3/`)

기존 Isaac Sim 녹화와 Nav2 Costmap 기록에서 추출한 프레임이다(생성 이미지 없음). 프레임 번호, 원본 영상, 시드와 조건은 `thesis_figures/chapter3/FIGURES.json`에 있다.
- 추출: `scripts/extract_thesis_figures_ch3.py`
- 템플릿 그림: `scripts/plot_stage2_templates.py --coef-legend` (설명 포함), `--minimal` (글자 최소화, `stage2_design_templates_R1.40_minimal.png`, commit 598cca82)
- 두 스크립트는 원본 영상이 있는 `feature/b1-baseline-and-yield` 작업 폴더에서 실행한다(commit a88d8b02).
- Stage 3 그림은 이전 실행(stage23_900 s3main, seed 1021)에서 뽑은 **설계 예시**이며, Stage 3 β 실험 결과가 아니다.

