# Stage 3 β 결과 — stage3_beta_r1.40

설계: `docs/STAGE3_DESIGN_KO.md` (데이터 전 고정). 쾌적 점수 = 문헌 기반 예측(Neggers 2022a/b), 작업자별 최저값의 평균, 만남 반경 2.5 m. 주행시간 = 세 AMR 평균, 실패는 120 s로 대체.

## 주분석 (보행자가 닿은 회차 제외)

| β | n | 세 AMR 모두 성공 | AMR 1 / 2 / 3 성공 | 평균 쾌적 점수 (95 % CI) | 점수 < 5 작업자 비율 | 평균 주행시간 s (95 % CI) | AMR 1 / 2 / 3 시간 s | 사람 접촉 회차 (사람 / AMR이 닫음) | AMR 겹침 | 자격 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1.0 | 7 | 5/7 | 6 / 7 / 6 | 5.73 (5.67–5.80) | 0.00 | 33.09 (18.85–47.32) | 52.2 / 15.4 / 31.6 | 0 / 0 | 0 | ✘ |
| 1.2 | 7 | 6/7 | 6 / 7 / 7 | 5.76 (5.69–5.84) | 0.02 | 28.06 (18.39–37.73) | 52.3 / 15.0 / 16.8 | 0 / 0 | 0 | ✘ |
| 1.4 | 8 | 6/8 | 7 / 7 / 8 | 5.82 (5.75–5.89) | 0.03 | 32.05 (19.81–44.29) | 51.1 / 28.2 / 16.9 | 0 / 0 | 0 | ✘ |
| 1.6 | 8 | 6/8 | 6 / 6 / 8 | 5.87 (5.78–5.95) | 0.03 | 39.69 (15.98–63.40) | 61.1 / 41.1 / 16.8 | 0 / 0 | 2 | ✘ |
| 1.8 | 8 | 6/8 | 6 / 7 / 8 | 5.86 (5.76–5.97) | 0.03 | 35.52 (16.76–54.29) | 61.2 / 28.4 / 16.9 | 0 / 0 | 0 | ✘ |
| 2.0 | 8 | 6/8 | 6 / 6 / 8 | 5.90 (5.79–6.02) | 0.02 | 39.90 (16.30–63.50) | 61.7 / 41.1 / 16.9 | 0 / 0 | 1 | ✘ |

균형 β\* (knee): **None**, 보조(정규화 쾌적 − 정규화 시간 최대): None, 자격 β: []

## 민감도 (모든 회차 포함)

| β | n | 세 AMR 모두 성공 | AMR 1 / 2 / 3 성공 | 평균 쾌적 점수 (95 % CI) | 점수 < 5 작업자 비율 | 평균 주행시간 s (95 % CI) | AMR 1 / 2 / 3 시간 s | 사람 접촉 회차 (사람 / AMR이 닫음) | AMR 겹침 | 자격 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1.0 | 8 | 6/8 | 7 / 8 / 7 | 5.71 (5.64–5.78) | 0.02 | 31.98 (19.78–44.18) | 51.0 / 15.3 / 29.7 | 1 / 0 | 0 | ✘ |
| 1.2 | 8 | 7/8 | 7 / 8 / 8 | 5.76 (5.69–5.83) | 0.03 | 27.59 (19.43–35.76) | 51.1 / 14.9 / 16.8 | 1 / 0 | 0 | ✔ |
| 1.4 | 8 | 6/8 | 7 / 7 / 8 | 5.82 (5.75–5.89) | 0.03 | 32.05 (19.81–44.29) | 51.1 / 28.2 / 16.9 | 0 / 0 | 0 | ✘ |
| 1.6 | 8 | 6/8 | 6 / 6 / 8 | 5.87 (5.78–5.95) | 0.03 | 39.69 (15.98–63.40) | 61.1 / 41.1 / 16.8 | 0 / 0 | 2 | ✘ |
| 1.8 | 8 | 6/8 | 6 / 7 / 8 | 5.86 (5.76–5.97) | 0.03 | 35.52 (16.76–54.29) | 61.2 / 28.4 / 16.9 | 0 / 0 | 0 | ✘ |
| 2.0 | 8 | 6/8 | 6 / 6 / 8 | 5.90 (5.79–6.02) | 0.02 | 39.90 (16.30–63.50) | 61.7 / 41.1 / 16.9 | 0 / 0 | 1 | ✘ |

균형 β\* (knee): **1.2**, 보조: None, 자격 β: [1.2]

## 회차별

| trial | 세 AMR 성공 | 쾌적 평균 | 만난 작업자 | <5 | 평균 시간 s | AMR 1 / 2 / 3 | 접촉 (사람 / AMR) s |
|---|---|---|---|---|---|---|---|
| s1001_beta1.0 | True | 5.86 | 8 | 0 | 24.28 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1001_beta1.2 | True | 5.90 | 8 | 0 | 24.25 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1001_beta1.4 | True | 5.95 | 8 | 0 | 24.27 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1001_beta1.6 | True | 6.00 | 8 | 0 | 24.31 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1001_beta1.8 | True | 6.01 | 8 | 0 | 24.34 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1001_beta2.0 | True | 6.02 | 8 | 0 | 24.61 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1004_beta1.0 | True | 5.74 | 7 | 0 | 24.28 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1004_beta1.2 | True | 5.72 | 7 | 0 | 24.22 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1004_beta1.4 | True | 5.81 | 8 | 0 | 24.17 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1004_beta1.6 | True | 5.85 | 8 | 0 | 24.06 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1004_beta1.8 | True | 5.88 | 8 | 0 | 24.09 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1004_beta2.0 | True | 5.89 | 8 | 0 | 24.74 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1005_beta1.0 | True | 5.57 | 8 | 1 | 24.23 | SUCCESS / SUCCESS / SUCCESS | 0.52 / 0.0 |
| s1005_beta1.2 | True | 5.73 | 8 | 1 | 24.34 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.03 / 0.0 |
| s1005_beta1.4 | True | 5.80 | 8 | 1 | 24.73 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1005_beta1.6 | True | 5.81 | 8 | 1 | 25.28 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1005_beta1.8 | True | 5.74 | 8 | 1 | 25.43 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1005_beta2.0 | True | 5.85 | 8 | 0 | 25.59 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1011_beta1.0 | False | 5.76 | 6 | 0 | 52.62 | NAV2_ABORT / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1011_beta1.2 | False | 5.82 | 7 | 0 | 51.76 | PROTECTIVE_STOP / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1011_beta1.4 | False | 5.86 | 7 | 0 | 51.86 | NAV2_ABORT / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1011_beta1.6 | False | 5.93 | 6 | 0 | 85.65 | NAV2_ABORT / PROTECTIVE_STOP / SUCCESS | 0.0 / 0.0 |
| s1011_beta1.8 | False | 5.91 | 7 | 0 | 52.0 | PROTECTIVE_STOP / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1011_beta2.0 | False | 5.97 | 6 | 0 | 85.63 | PROTECTIVE_STOP / ROBOT_ROBOT_BLOCK / SUCCESS | 0.0 / 0.0 |
| s1021_beta1.0 | True | 5.63 | 7 | 0 | 24.27 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1021_beta1.2 | True | 5.62 | 7 | 1 | 24.39 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1021_beta1.4 | True | 5.66 | 7 | 1 | 24.39 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1021_beta1.6 | True | 5.68 | 7 | 1 | 24.46 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1021_beta1.8 | True | 5.62 | 7 | 1 | 24.69 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1021_beta2.0 | True | 5.62 | 7 | 1 | 24.81 | SUCCESS_IDLE / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1024_beta1.0 | True | 5.72 | 8 | 0 | 23.99 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1024_beta1.2 | True | 5.77 | 8 | 0 | 23.81 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1024_beta1.4 | True | 5.82 | 8 | 0 | 23.96 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1024_beta1.6 | True | 5.86 | 8 | 0 | 23.92 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1024_beta1.8 | True | 5.87 | 8 | 0 | 23.91 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1024_beta2.0 | True | 5.89 | 8 | 0 | 24.19 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1027_beta1.0 | False | 5.71 | 5 | 0 | 58.36 | SUCCESS / SUCCESS / NAV2_ABORT | 0.0 / 0.0 |
| s1027_beta1.2 | True | 5.76 | 8 | 0 | 23.93 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1027_beta1.4 | False | 5.82 | 8 | 0 | 59.23 | SUCCESS / NAV2_ABORT / SUCCESS | 0.0 / 0.0 |
| s1027_beta1.6 | True | 5.86 | 8 | 0 | 24.26 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1027_beta1.8 | True | 5.87 | 8 | 0 | 24.08 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1027_beta2.0 | True | 5.89 | 8 | 0 | 24.01 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1030_beta1.0 | True | 5.72 | 8 | 0 | 23.8 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1030_beta1.2 | True | 5.77 | 8 | 0 | 24.06 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1030_beta1.4 | True | 5.82 | 8 | 0 | 23.78 | SUCCESS / SUCCESS / SUCCESS | 0.0 / 0.0 |
| s1030_beta1.6 | False | 5.94 | 6 | 0 | 85.6 | PROTECTIVE_STOP / ROBOT_ROBOT_BLOCK / SUCCESS | 0.0 / 0.0 |
| s1030_beta1.8 | False | 6.00 | 7 | 0 | 85.65 | NAV2_ABORT / NAV2_ABORT / SUCCESS | 0.0 / 0.0 |
| s1030_beta2.0 | False | 6.08 | 6 | 0 | 85.62 | PROTECTIVE_STOP / PROTECTIVE_STOP / SUCCESS | 0.0 / 0.0 |
