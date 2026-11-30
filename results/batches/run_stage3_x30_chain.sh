#!/usr/bin/env bash
# 2026-11-30 (user request): after the 30-repeat Stage 2 finishes -> Stage 2 scoring -> lower bounds
# -> screen new contact-free shift seeds (22) -> Stage 3 30 scenarios x 6 betas (180).
cd /home/hun/Desktop/Comfort_AMR
until grep -q "chain done" results/batches/run_repeat30_chain.log; do sleep 60; done
set -e
echo "[stage3x30] $(date '+%F %T') Stage 2 scoring"
python3 scripts/stage2scale_report.py --dir results/batches/stage2_alpha_x30_r1.40 > results/batches/stage2_alpha_x30_r1.40/report.log 2>&1
echo "[stage3x30] $(date '+%F %T') seed screen"
python3 scripts/stage3_seed_screen.py --need 22
echo "[stage3x30] $(date '+%F %T') make Stage 3 batch"
python3 scripts/make_stage3_x30_batch.py
S3=results/batches/stage3_beta_x30_r1.40
python3 scripts/final_run.py --dir $S3 --retries 2 --max 12
python3 scripts/final_run.py --dir $S3 --retries 2 --no-record
python3 scripts/stage3_beta_report.py --dir $S3 > $S3/report.log 2>&1 || true
echo "[stage3x30] done $(date '+%F %T')"
