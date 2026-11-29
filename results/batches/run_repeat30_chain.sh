#!/bin/bash
# 2026-11-30: after stage3_beta_r1.40 finishes, run Stage 1 x30 then Stage 2 x30.
# Repeat 1 of every condition is recorded (Stage 1 also costmap); the rest run without video.
cd /home/hun/Desktop/Comfort_AMR
until grep -qE "finished|Traceback" results/batches/stage3_beta_r1.40/run.log; do sleep 60; done
S1=results/batches/stage1_upper_x30_s1011; S2=results/batches/stage2_alpha_x30_r1.40
python3 scripts/final_run.py --dir $S1 --retries 2 --max 5 --record-costmap
python3 scripts/final_run.py --dir $S1 --retries 2 --no-record
python3 scripts/final_run.py --dir $S2 --retries 2 --max 33
python3 scripts/final_run.py --dir $S2 --retries 2 --no-record
echo "chain done $(date '+%F %T')"
