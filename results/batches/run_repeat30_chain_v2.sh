#!/usr/bin/env bash
# v2 (2026-11-30 01:50): restarted after the leaked fleet_awareness fix in scripts/stop_all.sh.
cd /home/hun/Desktop/Comfort_AMR
S1=results/batches/stage1_upper_x30_s1011; S2=results/batches/stage2_alpha_x30_r1.40
python3 scripts/final_run.py --dir $S1 --retries 2 --max 5 --record-costmap
python3 scripts/final_run.py --dir $S1 --retries 2 --no-record
python3 scripts/final_run.py --dir $S2 --retries 2 --max 33
python3 scripts/final_run.py --dir $S2 --retries 2 --no-record
echo "chain done $(date '+%F %T')"
