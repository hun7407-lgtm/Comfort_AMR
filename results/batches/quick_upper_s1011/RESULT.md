# quick_upper_s1011 — seed 1011 (BOTTLENECK), Static Comfort Space 1.60 m, single run

Labels: AMR 1 = `AMR1`, AMR 2 = `a1`, AMR 3 = `a2` (internal ROS namespaces / CSV ids unchanged).

Condition `r1.60/condition_B2_r1.60.yaml` = copy of the stage23_900 B2 condition with ONLY `static_radius: 1.6`.
Seed config unchanged: `configs/final_nav2only_stage23_900/generated/stage3/seeds/s1011.yaml` (nav2_only, NavFn + DWB,
costmap buffer 0.10, collision_monitor on, yield / evade / backoff / off-lane off). Commit at run: fec5afe.
Metrics: scripts' own CSVs + `comfort_core/final_metrics.analyse_trial` (`r1.60/analysis/`); AMR–AMR footprint overlap
computed separately from the logged poses with the Nav2 footprint 0.70 × 0.48 m (no such metric exists in final_metrics).

## Run 1 (`r1.60/`, video `seed1011_B2_r1.60_camera.mp4`, 1920×1080, 10 fps, 80.3 s = sim 45.0 → 125.3 s)

| item | result |
|---|---|
| AMR 1 | SUCCESS, travel 78.62 s, 27.33 m, idle 26.3 s (class SUCCESS_LONG_IDLE), collision-monitor slowdown 4.72 s, no stop |
| AMR 2 | SUCCESS, leg 28.47 s, 8.18 m, idle 4.0 s |
| AMR 3 | SUCCESS, leg 29.75 s, 9.35 m, slowdown 6.12 s |
| people | all 8 stationary / station_engaged throughout (max speed 0.017 m/s; scripted walks start at 400 s) |
| human–AMR contact | 0.0 s (all three AMRs) |
| min clearance person centre → AMR footprint | AMR 1 1.297 m (N3), AMR 2 1.343 m (N3), AMR 3 1.398 m (E2) |
| Comfort Space (own 1.60 m) intrusion | yes: AMR 1 into N3 0.303 m for 33.2 s, E1 0.25 m 2.4 s, N2 0.075 m 1.8 s; AMR 2 into N3 0.257 m 13.3 s, N2 0.08 m 0.6 s; AMR 3 into E2 0.202 m 2.6 s (CSV `worst_intrusion` = 0 is against the b3 reference, not 1.60 m) |
| AMR–AMR | AMR 1 drove up behind AMR 2 in the north aisle at N3: centre distance 0.674 m, Nav2 footprints overlap up to 0.031 m on 25 log ticks (t 60.8–66 s); the video shows the bumpers touching. No collision-monitor action on AMR 1 at that time. The existing criteria have no AMR–AMR contact metric, so this is NOT counted by the trial verdict — reported here as observed |
| deadlock | none (comfort_deadlock False; every AMR reached its goal) |
| congestion | yes: the 1.60 m space of N3 leaves 0.30–0.35 m residual aisle width; AMR 2 crept at ~0.05 m/s (54–67 s), AMR 1 queued behind it and then crept at 0.04–0.05 m/s until ~97 s. Same seed with B2 0.95 m: AMR 1 41.05 s, AMR 2 leg 15.98 s, AMR 1–AMR 2 footprint gap ≥ 0.593 m |

## Run 2 (`r1.60_costmap/`, same condition, run again only to record the Nav2 costmap view)

`seed1011_B2_r1.60_run2_costmap.mp4` (AMR 1 global + local costmap, Comfort Spaces, scan, plans; 1280×1376, 5 fps) and its own
camera video. Separate run, not merged: AMR 1 SUCCESS 67.42 s, AMR 2 SUCCESS 23.95 s, AMR 3 SUCCESS 29.97 s, human contact 0,
AMR 1–AMR 2 footprint overlap up to 0.028 m (3 ticks, t ≈ 61 s) — the same queueing pattern as run 1.
