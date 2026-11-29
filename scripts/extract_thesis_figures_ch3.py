#!/usr/bin/env python3
"""Extract the thesis chapter 3 figures from existing recordings (no generated imagery).

    python3 scripts/extract_thesis_figures_ch3.py      # -> thesis_figures/chapter3/*.png + FIGURES.json

Every PNG is one decoded frame of an existing Isaac Sim camera or Nav2 costmap recording
(scripts/costmap_recorder.py), at the frame index named below; crops and side-by-side panels
are cut from those same frames. The source videos are read only.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "thesis_figures" / "chapter3"

# (name, video, video time s, crop (x0, y0, x1, y1) or None, meta)
S1 = "results/batches/quick_lethal_vis_s1011"
S1R = "results/batches/quick_lethal_vis_s1011_r1.40_rerun"
S2 = "results/batches/261127_stage23_900_s2main/trials"
S2M = "results/batches/stage2_mvs_divider_close_r1.40/trials"
S3 = "results/batches/261127_stage23_900_s3main/trials/s1021_S3_a0.70"
FRAMES = [
    ("stage1_design_s1011_layout_camera_r0.80_t0.0", f"{S1}/videos/seed1011_B2_r0.80_lethal_vis_camera.mp4", 0.0, None,
     {"stage": 1, "use": "design", "seed": 1011, "condition": "static circle 0.80 m, lethal, AMR awareness",
      "sim_time_s": 45.0}),
    ("stage1_result_costmap_r1.40_rerun_t6.0", f"{S1R}/videos/seed1011_B2_r1.40_lethal_vis_run2_costmap.mp4", 6.0, None,
     {"stage": 1, "use": "result", "seed": 1011, "condition": "static circle 1.40 m, lethal, AMR awareness (re-run)",
      "sim_time_s": 51.0}),
    ("stage1_result_costmap_r1.60_t6.0", f"{S1}/videos/seed1011_B2_r1.60_lethal_vis_costmap.mp4", 6.0, None,
     {"stage": 1, "use": "result", "seed": 1011, "condition": "static circle 1.60 m, lethal, AMR awareness",
      "sim_time_s": 51.0}),
    ("stage2_design_engaged_rear_EN-R", f"{S2}/EN-R_w2.60_s001_S3_a0.60/20261128_0055_camera.mp4", 6.5, None,
     {"stage": 2, "use": "design", "seed": 1, "condition": "EN-R, corridor 2.6 m, alpha 0.60 of 0.95 (= 0.41 of 1.4)",
      "sim_time_s": 51.5}),
    ("stage2_design_stationary_front_ST-F", f"{S2}/ST-F_w2.60_s001_S3_a0.60/20261128_0024_camera.mp4", 6.5, None,
     {"stage": 2, "use": "design", "seed": 1, "condition": "ST-F, corridor 2.6 m, alpha 0.60 of 0.95 (= 0.41 of 1.4)",
      "sim_time_s": 51.5}),
    ("stage2_design_moving_side_MV-S", f"{S2M}/MV-S_close_a0.50/20261129_2047_camera.mp4", 7.1, None,
     {"stage": 2, "use": "design", "seed": 1, "condition": "MV-S, corridor 3.0 m, map-only divider, alpha 0.5 of 1.4",
      "sim_time_s": 32.1}),
    ("stage3_design_example_s1021_before_shift_t25.0", f"{S3}/20261129_0419_camera.mp4", 25.0, None,
     {"stage": 3, "use": "design example (earlier run of the same scenario, NOT a Stage 3 beta result)",
      "seed": 1021, "condition": "stage23_900 s3main S3_a0.70 (state-directional alpha 0.70 of 0.95), CROSSING",
      "sim_time_s": 70.0}),
    ("stage3_design_example_s1021_during_shift_t29.0", f"{S3}/20261129_0419_camera.mp4", 29.0, None,
     {"stage": 3, "use": "design example (earlier run of the same scenario, NOT a Stage 3 beta result)",
      "seed": 1021, "condition": "stage23_900 s3main S3_a0.70 (state-directional alpha 0.70 of 0.95), CROSSING",
      "sim_time_s": 74.0}),
]
STAGE2_CROP = (60, 200, 1220, 600)     # corridor band of the 1280x720 Stage 2 camera
COSTMAP_GLOBAL = (0, 0, 1280, 905)     # global-costmap panel of the 1280x1376 costmap view


def grab(video: str, t: float):
    c = cv2.VideoCapture(str(ROOT / video))
    if not c.isOpened():
        raise SystemExit(f"cannot open {video}")
    fps = c.get(cv2.CAP_PROP_FPS)
    idx = int(round(t * fps))
    c.set(cv2.CAP_PROP_POS_FRAMES, idx)
    ok, f = c.read()
    if not ok:
        raise SystemExit(f"no frame {idx} in {video}")
    return f, idx, fps


def side_by_side(imgs, gap=16):
    h = max(i.shape[0] for i in imgs)
    pads = [cv2.copyMakeBorder(i, 0, h - i.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for i in imgs]
    out = pads[0]
    for p in pads[1:]:
        out = np.hstack([out, np.full((h, gap, 3), 255, np.uint8), p])
    return out


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    meta, got = [], {}
    for name, video, t, crop, m in FRAMES:
        f, idx, fps = grab(video, t)
        cv2.imwrite(str(OUT / f"{name}.png"), f)
        got[name] = f
        meta.append({"file": f"thesis_figures/chapter3/{name}.png", "source_video": video, "frame_index": idx,
                     "video_time_s": round(idx / fps, 2), "fps": fps, "size": [f.shape[1], f.shape[0]], **m})
        if name.startswith("stage2_design"):
            x0, y0, x1, y1 = STAGE2_CROP
            cv2.imwrite(str(OUT / f"{name}_crop.png"), f[y0:y1, x0:x1])
    # comparisons
    a = got["stage1_result_costmap_r1.40_rerun_t6.0"][COSTMAP_GLOBAL[1]:COSTMAP_GLOBAL[3], COSTMAP_GLOBAL[0]:COSTMAP_GLOBAL[2]]
    b = got["stage1_result_costmap_r1.60_t6.0"][COSTMAP_GLOBAL[1]:COSTMAP_GLOBAL[3], COSTMAP_GLOBAL[0]:COSTMAP_GLOBAL[2]]
    cv2.imwrite(str(OUT / "stage1_result_costmap_r1.40_vs_r1.60_t6.0_sidebyside.png"), side_by_side([a, b]))
    x0, y0, x1, y1 = STAGE2_CROP
    cv2.imwrite(str(OUT / "stage2_design_contexts_sidebyside.png"),
                side_by_side([got[k][y0:y1, x0:x1] for k in ("stage2_design_engaged_rear_EN-R",
                                                             "stage2_design_stationary_front_ST-F",
                                                             "stage2_design_moving_side_MV-S")]))
    cv2.imwrite(str(OUT / "stage3_design_example_s1021_before_vs_during_shift_sidebyside.png"),
                side_by_side([got["stage3_design_example_s1021_before_shift_t25.0"],
                              got["stage3_design_example_s1021_during_shift_t29.0"]]))
    (OUT / "FIGURES.json").write_text(json.dumps(meta, indent=1))
    for m in meta:
        print(m["file"], m["frame_index"], m["video_time_s"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
