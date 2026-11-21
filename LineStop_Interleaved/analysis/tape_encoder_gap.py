"""Tape overshoot minus encoder first-cross-to-rest, interleaved batch 2026-11-05.

Diagnostic only: PWM 100 and 140 were already seen when this was written (2026-11-11),
so the check below is not a blind test. Reads output/linestop_summary.csv (made by
LineStop/analysis/linestop_analysis.py), writes output/tape_encoder_gap.csv and
output/tape_encoder_gap_fit.csv. Trial 2 has no tape reading and drops out.

    python analysis/tape_encoder_gap.py      (from the LineStop_Interleaved folder)
"""
import math
from pathlib import Path

import numpy as np
import pandas as pd

MM = 2 * math.pi * 16.0 / 358.3
OUT = Path(__file__).resolve().parent / "output"
s = pd.read_csv(OUT / "linestop_summary.csv")
s["speed_mm_s"] = (s.left_pre_stop_speed_cps + s.right_pre_stop_speed_cps) / 2 * MM
s["gap_mm"] = s.tape_overshoot_mm - s.mean_first_cross_to_rest_mm
s["left_minus_right_coast_mm"] = s.left_coast_mm - s.right_coast_mm
d = s.dropna(subset=["gap_mm"]).copy()

per = d.groupby("drive_pwm").agg(n=("gap_mm", "size"), gap_mean_mm=("gap_mm", "mean"),
                                 gap_sd_mm=("gap_mm", "std"), speed_mm_s=("speed_mm_s", "mean"),
                                 left_minus_right_coast_mm=("left_minus_right_coast_mm", "mean"))

fit = d[d.drive_pwm.isin([80, 160])]
c, k = np.linalg.lstsq(np.c_[np.ones(len(fit)), fit.speed_mm_s ** 2], fit.gap_mm, rcond=None)[0]
per["gap_from_c_plus_kv2_mm"] = [c + k * (d[d.drive_pwm == p].speed_mm_s ** 2).mean() for p in per.index]
per["role"] = ["fit" if p in (80, 160) else "seen check" for p in per.index]

d["gap_within"] = d.gap_mm - d.groupby("drive_pwm").gap_mm.transform("mean")
d["lr_within"] = d.left_minus_right_coast_mm - d.groupby("drive_pwm").left_minus_right_coast_mm.transform("mean")
slope = np.polyfit(d.lr_within, d.gap_within, 1)[0]
r = np.corrcoef(d.lr_within, d.gap_within)[0, 1]

per.round(2).to_csv(OUT / "tape_encoder_gap.csv")
pd.DataFrame([dict(c_mm=round(c, 2), k_mm_per_mm2s2=float(f"{k:.4g}"), fit_pwm="80+160",
                   within_pwm_slope_gap_per_lr=round(slope, 2), within_pwm_r=round(r, 2),
                   n=len(d))]).to_csv(OUT / "tape_encoder_gap_fit.csv", index=False)
print(per.round(2).to_string())
print(f"gap = {c:.2f} mm + {k:.3e} * v^2   (fit on 80+160)")
print(f"within a PWM: gap vs left-minus-right coast slope {slope:.2f}, r = {r:.2f}, n = {len(d)}")
