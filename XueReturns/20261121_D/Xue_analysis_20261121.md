# Xue | MapPark2 parking results, 21 November 2026

X car, session s026. Trial 1 was a practice run and is excluded. Intervals are two-sided 95% Student t intervals for each mean. Differences are measured minus target.

## Parking measurements (cm)

| Box | Runs | Inside & clear | a mean [95% CI] | a difference | b mean [95% CI] | b difference |
|---|---:|---:|---|---:|---|---:|
| 14 | 5 | 5 | 14.68 [14.44, 14.92] | +0.38 | 6.34 [6.15, 6.53] | -0.71 |
| 18 (all) | 5 | 5 | 16.28 [14.87, 17.69] | -0.20 | 8.68 [8.58, 8.78] | -0.55 |
| 18 (without B10) | 4 | 4 | 16.78 [16.32, 17.23] | +0.30 | 8.70 [8.57, 8.83] | -0.53 |
| 9.5 | 3 | 0 confirmed; 1 unknown | 12.40 [12.15, 12.65] | +0.37 | 4.30 [3.40, 5.20] | -0.48 |

In the 9.5 cm box, two runs touched tape; the third cleared it but its inside status was blank. B10 retains its original hand reading (14.3 cm). Its logged longitudinal stop was 130.5 mm, within the other four stops (128.6-132.3 mm). A transcription error is plausible but unconfirmed.

## Sensor measurements (mm)

| Box (cm) | True inner | X inner mean [95% CI] | X minus true | X minus J | X tape mean | X tape minus 25 |
|---|---:|---|---:|---:|---:|---:|
| 14 | 141 | 137.82 [136.66, 138.98] | -3.18 | -3.38 | 22.26 | -2.74 |
| 18 | 184.6 | 185.66 [184.75, 186.57] | +1.06 | +1.36 | 22.06 | -2.94 |
| 9.5 | 95.5 | 95.83 [93.06, 98.60] | +0.33 | +0.13 | 22.43 | -2.57 |

X measured the 14 cm box shorter than J and the other two longer. Both underestimated tape width: X averaged 22.22 mm across 13 runs and J reported 22.4 mm, against 25 mm.

## Locked predictions

- **a shorter by 0.5 +/- 0.3 cm: FAIL.** The 18 cm mean including B10 met the boundary (-0.20 cm). The 14 and 9.5 cm means were above target, as was the 18 cm mean excluding B10.
- **b within 1 cm of target: PASS.** All 13 absolute errors were within 1 cm (largest 0.85 cm).
- **At least 4/5 inside and clear in each larger box: PASS.** Both 14 and 18 cm achieved 5/5.

![Lateral parking error by run](Xue_b_error.png)

Completed by Xue: operated the X car, measured parking positions and tape contact, documented reversing drift, and exported the robot logs. Summary statistics and figure were computed from the supplied files with AI assistance.
