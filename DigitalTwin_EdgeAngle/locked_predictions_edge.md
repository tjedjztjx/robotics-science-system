# Edge-angle test: twin predictions fixed before the real trials (2026-11-17 18:10 UTC)

Twin `DigitalTwin_EdgeAngle`, run `sim_measurements/20261117_180858_park_v1_edge/` (motor model park_v1, 10 ms
sampling, PWM 60, encoder heading hold, DN1/DN5 at +-33 mm). Firmware `LineStop_EdgeAngle_Untethered`.
Estimate = atan2(s_DN5 - s_DN1, 66 mm). Sign used for the comparison: true angle > 0 = nose turned to the RIGHT of
square-on (viewed from behind the car) = DN1 (left) reaches the tape first = estimate > 0.

| True angle | twin estimate (3 sampling phases) | twin error (est - true) |
|---|---|---|
| 0 | -1.95, -1.95, -4.01 | -2.6 (mean) |
| +15 (nose right) | 13.97, 12.00, 12.00 | -2.3 |
| +30 (nose right) | 26.45, 28.08, 28.08 | -2.5 |
| -15 (nose left) | -15.79, -17.68, -17.68 | -2.0 |
| -30 (nose left) | -31.30, -32.70, -32.70 | -2.2 |

Prediction: the estimate is biased by about **-2.3 deg** (towards "nose left") at every angle, because the car
turns slightly left while starting (start-up asymmetry; the heading hold has not fully corrected it when the car
reaches the tape), plus up to ~2 deg of 10 ms sampling quantisation. Pass rule per angle: the twin mean lies inside
the 95 % CI of the real estimate - true differences (n = 3). Not modelled: sensor footprint, different DN1/DN5
response (thresholds 1850/1750 from the 10-28 calibration), tape edge raggedness.

## Result (added 2026-11-17 ~18:42 UTC; readings 18:36-18:40, after locking)
Data: LineStop_EdgeAngle_Untethered/measurements/20261117_jcar_edgeangle_full/s042 (12 trials; 1-3 practice per J,
analysed 4-12). True angle = guide line (nominal). All real estimates are negative = DN5 first, i.e. the same side as
the twin's CCW cases; compared as magnitude error |est| - true (0 deg: signed est).
| Angle | real estimates | error mean (SD) | 95 % CI (t, n = 3) | twin | result | |bias| + 2 SD |
|---|---|---|---|---|---|---|
| 0 | 0.0, -1.70, -1.83 | -1.18 (1.02) | [-3.71, 1.36] | -2.6 | PASS | 3.2 |
| 15 | 14.42, 16.12, 13.97 | -0.16 (1.13) | [-2.98, 2.65] | +2.0 | PASS | 2.4 |
| 30 | 28.08, 29.39, 29.11 | -1.14 (0.69) | [-2.85, 0.57] | +2.2 | FAIL | 2.5 |
Use criterion (14 cm box, 2.5 cm side margin over a 20 cm approach -> 7 deg): met at all angles (2.4-3.2 deg).
Practice trial 2 (15 deg) gave 21.99 deg; placement not recorded, not analysed.
Path offset after the stop (J): 0-1.0 cm to the same side ("low") in 5 of 9 trials, consistent with the drift.
Uncertainty of the true angle from guide-line placement (~+-1-2 deg) is not included in the CIs.
