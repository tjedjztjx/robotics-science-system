# Floor line-stop trials, 2026-11-05 (J, alone)

Site: flipped A3 paper, same desk, tape 193.5 mm from seam, T = 206.2 mm (206.0, 205.5, 207.0). Overshoot = seam reading - 206.2.
Order run: PWM80, PWM160, PWM120. Battery voltage not measured.

| PWM | n | Tape mean mm | SD | 95% CI | Encoder first-cross to rest mm | Twin x mm | Twin encoder mm |
|---|---|---|---|---|---|---|---|
| 80 | 10 | 37.3 | 0.55 | +-0.39 | 40.1 | 38.74 | 39.4 |
| 120 (held out) | 10 | 80.7 | 2.40 | +-1.72 | 81.0 | 75.56 | 76.4 |
| 160 | 10 | 114.4 | 2.73 | +-1.95 | 122.3 | 112.09 | 117.2 |

Twin parameters come from wheels-off-floor data and were not re-fitted to these trials. Twin runs used a 222 mm start distance; today's T is 206.2 mm.
Excluded raw runs: 20261105_line_pwm080, 20261105_line_pwm080_batch01 (timeouts; J attributes them to the lifted seam).
Open: lateral column has no recorded start value, so drift in mm is not computed.

## Twin re-run at the new site (20261105_162141_delay_slew_t206, start 206.2 mm, model parameters unchanged)

| PWM | Tape mean mm | Twin dn3_past_line_edge_mm | Twin first_cross_to_rest_mm |
|---|---|---|---|
| 80 | 37.27 | 38.85 | 38.81 |
| 120 (held out) | 80.71 | 79.31 | 75.61 |
| 160 | 114.39 | 114.40 | 112.68 |

dn3_past_line_edge_mm matches how T was defined (robot pushed straight until the first sensor sees tape), so it is the closer counterpart to the tape overshoot. This metric was singled out after the PWM120 tape result had been seen, which must be disclosed in any report. Twin parameters were still not fitted to floor data.

## Floor fit (fit PWM 80/160; PWM 120 predicted). Code: analysis/floor_fit.py, results: floor_fit_results.csv

Stop model: L d = 57.5 ms, S = 6074 counts/s^2; R d = 50.6 ms, S = 7208 counts/s^2.

Coast at PWM 120, given that trial set's measured pre-stop speed (mm, wheel L / R):
observed 72.42 / 69.84; floor fit 72.50 / 69.12 (error +0.08 / -0.72); airborne params 66.84 / 63.61 (error -5.58 / -6.23).

Two-point floor speed line at PWM 120: predicted 1376 / 1530, observed 1456 / 1555 counts/s (L / R). Steady speed is not linear between 80 and 160.

Twin with floor-fit params (20261105_163153_floorfit_t206), dn3_past_line_edge_mm vs tape:
PWM 80: 34.06 vs 37.27; PWM 120: 67.67 vs 80.71; PWM 160: 109.82 vs 114.39.
The earlier closer match with airborne parameters (79.31 at PWM 120) therefore reflects offsetting errors, not a validated model.
Twin rest_y: 37 / 49 / 63 mm; measured left drift 65 / 86 / 122 mm (different reference points).

J confirmed all work up to 16:30 on 2026-11-05 was done alone; Xue arrived with her robot then.

## Left-right change on J's robot, PWM 80, same firmware source (L minus R wheel travel to stop, mm)
15:22 UTC: -22.7 to -27.8 (n=10). 17:37: +18.5, +25.0, +19.1. 17:42, after restart: +24.1, +18.5, +12.3. 18:07: +7.6, -1.4, -3.4. 18:09, same boot: +0.8, -5.9, -0.6.
Mean travel to stop stayed 206.5 to 218.3 mm throughout, so start placement is not indicated. Stamp firmware has no random or persistent state and sends one equal PWM command. The 3Pi+ middleware is closed and cannot be ruled out. Cause not established.

## Direction test, 18:43 (20261105_reversed_pwm080)
Steady-speed ratio L/R at PWM 80: reversed 0.86-0.97, normal 1.06-1.11. Corrected: by left-minus-right travel at 140 mm, only 1 of 3 reversed runs veered the other way (J saw the same), so direction does not explain the veer. The L/R time pattern is mirrored in two reversed runs; meaning unclear. n = 3 each, short reversed runs, different part of the paper.
