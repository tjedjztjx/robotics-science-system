# Twin predictions fixed before the interleaved tape readings were read

Fixed 2026-11-05 18:37 GMT. Tape readings for 20261105_interleaved not yet received.
Twin run: DigitalTwin_LineStop/sim_measurements/20261105_183638_floorfit2_interleaved (start 206.2 mm).
Parameters: fitted from encoders on PWM 80 and 160 only (fit_params.csv).
Comparison, chosen in advance: tape overshoot (reading - T) against twin dn3_past_line_edge_mm.

| PWM | Role | Twin dn3_past_line_edge_mm |
|---|---|---:|
| 80 | fit | 36.67 |
| 100 | check | 52.21 |
| 140 | check | 92.71 |
| 160 | fit | 114.88 |

Known before the tape readings: the two-point speed line under-predicts encoder speed at both check PWMs (L 1243 vs 1278, R 1175 vs 1207 at PWM 100; L 1736 vs 1855, R 1659 vs 1730 at PWM 140), so these predictions are expected to run low. T = 206.2 mm was measured at 15:20 and has not been re-checked.

## Result (added after the tape readings, 2026-11-05 ~18:40)

| PWM | Role | n | Tape overshoot mean (SD, 95% CI) | Twin | Twin - tape |
|---|---|---:|---|---:|---:|
| 80 | fit | 5 | 39.3 (1.61, +-2.0) | 36.67 | -2.7 |
| 100 | check | 5 | 61.1 (3.10, +-3.8) | 52.21 | -8.9 |
| 140 | check | 4 | 109.0 (4.74, +-7.5) | 92.71 | -16.3 |
| 160 | fit | 5 | 127.0 (3.17, +-3.9) | 114.88 | -12.2 |

By the rule fixed in advance, the twin fails at both check PWMs. Contributing parts seen in the data:
- Two-point speed line is low at 100 and 140 (stated before the readings).
- Tape minus encoder first-cross-to-rest grows with speed: -0.9, +1.3, +5.1, +7.1 mm (PWM 80, 100, 140, 160).
- The twin is low even at the fit PWMs, so some step between detection and rest is not reproduced; not yet traced.
- The stop model alone, given each trial's measured speed, predicts encoder coast at the check PWMs within about 1.5 mm at 100 and 3 mm at 140 (medians), see encoder_check.csv.
Lateral: all second numbers read as distance to the right edge (J's note). Right drift 64.6 / 45.6 / 28.7 / 14.0 mm; correlates with encoder left-minus-right travel, r = 0.79, n = 18.
