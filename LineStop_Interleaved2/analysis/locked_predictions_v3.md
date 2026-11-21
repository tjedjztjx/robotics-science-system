# Twin predictions for PWM 110 and 130, fixed before any trial at these speeds

Fixed 2026-11-11 20:40 GMT (twin run 20:32). No robot has been driven at PWM 110 or 130 yet.
Firmware for the test: `LineStop_Interleaved2` (sequence 80/110/130/160, 5 each, interleaved).
Twin: `DigitalTwin_LineStop`, `MOTOR_SET = "table_t206_v3"`, START_TRAVEL_TO_LINE_MM = 206.2,
run `sim_measurements/20261111_*_table_t206_v3/`.

What changed from `floorfit2_interleaved` (the set that failed on 11-05):
1. Settled speed per PWM taken from the measured encoder speeds at 80/100/140/160 (interleaved batch),
   linearly interpolated between them, instead of a straight line through 80 and 160.
2. Stop delay counted from the stop command: fitted delay + 13 ms. The floor fits measured the delay from
   the first STOPPING row, which on the robot comes 13 ms after the stop command (all 20 trials; 17 ms once).
   Stop rates unchanged. No tape data were used to set anything.

PWM 100 and 140 are now inside the speed table, so they are no longer checks. 80 and 160 are repeated as
same-session controls (to see whether the robot has changed since 11-05).

## Predictions

| PWM | Role | Twin dn3_past_line_edge_mm (compare with tape overshoot) | Twin first_cross_to_rest_mm (compare with encoder) |
|---|---|---:|---:|
| 80 | control | 40.22 | 39.99 |
| 110 | **check** | **72.40** | **69.14** |
| 130 | **check** | **96.11** | **92.34** |
| 160 | control | 122.14 | 119.49 |

## Rules, fixed now

- Tape test (as on 11-05): tape overshoot = front-seam reading - T. **Re-measure T before the batch** and use
  the new T. Pass at a check PWM if the twin value lies inside the 95% CI of the tape mean (t, n = 5).
- Encoder test: real `mean_first_cross_to_rest_mm` from `linestop_analysis.py`. Same pass rule.
- Both results are reported, pass or fail. A trial is excluded only for a reason written in the session notes
  before the analysis is run (e.g. timeout, robot touched, seam lifted).

## Known before the test

- Tape exceeds encoder by more at higher speed (11-05: -0.9 / +1.3 / +5.1 / +7.1 mm at 80/100/140/160,
  `LineStop_Interleaved/analysis/output/tape_encoder_gap.csv`). The twin does not model this, so the tape test
  may run a few mm low at 130; the encoder test is the cleaner test of the motor model.
- On 11-05 the left/right balance changed during the session; if the 80/160 controls move a lot, say so before
  judging 110/130.
- Battery voltage has never been measured; measure it before and after the batch.
