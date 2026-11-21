# Session notes, 2026-11-12 (J and Xue, after Supervision 1)

Written before any analysis of J's car batch. Values from J in chat.

## Site
- Two A3 sheets, portrait, short edges joined (paper seam). Same layout as 11-05.
- Paper seam to near (front) edge of black tape: 19.50 cm; to far (back) edge: 21.80 cm (tape width 2.30 cm).
- Paper seam to the far short edge of the sheet carrying the tape: 40.3 cm.
- Lateral readings: bumper centre slit to the paper's right ("R") or left ("L") long edge, cm.
- Battery voltage: not measured (no multimeter). J: treat as 4 x 1.2 V NiMH, full charge (assumption).

## Xue's car (LineStop_Interleaved2_XueCar, measurements/20261112_xuecar)
- Exploratory; locked predictions do not apply.
- Trial 1 (PWM 80) was run before the capture started: not in the serial log, no tape reading.
- Trials 2-20 all COMPLETE. Capture stopped with Ctrl+C after the sequence ended (status CAPTURE_INTERRUPTED, expected).
- Manual readings: ../../LineStop_Interleaved2_XueCar/measurements/20261112_xuecar/manual_tape_readings.csv
- T: not re-measured before the batch; 11-05 value 202.2 mm. J asked to re-measure after J's car batch.

## J's car (LineStop_Interleaved2, formal test of locked_predictions_v3.md)
- T re-measured with LineStop_Interleaved2_TCal_JCar (CALIBRATE_MODE = true, same thresholds), pushed
  by hand until the green LED comes on: 20.6, 20.7, 20.9 cm; mean T = 207.3 mm (11-05: 206.2 mm).
  Overshoot = seam reading - 207.3 mm.
- Start lateral reading: bumper centre slit to right long edge = 15 cm (J, 16:51 UTC).
- Capture 20261112_jcar: 20/20 COMPLETE, started before trial 1.
- Excluded trials and reasons (written 17:06 UTC, before analysis): none. J reported no exclusion.
  Trial 2 note from J: heading turned right, body in left half (kept).
- Correction from J (17:05 UTC): the second number is ALWAYS the distance to the RIGHT long edge,
  for both cars; the L/R labels were J's drift direction relative to the start (15 cm).

## Result vs locked_predictions_v3.md (computed 17:10 UTC; analysis/output_20261112_jcar/)
mean ± 95% CI half-width (t, n = 5), mm. Tape uses T = 207.3 mm.
| PWM | role | tape | twin | encoder | twin |
|---|---|---|---|---|---|
| 80 | control | 45.9 ± 3.9 | 40.22 FAIL | 41.9 ± 0.8 | 39.99 FAIL |
| 110 | check | 79.4 ± 2.2 | 72.40 FAIL | 71.3 ± 1.0 | 69.14 FAIL |
| 130 | check | 102.0 ± 4.9 | 96.11 FAIL | 94.0 ± 2.2 | 92.34 PASS |
| 160 | control | 130.7 ± 3.0 | 122.14 FAIL | 125.2 ± 2.2 | 119.49 FAIL |
Controls moved since 11-05 (encoder 40.2 -> 41.9 at 80, 120.0 -> 125.2 at 160), so the robot coasts
further today than on the day the twin was set from. Tape exceeds encoder by 4.0 / 8.1 / 8.0 / 5.5 mm.
All 20 trials COMPLETE; detect channel DN2 15, DN3 4, DN4 1.

## Xue's car T, re-measured AFTER her batch (17:17 UTC)
- Firmware LineStop_XueCar (calibration mode, her thresholds), COM4. Pushed by hand to green LED:
  20.50, 20.90, 20.70 cm; mean T = 207.0 mm (11-05 hand T: 202.2 mm, +4.8 mm).
- Overshoot for 20261112_xuecar uses T = 207.0 (measured after, not before, the batch).
- Result (mm, mean ± 95% CI; n = 4 at PWM 80, 5 otherwise; LineStop_Interleaved2_XueCar/analysis/output_20261112_xuecar/):
  tape 36.7±3.6 / 66.4±1.9 / 88.6±6.1 / 124.3±1.6; encoder 37.6±0.6 / 64.6±1.6 / 85.4±3.3 / 115.7±2.8
  at PWM 80 / 110 / 130 / 160. Mean to right edge 10.4 / 10.7 / 11.2 / 16.8 cm (start not recorded).
- Xue's car is left on calibration firmware.

## Reverse-brake test, J's car (LineStop_Brake, 17:24-17:33 UTC)
- Run abandoned01: 1 trial, J forgot to measure and picked the car up; kept, not analysed.
- Run b: 4 trials (BRAKE_MS 0/60/30/90), then stopped by agreement (Ctrl+C). Tape overshoot (T 207.3):
  90.9 / 85.2 / 87.7 / 87.7 mm. Encoder counts per 10 ms during -120 PWM match plain coasting, so a
  reverse pulse up to 90 ms gives almost no extra deceleration (consistent with a PWM slew/delay in the
  middleware; not yet tested). Not continued to n = 5 per level.

## Long reverse brake, J's car (LineStop_BrakeLong, 9/9 COMPLETE, ~17:40-18:00 UTC)
- Tape past trigger (T 207.3), mean of 3: brake 0 ms 90.3, 150 ms 88.9, 250 ms 76.9 mm.
- Encoder: per-10 ms counts while braking follow the plain-coast curve on both wheels; wheels reach
  zero at about 250-300 ms either way. With 250 ms brake the RIGHT wheel then turns backwards
  about 30-34 counts (8-10 mm), the left does not (larger left deadband), so the robot yaws right
  (J saw the heading turn right). Reading: the middleware ramps PWM at a fixed rate; a reverse target
  cannot speed up the slow-down until the ramp passes zero. Tape drop at 250 ms is mostly this yaw.
