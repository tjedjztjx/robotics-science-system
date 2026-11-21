# Diagnostic 2026-11-19 (J's car): why is the twin's a about 3 mm short?

Fixed 2026-11-19 ~15:50 UTC, before any trial of this block.

## Observation (11-17, locked tests)
Twin a is short in every block since the 9.5 cm box: 9.5 box -5 mm, 18 box -2 mm, start pose 1 -2.6 mm,
start pose 2 -3 mm. Encoder line->rest travel matches the twin within +-2.5 mm, so the gap is NOT in the
wheel travel the encoders see. Two candidate causes:
- **H1 scale**: the car moves more per encoder count than the 0.2806 mm/count the twin and firmware assume
  (wheel radius / slip). 3-5 mm over ~330 mm start->rest = 1-1.5 %.
- **H2 trigger position**: the bumper is further past the tape than the twin assumes when the line is confirmed.

## Method (one change only: the start distance is fixed and measured)
- Firmware `LineStop_ParkClosedLoop_Untethered_v2_box95`, **unchanged** from 11-17 (lead 35.0, box 95).
- Same 9.5 cm box. Entry edge: the LOWER edge in J's field photo (the one marked 12.8); the 11-17 entry edge was not recorded (J 15:52 UTC). Twin start is also 200 mm before the tape. Start: bumper centre slit exactly **d0 = 200 mm** before the
  entry tape near (outer) edge, measured with the ruler, square to the edge. Mark the spot on the paper.
- 10 trials. Hand reading per trial: a (tape near edge -> bumper slit, cm), b, on tape. Each read twice.
- Battery: fully charged 4x1.2 V 1000 mAh NiMH, not measured.
- Dump the flash afterwards to `../measurements/20261119_jcar_diag95/`.

## Analysis (`diag_scale_trigger.py`)
- r = (d0 + a) / encoder start->rest. Twin and firmware assume r = 1.000.
  **H1 supported** if 1.000 is outside the 95 % CI of mean r AND r - 1 explains most of the a gap.
- trigger_past_edge = encoder start->first SLOWING row x r - d0. Compared afterwards with a twin run from
  the same d0 = 200 mm (twin parameters NOT changed). **H2 supported** if r is consistent with 1 and the
  real trigger position is ~3-5 mm further than the twin's.
- Hand-reading error (+-1 mm per reading) limits r to about +-0.5 % per trial; 10 trials give ~+-0.2 %.
- No twin parameter is changed on this data within this test; any fix is a new MOTOR_SET and needs a new check.

## Result (added 2026-11-19 ~16:25 UTC)
Data: flash session s048 trials 1-14 (`../measurements/20261119_jcar_diag95/`, all size_match True), hand readings
`manual_readings_20261119.csv` (J 16:16 UTC; 14 runs, not 10; runs 1-5 started shifted sideways to the right,
noted by J before analysis; all on the tape). Results below for runs 6-14 (correct placement); all 14 agree.
| Quantity | Real (6-14, n=9) | Twin park_v1, box 95, same d0 200 mm (sim 20261117_163419 trial 4) |
|---|---|---|
| a (cm) | 12.53 (all 14: 12.55) | 12.14 |
| encoder start -> first SLOWING row (mm) | 229.9 | 224.7 |
| encoder start -> rest (mm) | 328.1 | 322.5 |
| r = hand total / encoder total | 0.991, 95 % CI [0.988, 0.994] -> 1.000 outside | ~0.997 |
| bumper past tape edge at first SLOWING row, r = 1 (mm) | 29.8, CI [28.9, 30.7] | 24.7 |
- **H1 (scale) rejected**: r < 1, i.e. the car moves slightly LESS than the encoders say, which would make the
  real a shorter, not longer. (r - 1 = -0.9 % is also within what a ~3 mm error in placing d0 could give.)
- **H2 (trigger) supported**: by the encoders the real car confirms the line ~5 mm later than the twin
  (229.9 vs 224.7 mm from the same start); about one 10 ms sample at ~420 mm/s. Line -> rest travel matches
  (98.2 real vs 97.8 twin). So the twin's a gap comes from WHERE the line is confirmed, not from the stop.
- Not changed in the twin. Candidate fix (new MOTOR_SET / sensor set, needs a new held-out test): move the
  effective trigger ~5 mm later (sensor position / detection latency on the 25 mm box tape vs the 11-12 T).
- 16:27 UTC flash full (151 KB free) -> full dump 20261119_jcar_before_erase (54 files OK), then J erased by button hold.
