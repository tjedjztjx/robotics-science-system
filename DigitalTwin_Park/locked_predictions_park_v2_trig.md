# Locked predictions: 14 cm box, J's car, closed loop v2 (lead 35.0), start d0 = 200 mm

Fixed 2026-11-19 ~16:25 UTC, before any real run of firmware `LineStop_ParkClosedLoop_Untethered_v2` (box 140)
on 11-19. J's car has never run v2 on the 14 cm box (11-17 s011 was v1, lead 21.5), so this is held out
for both twin versions.

Twin versions (only difference = effective trigger point of DN2-DN4):
- `park_v1` (11-17): sensors 35.2 mm ahead of the axle (11-12 hand T). Run `sim_measurements/20261117_163419_park_v1`.
- `park_v2_trig` (11-19): 30.0 mm (fitted on the 11-19 diagnostic s048, 9.5 box only). Run `sim_measurements/20261119_162047_park_v2_trig`.

| Quantity | park_v1 | park_v2_trig |
|---|---|---|
| a (cm) | 14.49 | **14.92** |
| b raw (cm) | 4.68 | 4.67 |
| encoder start -> first SLOWING row (mm) | 224.7 | **229.0** |
| encoder line -> rest (mm) | 125.7 | 125.7 |

Pass rule (same as 11-17): the twin value lies inside the 95 % CI (t) of the real mean (5 runs, or as many as run).
Trials excluded only for reasons written before the analysis. No parameter changes after seeing the data.

## Checks on data already seen (NOT held out; for honesty)
| Block | real a | v1 a | v2_trig a |
|---|---|---|---|
| 9.5 box v2, 11-19 diag s048 (fitting data) | 12.53 | 12.14 | 12.57 |
| 9.5 box v2, 11-17 s023 | 12.64 [12.35, 12.94] | 12.14 FAIL | 12.57 PASS |
| 18 box v2, 11-17 s027 | 16.57 [16.37, 16.78] | 16.38 PASS | 16.81 FAIL (+2.4 mm) |
| 14 box v1 closed, 11-17 s011 | 15.60 | 15.67 | 16.10 |
| 14 box v1 open, 11-17 s007 (motor fit data) | 15.15 | 15.42 | 15.61 |
So moving the trigger fixes the 9.5 box but makes the 14 and 18 cm boxes worse (start distance on 11-17 was
only "about 20 cm", so part of that may be placement). The 14 cm test with d0 fixed at 200 mm decides it:
the encoder distance to the first SLOWING row (224.7 vs 229.0) does not depend on the hand readings.

## Addendum, ~16:45 UTC 2026-11-19 (still before any 14 cm run)
J's repeatability block (`../LineStop_ParkClosedLoop_Untethered_v2_box95/diag_20261119/repeatability_20261119.csv`):
hand reading SD 0.3-0.5 mm for a, b and the start distance; but the start was placed at **202.3 mm** on average
(SD 0.4), not 200. So 2.3 of the 5.2 mm trigger difference in the diagnostic came from the start position:
the real line confirmation is only ~2.9 mm later than park_v1, i.e. less than one 10 ms sample (~4.2 mm at PWM 120).
- `park_v3_trig` (sensor 32.3 mm, shift 2.9) was run: `sim_measurements/20261119_164018_park_v3_trig`. Its output is
  IDENTICAL to park_v1 (a 14.49 at 14 cm), because the twin samples the line every 10 ms and a 2.9 mm shift does not
  cross a sample. park_v2_trig (5.2 mm) crosses one sample and so over-corrects.
- Likely remaining cause: the real robot's sampling phase relative to the tape is random from run to run (real
  encoder distance to the trigger spread 228.0-231.9 mm), the twin's is fixed. Not changed yet.
- Rule for the 14 cm test, added now: J measures the actual start distance d0 once per run. The trigger comparison
  uses (encoder start -> first SLOWING row) - d0_actual vs twin (224.7 - 200 = 24.7 for v1/v3; 29.0 - 200 = 29.0 for v2).

## Result, 14 cm box (J's car, v2 lead 35, readings 17:04 UTC, flash s059 t01-t05, 5/5 COMPLETE, all size_match)
Readings `LineStop_ParkClosedLoop_Untethered_v2/measurements/20261119_jcar_box140_manual_readings.csv` (actual d0 per run).
| Quantity | real mean, 95 % CI | park_v1 (= v3) | park_v2_trig |
|---|---|---|---|
| a (cm) | 14.65 [14.46, 14.84] | 14.49 FAIL (-1.6 mm) | 14.92 FAIL (+2.7 mm) |
| b raw (cm) | 5.57 [5.33, 5.81] | 4.68 FAIL | 4.67 FAIL |
| encoder start -> first SLOWING row minus d0 (mm) | 29.3 [28.3, 30.3] | 24.7 FAIL | **29.0 PASS** |
| encoder line -> rest (mm) | 117.2 [115.8, 118.6] | 125.7 FAIL | 125.7 FAIL |
| r = (d0 + a) / encoder total | 1.000 [0.999, 1.002] | | |
- With d0 measured per run, r = 1.000: the encoder scale is right (the 0.991 in the diagnostic was the start bias).
- The trigger point of park_v2_trig is confirmed on held-out data (encoder test passes), but at 14 cm the twin's
  line -> rest travel is 8.5 mm too long, so park_v1 got a nearly right by two errors cancelling and v2 overshoots.
  The 9.5 box (11-19 diag) had line -> rest real 98.2 vs twin 97.8, so the stop-phase error depends on the box /
  travel length: next candidate (the SLOW 60 phase is longer at 14 cm). Nothing changed in the twin.
