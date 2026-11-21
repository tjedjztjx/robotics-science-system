# Twin predictions for the 9.5 cm and 18 cm boxes (J's car, closed loop v2), fixed before the real test

Fixed 2026-11-17 16:35 UTC. At this time no real 9.5 cm or 18 cm reading from J's car had been received or
looked at (the v2_box95 firmware had been uploaded at ~16:22 UTC; J was running it). Xue's car results
(interim report, 16:11) were seen but are a different car and are not used here.

Twin: `DigitalTwin_Park`, `MOTOR_SET = "park_v1"`, run `sim_measurements/20261117_163419_park_v1/`
(deterministic, one run per condition). Motor model RAMP (delay -> PWM ramp -> speed map, breakaway),
fitted ONLY on the 11-17 open-loop 14 cm block s007 (`LineStop_ParkAfterLine_Untethered/analysis/
fit_park_ramp.py`). Effective trigger point from the 11-12 hand T (12.3 mm past the tape edge).
Controller = firmware logic (DRIVE 120, SLOW 60, P steering 0.2 / +-20, target 60.2 + box/2 mm).

## Fit check on the 14 cm box (real data the twin could be compared with before the test)
| Condition | a real (mean of 5) | a twin | b real | b twin | heading real (encoders) | heading twin |
|---|---|---|---|---|---|---|
| open, lead 21.5 (s007 = fitting data) | 15.15 | 15.42 | 1.73 | -0.23 | 11.1..12.7 deg | 11.9 deg |
| closed, lead 21.5 (s011, not used in the fit) | 15.60 | 15.67 | 6.99 | 4.71 | -0.5..+0.4 deg | -0.8 deg |
Lateral position from dead-reckoning the real encoder logs: open 57.7..65.9 mm left (twin 62.9),
closed 13.6..17.1 mm left (twin 23.3). So the twin matches the real wheels' counts; the hand-measured b
is about 1-1.5 cm further right than the encoders imply (placement or measurement offset, not modelled).
b bias of the twin on the closed-loop 14 cm block: 4.71 - 6.99 = -2.28 cm.

## Predictions (cm; targets: 9.5 box a 12.0 b 4.75; 18 box a 16.25 b 9.0)
| Box | Firmware | a twin | b twin (raw) | b twin + 2.28 (bias from the 14 cm closed block) | heading twin | tape contact twin |
|---|---|---|---|---|---|---|
| **9.5 cm** | v2_box95 (lead 35.0) | **12.14** | 2.57 | **4.85** | -1.2 deg | yes (raw) |
| **18 cm** | v2_box180 (lead 35.0) | **16.38** | 6.68 | **8.96** | -0.6 deg | no |
| 14 cm (reference) | v2 (lead 35.0) | 14.49 | 4.68 | 6.96 | -0.1 deg | |

## Rules, fixed now
- Compare with the mean of J's 5 hand readings per box (a and b as defined in the firmware README /
  AI_BRIEF: a = entry tape outer edge -> bumper centre slit; b = bumper centre slit -> box inner side on the
  car's left). Pass if the twin value lies inside the 95 % CI of the real mean (t, n = 5). Report a, raw b and
  bias-corrected b separately, pass or fail.
- Also compare the encoder line->rest travel (twin: 9.5 box 102.1 mm, 18 box 144.5 mm) with the real logs.
- A trial is excluded only for a reason written in the notes before the analysis.
- The twin parameters are not changed after seeing the 9.5/18 cm readings; any later model change is a
  new MOTOR_SET and a new test.

## Result, 9.5 cm box (added 2026-11-17 ~16:42 UTC; readings received 16:39-16:40, after locking)
J's 5 hand readings (`LineStop_ParkClosedLoop_Untethered_v2_box95/measurements/20261117_jcar_box95_manual_readings.csv`):
- a: mean 12.64 cm, SD 0.24, 95 % CI [12.35, 12.94]. Twin 12.14 -> **FAIL** (twin about 5 mm short).
- b: mean 2.21 cm, SD 0.47, 95 % CI [1.62, 2.80]. Twin raw 2.57 -> **PASS**; bias-corrected 4.85 -> **FAIL**.
Encoder comparison pending the flash dump.

## Result, 18 cm box (added 2026-11-17 ~16:52 UTC; readings received 16:51, after locking)
J's 5 hand readings (`LineStop_ParkClosedLoop_Untethered_v2_box180/measurements/20261117_jcar_box180_manual_readings.csv`):
- a: mean 16.57 cm, SD 0.17, 95 % CI [16.37, 16.78]. Twin 16.38 -> **PASS** (at the edge; twin 2 mm short).
- b: mean 7.96 cm, SD 1.98, 95 % CI [5.49, 10.42]. Twin raw 6.68 -> **PASS**; bias-corrected 8.96 -> **PASS**.
  b rose steadily over the 5 trials (5.31, 6.50, 8.64, 10.05, 9.28): the wide CI comes from this drift,
  not random scatter; cause not known (placement, paper, battery?). Xue's 9.5 cm block showed the same rise.
Summary of the predictive test: a fails at 9.5 cm (twin 5 mm short), passes at 18 cm; raw b passes in both.
Encoder comparison pending the flash dump.

## Encoder comparison (added ~16:55 UTC after dumping s023 / s027)
- Wheel travel line -> rest: 9.5 cm real 103.8-104.9 mm (mean ~104.1) vs twin 102.1 (-2 mm);
  18 cm real 141.0-142.4 mm (mean ~142.0) vs twin 144.5 (+2.5 mm).
- Heading change start -> rest: 9.5 cm -0.7..0.0 deg (twin -1.2); 18 cm 0.0..+0.7 deg (twin -0.6).
- Lateral position by encoder dead-reckoning: 14.5-16.7 mm left in every trial of both boxes (twin 22.6 / 23.7).
- The rise of hand-measured b across the 18 cm trials (5.3 -> 10.1 cm) is NOT in the encoders (lateral
  constant within 2 mm), so it comes from placement / paper / measurement, not from the robot.

# Park from anywhere (14 cm box), predictions fixed 2026-11-17 ~17:27 UTC, before any GOTO run
Twin `DigitalTwin_ParkNav` (real field map), run `sim_measurements/20261117_172601_park_v1_nav/`, motor model
park_v1 unchanged; only new parameters from the spin calibration (s031 trials 2-6): B_eff 84.3 mm (controller
odometry and simulated body), TURN_LEAD 26.1 deg. Firmware LineStop_ParkFromAnywhere_Untethered_goto_p1 / _p2 (v3).
Twin check on the spin itself: twin coast after the turn stop 39 deg vs real 26.1 deg (twin turns coast too far;
known before the GOTO runs).
| Start | a (target 14.25) | b (target 7) | final heading error (deg) |
|---|---|---|---|
| Pose 1: map (4, 4.75) cm, heading +y | **14.29** | **4.36** | **-2.8** |
| Pose 2: map (70, 45) cm, heading +x_map | **14.27** | **7.21** | **-0.7** |
Same pass rule (inside the 95 % CI of the 5-trial real mean). Heading error measured by J if possible; otherwise
from encoder odometry (b and a are the hand readings).

## Result, start pose 1 (readings 17:38 UTC, after locking; flash session s035, 5/5 COMPLETE)
- a: mean 14.55, SD 0.06, CI [14.48, 14.61]; twin 14.29 -> FAIL (twin 2.6 mm short).
- b: mean 4.69, SD 0.91, CI [3.56, 5.83]; twin 4.36 -> PASS.
- heading error (from J's front/rear readings, + = nose toward the box's lower side): mean +3.2 deg, SD 0.9,
  CI [2.1, 4.4]; twin -2.8 -> FAIL (opposite sign; consistent with the twin's too-long turn coast).

## Result, start pose 2 (readings 17:58 UTC, after locking; flash session s039, 5/5 COMPLETE)
- a: mean 14.57, SD 0.21, CI [14.31, 14.83]; twin 14.27 -> FAIL (twin 3 mm short).
- b: mean 7.44, SD 0.14, CI [7.27, 7.61]; twin 7.21 -> FAIL (by 0.6 mm; real spread very small).
- heading error: mean +0.6 deg, SD 1.5, CI [-1.2, 2.5]; twin -0.7 -> PASS.
Note: the twin's a is ~3 mm short in every block since the 9.5 cm box (9.5 box, start 1, start 2): a systematic
offset, candidate for a diagnostic experiment (e.g. wheel radius / tape-encoder scale, trigger offset on box tape).
