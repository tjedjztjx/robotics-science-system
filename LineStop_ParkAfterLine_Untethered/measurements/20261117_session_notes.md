# Session notes, 2026-11-17 (J's car, untethered parking, 14 cm box)

- Firmware LineStop_ParkAfterLine_Untethered (open loop): DRIVE 120, SLOW 60 after the entry tape,
  target 130.2 mm wheel travel past the trigger, COAST_LEAD 21.5 mm. Tape 25 mm. Run without USB.
- Dump 14:20 UTC -> 20261117_jcar_park14/. Sessions: s003, s004 = Claude's tests (s004 trial 1 = dry run
  with the robot held up; it "saw" the line at once). s005 = J's 5 real trials (all COMPLETE).
  s006 = power-on only, no trials. All files size-matched (manifest.csv).
- J (14:19): all 5 ended left of centre, on the box's tape. Hand readings (a)/(b): NOT measured (J forgot, 14:21); kept for encoder analysis only. J repeats 5 open-loop trials with readings (next session on the flash).
- Per-phase wheel difference (phase_heading_s005.csv), heading from (R-L) x 0.2806 mm / 90 mm:
  driving +11.3..+12.0 deg (right wheel ~64 counts more), slowing +1.4..+2.0 deg, coast about 0.
  Total about 13 deg to the left. Steady drive speeds L/R about 1515/1547 counts/s (2 %), so most of
  the turn happens during the start-up from rest. Wheel travel line -> rest 133.7-136.6 mm
  (target 130.2, mean +5.5 mm).
- Next: LineStop_ParkClosedLoop_Untethered = same plus encoder heading hold (P, Kp 0.2 PWM/count,
  clamp +-20 PWM) during DRIVING and SLOWING; COAST_LEAD unchanged (21.5) so only one thing changes.
- Open-loop repeat with hand readings (J 14:26 UTC), cm. (a) entry tape outer edge -> bumper centre slit,
  target 14.25; (b) bumper centre slit -> box LOWER inner side (J), target 7:
  15/1; 15.10/2.42; 15/2.83; 15.64/0.9; 15/1.5. Mean a 15.15 (+0.90), mean b 1.73 (5.3 cm off centre,
  toward the lower side = robot's left). Flash session for these: s007 in 20261117_jcar_park14_b/ (manual_tape_readings.csv there). s008 = power-on only.

## Closed loop, 14 cm box (LineStop_ParkClosedLoop_Untethered, Kp 0.2, clamp 20; same stop params)
- Dump ~14:36 UTC -> LineStop_ParkClosedLoop_Untethered/measurements/20261117_jcar_park14_closed/
  (all J-car flash files, all size-matched). s009/s010 = power-on only (s010 = Claude's boot check
  after upload). s011 = J's 5 closed-loop trials, all COMPLETE; readings in s011/manual_tape_readings.csv.
- Hand readings (cm): a 15.5/15.5/15.5/15.5/16 (mean 15.60, +1.35); b 7.62/6.5/7/8.12/5.7 (mean 6.99,
  SD 0.95; target 7).
- Open vs closed: heading change start->rest from encoders 11.1..12.7 deg (s007) vs -0.5..+0.4 deg (s011);
  b mean 1.73 -> 6.99 cm. Wheel travel line->rest about 135.5 mm in both (target 130.2).
  a is larger closed-loop (15.15 -> 15.60) because the car is straight, not turned.
- Fit from this block (14 cm only): COAST_LEAD 21.5 -> 35.0 mm (+13.5 = mean a error) in a NEW version
  LineStop_ParkClosedLoop_Untethered_v2. 9.5 cm and 18 cm boxes with v2 are held-out checks.

## Later on 11-17 (J alone; Xue's interim report 16:11, final report + return zip 16:39; J ran everything after that)
- 16:22-16:52 J's car, closed loop v2: 9.5 cm box (s023) and 18 cm box (s027), 5 each; results vs twin in
  DigitalTwin_Park/locked_predictions_park.md. Ablation of twin components: DigitalTwin_Park/ablation_park.md.
- ~17:05-17:15 spin calibration (LineStop_ParkFromAnywhere_Untethered_spin, s031): B_eff 84.3 mm, turn coast 26.1 deg.
- J wiped the flash (button hold) ~17:28 after all earlier sessions were dumped and size-checked
  (complete copy: LineStop_ParkFromAnywhere_Untethered_spin/measurements/20261117_jcar_spin).
- 17:28-17:58 park from anywhere, 14 cm box: start 1 (s035) and start 2 (s039), 5 each; results in the same file.
- Serial-pose variant (LineStop_ParkFromAnywhere_Untethered_serialpose) built, NOT uploaded: J wants scanning instead.
- ~18:05 LineStop_EdgeAngle_Untethered uploaded (edge-angle estimate from DN1..DN5), first block of scan-parking.
