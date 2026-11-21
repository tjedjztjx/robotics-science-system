# LineStop_Brake (2026-11-12)

Purpose: Supervision 1 (Ning Zhou, 2026-11-12) asked whether active control can make the robot stop more
accurately. This experiment tests the simplest version: when the line is detected, drive both wheels in
reverse (BRAKE_PWM = -120) for BRAKE_MS, then zero PWM. Question: how much does a short reverse pulse cut
the overshoot, and does it cause roll-back or extra drift?

Copy of `LineStop_Interleaved2` (J's car, thresholds {1750, 1408, 1893}). Unchanged: 2-sample confirm,
10 ms update, 1 s baseline, 4 s drive timeout, 2 s logging after zero PWM, 13-column CSV,
`capture_trials.py`. Changes:
- DRIVE_PWM = 120 for every trial.
- BRAKE_MS per button press, interleaved, 5 trials each:
  `0, 60, 30, 90, 90, 30, 60, 0, 30, 0, 90, 60, 60, 90, 0, 30, 30, 90, 0, 60`.
  BRAKE_MS = 0 is the control and behaves exactly like Interleaved2.
- New phase BRAKING (state column), magenta LED. Capped at 90 ms in firmware. A button press still aborts
  with zero PWM.
- Logs: `brake_ms`/`brake_pwm` in `#TRIAL_CONFIG`, `brake_ms` on `#LINE_DETECTED`, `#CMD,...,BRAKE` at the
  brake start (= detection), `#CMD,...,BRAKE_END_ZERO` and `#BRAKE_END,trial,ms,brake_ms,left,right` at
  zero PWM. The brake ends on the first 10 ms tick after BRAKE_MS, so the real pulse is up to ~10 ms longer;
  use the logged times.

Analysis note: `linestop_analysis.py` takes the first STOPPING row as the stop, which for brake trials is the
zero-PWM time, not the detection time. Use `mean_first_cross_to_rest_mm` (from first black reading to rest)
for comparison across BRAKE_MS; its pre-stop speed and coast columns include the brake for BRAKE_MS > 0.

Hand readings per trial: paper seam to bumper centre slit (overshoot = reading - T, T = 207.3 mm on
2026-11-12), centre slit to the right long edge, and whether the robot rolled backwards after braking.
