# LineStop_ParkAfterLine (2026-11-12, prepared, not yet run)

Purpose: Supervision 1 (Ning Zhou) goal "park in the centre of the designated area". The 11-12 reverse-brake
test (LineStop_Brake) gave almost no extra deceleration within 90 ms, so this version stops early instead.
The black tape is the box's entry line.

Behaviour (J's car, thresholds {1750, 1408, 1893}): drive at DRIVE_PWM = 120; on line confirmation store
the encoder counts and drop to SLOW_PWM = 60 (state SLOWING, yellow LED); when the mean wheel travel past
the line reaches TARGET_PAST_LINE_MM - COAST_LEAD_MM, zero PWM (state STOPPING, blue LED), log 2 s.
Safety: SLOW_TIMEOUT_MS = 3000 then zero PWM; a button press aborts with zero PWM.

Constants to set before running: TARGET_PAST_LINE_MM (from the box size; default 120 mm),
COAST_LEAD_MM (21.5 mm from the 11-05 PWM 60 floor coast; refit from a first fitting batch, then keep fixed
for the test batch). Logs: config line carries slow_pwm/target/lead; `#PARK_STOP,trial,ms,REACHED|SLOW_TIMEOUT,
dl,dr,travelled_mm=...`. Hand readings: seam to bumper centre slit (past-trigger = reading - T, T = 207.3 mm),
centre slit to right edge.
