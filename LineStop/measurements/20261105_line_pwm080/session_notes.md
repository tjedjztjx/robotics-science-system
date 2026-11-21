# Session notes: 20261105_line_pwm080
- Date: 2026-11-05. Operator: J, alone.
- Site: same two A3 sheets on the same wood desk as the 2026-10-28 session, tape 212 mm from paper seam (J confirmed).
- Trigger reference T = 222 mm (measured 2026-10-28, not re-measured today). Overshoot = seam reading - 222.
- Battery voltage: not measured (no multimeter). Pre-stop speed per trial is the only proxy.
- Calibration: dedicated calibration firmware not re-run; thresholds 1750/1408/1893 checked against white/black readings in trial data.
- Lateral column: bumper seam to paper side edge, mm; used for left drift.

## Outcome: excluded run (J: "first attempt failed, do not count")
- Firmware trial 1 ended TIMEOUT: no black reading while driving (max DN2/3/4 = 742/613/916, thresholds 1750/1408/1893).
- Mean speed about 370/340 counts/s (L/R, samples 140-440), versus 848/1010 in 20261029_line_pwm080_check2. Cause not established.
- Capture was force-stopped to restart, so only serial_raw.log exists here (no metadata.json, events.log or CSV). Kept as raw record.
