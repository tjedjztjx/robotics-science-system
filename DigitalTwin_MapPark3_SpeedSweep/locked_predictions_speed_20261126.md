# Locked predictions: real speed check, J car, 14 cm box (written 2026-11-26 ~16:35 UK, BEFORE any run)

Twin: DigitalTwin_MapPark3_SpeedSweep, motor_set mappark_v1, variant 3b, drive_pwm = turn_pwm = 50 / 80, all other
constants unchanged (incl. 22 mm reverse lead, 26.1 deg turn lead). Runs: sim_measurements\20261126_162324_*_pwm50_mp3b and
20261126_162356_*_pwm80_mp3b. Do not change the twin before the real runs are measured.

Firmware: LineStop_MapPark3b_PWM50_Untethered / LineStop_MapPark3b_PWM80_Untethered = MapPark3b with DRIVE_PWM, SLOW_PWM and
TURN_PWM changed to 50 / 80. Nothing else changed.
Start rule (real): square, car about 25 cm before the bottom entry tape, nose on the box normal, centred on the edge midline
(twin start: d 250 mm, angle 0, contact 0). 5 runs per speed: PWM 50 first, then PWM 80.
Targets: a* = 14.30 cm, b* = 7.05 cm.

| Prediction (square start) | PWM 50 | PWM 80 | Reference PWM 60 (twin) |
|---|---|---|---|
| P1 a (cm) | 15.5 | 13.5 | 14.3 |
| P2 b (cm) | 6.1 | 11.2 | 7.7 |
| P3 final heading (encoder, deg) | +0.2 | -26.9 | -8.1 |
| P4 inside, no tape | yes (8/9 starts in twin) | marginal (5/9 starts in twin) | yes (9/9) |
Twin spread over 9 starts (angle -10/0/10, contact -20/0/20 mm): PWM 50 a 15.4-15.6, b 3.9-6.2; PWM 80 a 9.4-15.2 (one run left the box), b 8.3-11.4.

Pass rules: a and b of the real 5-run mean within +-0.5 cm of the prediction; heading same sign and within +-5 deg;
qualitative test = direction of the bias (PWM 50: a too LONG by ~1.2 cm, b fine; PWM 80: a SHORT, b and heading large).
The main claim tested: the error is smallest at the calibration speed (PWM 60) and grows with |PWM - 60|.
