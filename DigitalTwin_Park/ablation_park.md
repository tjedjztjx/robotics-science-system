# Ablation: which twin component closes which part of the sim-real gap (2026-11-17)

No new fitting: variants switch parts of park_v1 off (definitions in `DigitalTwin_Park.pde`,
`configureMotors`, sets `abl_A`, `abl_B`, `abl_C`, `park_v1`). Same controller, sensor trigger point and
surface for all. Runs `sim_measurements/20261117_1644*_abl_*` and `20261117_164528_park_v1` (condition list
"ablation"). Numbers in `ablation_park.csv`. Real = J's car, mean of 5 hand readings (a, b, cm) and mean
encoder heading change (deg): 14 cm open s007, 14 cm closed s011, 9.5 cm closed v2 s023.
Caveat: the 14 cm open block is the fitting data of park_v1; the other two blocks were not used in fitting.

| Variant | 14 open: a err | b err | heading (real 11.7) | 14 closed: a err | b err | 9.5 closed: a err | b err |
|---|---|---|---|---|---|---|---|
| A supplied model (linear, instant, identical wheels) | -2.83 | +5.27 | 0.0 | -3.28 | +0.01 | -3.91 | +2.54 |
| B + measured floor speeds (instant) | -2.21 | +3.45 | 7.0 | -2.62 | -0.59 | -3.42 | +2.07 |
| C + delay and PWM ramp, same both wheels | +0.19 | +2.71 | 7.6 | +0.07 | -0.96 | -0.73 | +1.72 |
| D + each wheel's own delay/ramp/breakaway (park_v1) | +0.27 | -1.96 | 11.9 | +0.07 | -2.28 | -0.50 | +0.36 |
(err = twin - real, cm; b err > 0 means the twin ends further right than the real car.)

Reading:
- Stopping position along the track (a) is set by the response over time: without delay and ramp the twin
  stops 2.2-3.9 cm short; with it, within 0.1-0.7 cm.
- Heading in open loop: identical wheels give 0 deg; the measured speed difference (1522 vs 1544 counts/s
  at PWM 120) gives 7 deg; the left wheel's later start adds the rest (11.9 vs 11.7 real).
- With closed loop the heading error is removed in every variant, so the remaining lateral error is set by
  the start-up transient and by placement. b is the least consistent metric: the 14 cm closed block is
  best matched by the supplied model, the 9.5 cm block by park_v1. Hand-measured b differs from encoder
  dead-reckoning by ~1-1.5 cm (see locked_predictions_park.md), so b needs better placement/measurement
  control before it can separate the models.
