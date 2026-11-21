# Session notes: 20261105_reversed_pwm080 (direction test)
- J's robot, 2026-11-05 ~18:43, LineStop PWM 80, same site.
- Trials 1-3: robot turned round, bumper seam about 350 mm from the paper seam, driving back across the tape. Trials 4-6: normal direction from the paper seam.
- Steady-speed ratio L/R (from 400 ms after drive start to the stop): reversed 0.863, 0.966, 0.956; normal 1.112, 1.093, 1.061. The faster wheel swaps with direction.
- Caveats: n = 3 each; reversed runs are short (about 700 ms, 145 mm) so the steady window is short; the reversed runs cover a different part of the paper; start heading in the reversed runs was set by eye.
- Correction, 18:47: J observed trial 1 veered left and trials 2-6 veered right. Left-minus-right travel at 140 mm: reversed -16.8, +12.6, +7.0; normal +13.2, +9.0, +7.9. Only 1 of 3 reversed runs changed direction, so the test does not show that direction controls the veer. The time pattern of the L/R ratio is mirrored in reversed runs 2-3 (left faster early, right faster late; normal runs the opposite), meaning unclear.
- J and Xue together (J, 18:47).
