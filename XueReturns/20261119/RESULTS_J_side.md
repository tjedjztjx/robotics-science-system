# Xue's car, v2 (lead 31.4), 2026-11-19: results checked on J's laptop (~16:55 UTC)

Return merged with merge_xue_return.py (sizes all match; its summary step crashed only because the 11-19
readings.csv has no `controller` column). Use dumps `20261119_xuecar_box95` (s010) and
`20261119_xuecar_box180_try2` (s009); `20261119_xuecar_box180` is an incomplete first dump, kept.
18 cm: the pre-set plan was 5 trials, so the main result uses trials 1-5; trial 6 (extra) reported separately.

| Box | a real (5) | target | a pass? | b real | b pass? | encoder line->rest real | firmware target | heading change |
|---|---|---|---|---|---|---|---|---|
| 9.5 | 12.62 [12.34, 12.90] | 12.0 | FAIL (+6.2 mm) | 5.70 | PASS | 99.2-100.7 (mean 100.0) | 108.0 | +0.7..+1.8 deg |
| 18 | 16.00 [15.82, 16.18] | 16.25 | FAIL (-2.5 mm) | 8.20 | PASS | 134.4-138.3 (mean 136.4, t1-5) | 150.5 | -0.5..-2.1 deg |

Compare J's car v2 (11-17): 9.5 a +6.4 mm, 18 a +3.2 mm. Both cars overshoot the 9.5 cm box by ~6 mm.
By the encoders Xue's car stops 8 mm (9.5) and 14 mm (18) short of the firmware target, yet the hand a is
long at 9.5: hand position minus encoder position is +14 mm (9.5) and +11.5 mm (18), i.e. the line is confirmed
~12 mm later (in bumper position) than Xue's 11-12 hand T assumes. The 14 cm lead fit (31.4) absorbed that offset
at 14 cm only; because the coast and the offset do not scale the same way with box size, the error changes sign
between 9.5 and 18. Same mechanism as the trigger finding on J's car (11-19 diag), larger on Xue's car.
