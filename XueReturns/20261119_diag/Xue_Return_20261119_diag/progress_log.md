# Xue progress log (2026-11-19, start: ~15:50 , end: ~16:45 )

## Blocks
| Box | Firmware folder | Upload time | Trials | Dump folder | size_match all True? | Notes |
|---|---|---|---|---|---|---|
| 18 | XueCar_v2_box180 | ~16:00 | 6 (5 planned + 1 extra), flash s009_t01-t06 | measurements\20261119_xuecar_box180_try2 | yes (32 files) | Done FIRST (order swapped, Xue's choice). First dump measurements\20261119_xuecar_box180 is INCOMPLETE (only s009_t06 parsed) - see Problems. Use _try2. |
| 9.5 | XueCar_v2_box95 | ~16:30 | 5, flash s010_t01-t05 | measurements\20261119_xuecar_box95 | yes (38 files) | dumped with --timeout 300 |

Time column in readings.csv = time Xue reported each reading (approx., within ~1 min of the run).

## Battery
All trials: fully charged 4x1.2V 1000mAh NiMH (not measured). Battery changes: none

## Problems
- Order swapped: 18 cm block run before 9.5 cm. No code changed, no parameter changed.
- 18 cm: one extra (6th) run, s009_t06 = readings row X,6,18. Not in the plan. Summary below is given both with all 6 and with the planned first 5; the pass/fail result is the same.
- .venv missing in the 11-19 pack folder. Used the 11-17 venv instead (no install):
  D:\Claude\BRISTOL STUDY\robotic system\Xue_ParkingPack_20261117\Xue_ParkingPack_20261117\.venv\Scripts\python
- First 18 cm dump (default --timeout 60) printed DUMP_END but manifest listed only s009_t06.log. A read-only 'L' listing showed every file still on the car (s001..s009_t06). The flash now holds ~720 KB, which takes more than 60 s at 115200 baud; probably the cause. Re-dumped as measurements\20261119_xuecar_box180_try2 with --timeout 300: all 32 files, all size_match True. The incomplete first folder is kept untouched.
- Whether each value was measured twice was not confirmed for every trial.
- Flash NOT erased.

## Summary (output of tools\summarize_readings.py)
### All rows (18 cm uses 6 trials)
```
== box 9.5 cm: 5 trials used, 0 without readings
  a: mean 12.62 cm, SD 0.23, 95% CI [12.34, 12.90], target 12.0 -> FAIL (mean - target +0.62 cm)
  b: mean 5.70 cm, SD 1.01, 95% CI [4.44, 6.96], target 4.75 -> PASS (mean - target +0.95 cm)
  on tape: 4 of 5
== box 18 cm: 6 trials used, 0 without readings
  a: mean 16.00 cm, SD 0.13, 95% CI [15.87, 16.13], target 16.25 -> FAIL (mean - target -0.25 cm)
  b: mean 8.42 cm, SD 1.50, 95% CI [6.84, 9.99], target 9.0 -> PASS (mean - target -0.58 cm)
  on tape: 0 of 6
```
### Planned trials only (18 cm uses trials 1-5)
```
== box 9.5 cm: 5 trials used, 0 without readings
  a: mean 12.62 cm, SD 0.23, 95% CI [12.34, 12.90], target 12.0 -> FAIL (mean - target +0.62 cm)
  b: mean 5.70 cm, SD 1.01, 95% CI [4.44, 6.96], target 4.75 -> PASS (mean - target +0.95 cm)
  on tape: 4 of 5
== box 18 cm: 5 trials used, 0 without readings
  a: mean 16.00 cm, SD 0.14, 95% CI [15.82, 16.18], target 16.25 -> FAIL (mean - target -0.25 cm)
  b: mean 8.20 cm, SD 1.57, 95% CI [6.25, 10.15], target 9.0 -> PASS (mean - target -0.80 cm)
  on tape: 0 of 5
```

## Questions for J
- 18 cm: use 5 planned trials or all 6? (result is the same either way)
- a FAILS the pre-set CI rule in both boxes: 9.5 cm +0.62 cm (too far), 18 cm -0.25 cm (too short). Same sign pattern as J's v2 at 9.5 cm (+6 mm). b passes in both.
- 18 cm b grew 5.5 -> 8.3 -> 8.7 -> 9.5 -> 9.0 (-> 9.5); first trial much further left.
- OK to erase the flash now? (not done)
