# Two one-variable experiments (Week 4: vary ONE condition) — written 2026-11-21 19:20 UTC

Twin: DigitalTwin_MapPark3, motor set `mappark_v1`, real lab field (commit after c3dc0b4). Nothing below was tuned
after seeing the numbers.

## 1. Box size as the independent variable (limit of validity) — MapPark2, square start, d = 200 mm
Controlled: J's car, MapPark2 firmware, PWM 60, start 20 cm square to the entry edge, same field and tape.
Independent: inner box size 95.5 / 141 / 184.6 mm. Dependent: a, b (hand, cm), inside / on tape, measured box length.
Real = 11-21 block A (n = 5 per size; 9.5: 3 valid b). Twin = `sim_measurements/*_mp2` on the real field, `trials_size.csv`.

| Box | Real a | Twin a | Real b | Twin b | Real inside | Twin inside |
|---|---|---|---|---|---|---|
| 9.5 cm (95.5) | 12.6 | 12.6 | 5.9 | 5.4 | 0/5 (all on tape, right-top) | no |
| 14 cm (141) | 14.60 | 14.3 | 7.44 | 7.5 | 5/5 | yes |
| 18 cm (184.6) | 16.34 | 16.5 | 9.64 | 9.7 | 5/5 | yes |

Reading: the twin reproduces where the method stops working. In the 9.5 box the car (95 mm wide) cannot fit in a
95.5 mm box, and after the 90 deg turn the side sensors already sit on the side tape (real and twin both find the side
line at once), so the across-box step has nothing to measure. Disclosure: mappark_v1 was fitted on block A + C encoder
data, which include these 9.5 runs, so this is a consistency check, not a held-out test.

## 2. Start angle as the independent variable — LOCKED PREDICTION (not yet run on the car)
Controlled: J's car, MapPark3b, 14 cm box entered from its RIGHT side (photo view), bumper 20 cm from the outer tape
edge, car aimed so the first contact is at the middle of the edge, PWM 60, battery charged.
Independent: start angle to the box normal: 0, +30 (nose to the car's LEFT), -30 (nose to the car's RIGHT), 5 runs each.
Dependent: a, b (hand), inside / on tape; from the log: EDGE_ANGLE estimate, ENTRY_ON heading.

| Angle | Twin a | Twin b | Twin inside | Twin entry heading |
|---|---|---|---|---|
| 0 | 14.2 | 7.7 | yes | 2.1 deg |
| +30 (nose left) | 14.1 | 7.5 | yes | 3.8 deg |
| -30 (nose right) | — | — | **NO (misses: drives through the box)** | 1.0 deg |
(+-15 deg: inside, a 14.2 / 15.1, b 7.7 / 6.8.)

Pass rules, fixed now: P1 at 0 and +30, >= 4/5 runs inside and mean a, b within 0.5 cm of the twin.
P2 at -30, the twin predicts failure: supported if >= 3/5 real runs do NOT park inside.
P3 edge-angle estimate within 3 deg of the protractor angle (11-17 result: -1.2 / -0.2 / -1.1 deg at 0/15/30).
Why the twin expects the asymmetry: after backing up 140 mm at -30 deg the heading-hold turn swings the sensor row
across the box corner, so the entry line is crossed near the side tape and the far edge is never seen. If the car
parks inside at -30, the twin's turn dynamics (no inertia, see fit_mappark_v1.md) are the first suspect.
Note: real block E run 5 (nose right ~25 deg, start 32 cm, contact not measured) parked inside, so P2 is a real risk.

### Lab sheet (about 30 min)
1. Draw the box normal and the two 30 deg lines from the middle of the 14 cm box's right edge with a protractor,
   20 cm out from the tape (pencil on the sheet).
2. Put the bumper centre on the mark and the car along the line. Order: 0, +30, -30, 0, +30, -30 ... (interleaved).
3. After each run read a and b (same definitions as 11-21), inside yes/no. Do not look at the twin numbers while measuring.
4. Dump the flash at the end (do not erase until the dump is checked).
