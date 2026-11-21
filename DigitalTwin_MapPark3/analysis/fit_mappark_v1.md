# DigitalTwin_MapPark3: what was fitted, on which data, and how it compares (2026-11-21 evening)

Twin = DigitalTwin_ParkNav + a port of the MapPark2 / MapPark3 / MapPark3b firmware (`Controller.pde`, `VARIANT` = 2 / 3 / 3b,
same state names in the logs, same constants). Field: `surface.png` (14.1 and 18.46 cm inner boxes, 25 mm tape, `make_surface.py`).
Run: open in Processing 4 and press Run, or set `run_config.txt` (motor_set, variant, trials, fast, exit). Output in
`sim_measurements/<date_time>_<motor set>_mp<variant>/`, same format as the robot logs plus `sim_mappark_trials.csv`
(a, b in cm as measured by hand, inside = 95 mm car circle fully inside the inner square).

## Motor sets
- `mappark_v0` = `park_v1` (11-17 fit). Nothing from 11-21. Baseline.
- `mappark_v1` fitted ONLY on 11-21 encoder data, J's car: block A (MapPark2, s074/s075) and block C (MapPark3, s080/s082).
  Hand readings were not used in the fit. 1) floor speed at PWM 60 (left 703, right 746 counts/s); 2) stop ramp per motion
  (forward 300, reverse 330, in-place turn 358 PWM/s), from `analysis/coast_stats.py`.

## Coast after the stop command (coast_stats.py, real vs twin v1)
| Motion | Real 11-21 | Twin v1 | Twin v0 |
|---|---|---|---|
| Forward, PWM 60 | 25.3-25.9 mm at 0.20 mm/ms | 25.5 mm at 0.20 | 28.8 mm at 0.23 |
| Reverse, PWM -60 | 21.1-22.5 mm at 0.17-0.19 | 23.8 mm at 0.20 | 28.8 mm at 0.23 |
| 90 deg turn | 27.4-29.5 deg at 0.26 deg/ms | 30.3 deg at 0.27 | 39.2 deg at 0.32 |
| Small ALIGN turn (9-20 deg) | 24.0 deg (20.8-27.3, n = 30) at 0.15 | 29.6 deg at 0.24 | - |
Remaining gaps: the car reverses ~10 % slower than it drives forward (twin: same speed), and small turns are slower on
the car (no inertia in the RAMP model). Both are left as they are (J, 11-19: no chasing perfect numbers).

## Results against the 11-21 hand readings
Block A (MapPark2, square start d = 200 mm; the data v1 was fitted on, so this is a fit check, not a test):
| Box | Real a (n = 5) | Twin v1 a | Twin v0 a | Real b | Twin v1 b | Twin v0 b |
|---|---|---|---|---|---|---|
| 14 | 14.60 | 14.28 | 13.13 | 7.44 | 7.53 | 8.85 |
| 18 | 16.34 | 16.27 | 15.09 | 9.64 | 9.69 | 11.06 |

Blocks C (MapPark3) and E (MapPark3b): the start position across the box was not measured, only a note like
"35 cm, enters left, nose right ~20 deg". The trial files (`trials_C.csv`, `trials_E.csv`) put the first contact 35 mm
left/right of the edge midline. With that guess several angled starts miss the box in the twin (TIMEOUT) while all real
runs went inside, so the real contacts were probably closer to the midline. Where the twin parks, it agrees:
| | Real a | Twin v1 a | Real b | Twin v1 b |
|---|---|---|---|---|
| C, 14 box (C3) | 14.0 | 14.17 | 7.4 | 7.63 |
| C, 18 box (C7, C9, C10) | 15.7-15.8 | 16.07-16.46 | 10.1-10.3 | 9.75-9.94 |
| E, 14 box (E1, E4) | 14.5, 13.9 | 15.15, 14.14 | 7.1, 7.5 | 5.75, 7.41 |
| E, 18 box (E6, E8) | 16.1, 15.6 | 16.13, 16.14 | 10.3, 10.0 | 9.78, 9.82 |
Disclosure: the E hand readings were already in `handreadings_live.csv` when this twin was built. They were not used
for fitting, but they were seen, so E is not a clean held-out test. The clean test is the 11-26 demo
(`locked_predictions_mappark3.md`).

## What the twin explains
1. **ALIGN does not converge, on the car and in the twin.** A 9-20 deg align turn coasts ~24 deg (car) / ~30 deg (twin),
   more than the turn itself, so each correction overshoots: car errors -17.9 / +15.7 / -17.3 deg (s080 t1),
   twin -21.3 / +19.2 / -21.3 deg (C1). After 3 passes both are still 14-19 deg off. This is why MapPark3b drops ALIGN.
2. **The along-box step tolerates the residual angle.** MapPark2 re-zeroes the heading on the entry line, so both car and
   twin are within ~1 deg at ALONG_DONE and park inside if the first contact is not too far off centre.
3. **Success window** (`trials_sweep.csv`: d = 200, angle -30..30, contact -60..60 mm; `sim_measurements/*_172244_*`, `*_172315_*`):
   the twin fails when the nose points one way and the contact is on the other side (it drifts out while correcting).
   MapPark3b has a slightly larger window than MapPark3. Inside the window, twin v1 gives a 14.4 / 16.3 cm and
   b 7.5 / 9.7 cm (14 / 18 box).
4. **Open difference (not explained):** after an arbitrary start the real car parks ~0.5 cm shorter in a than after a square
   start (14 box 14.1 vs 14.6; 18 box 15.8 vs 16.3). The twin does not show this (14.4 vs 14.3). The real box length
   estimate is also shorter after angled entries (18 box 182.5 mm in C vs 186.0 in A), which explains only ~2 mm of it.

Note (2026-11-21 19:10 UTC): all runs in `sim_measurements/20261121_17*` used the earlier field with two square boxes
side by side. The twin now uses the real lab field (`make_surface.py`); start poses are given in the box frame, with an
optional 6th trial column `edge` (bottom / left / right / top as in J's photo). A display bug (field drawn upside down,
inherited from the course template's draw code) was fixed in `Simulator.pde`; sensing was always correct.
