# Locked predictions: MapPark3b on J's car, supervision 2 demo (written 2026-11-21, before any 11-26 run)

Twin: DigitalTwin_MapPark3, `motor_set=mappark_v1`, `variant=3b`, commit of 2026-11-21. Do not change the twin before the
demo runs are measured. Field: the same 14 and 18 cm boxes (field not moved).

Start rule for the demo: car 15-35 cm before the entry tape, nose within +-10 deg of the box normal, first contact within
+-3 cm of the edge midline (the twin's success window, `analysis/fit_mappark_v1.md` point 3).

| Prediction | 14 cm box | 18 cm box | Pass rule (per run) |
|---|---|---|---|
| P1 ends fully inside, no tape touched | yes | yes | every run |
| P2 a (entry tape outer edge to bumper) | 14.4 cm | 16.3 cm | real within +-0.5 cm |
| P3 b (left inner edge to bumper centre) | 7.5 cm | 9.7 cm | real within +-0.5 cm |
| P4 measured box length (events BOX_SIZE) | 141.6 mm | 185.6 mm | within +-5 mm |
| P5 final heading (encoder) | -8.5 deg | -8.4 deg | same sign, within +-5 deg |

Expected failure to report honestly: from 11-21 blocks C/E the car tends to park ~0.5 cm SHORTER in a than the twin after
an angled start, so P2 may fail on the short side. A start outside the window (nose one way, contact on the other side,
> 20 deg) is predicted to miss the box in the twin; if shown live, the twin and the car should both fail.

## Addendum (2026-11-21 19:10 UTC, after locking, before any 11-26 run)
The twin's field was changed from two square boxes to the real lab field (3 boxes, 18 cm and 9.5 cm rotated, from
notes/field_map_20261117.md), and a display bug was fixed (the field image was drawn upside down; sensing was not
affected). Motor set and controller unchanged. Re-run of `trials_demo.csv` on the real field: 14 box a 14.3 / 14.8,
b 7.6 / 7.8; 18 box a 16.2 / 16.3, b 9.8 / 9.7; all inside. These are within the locked +-0.5 cm of P2/P3, so the
predictions above stand unchanged.
