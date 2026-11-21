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
