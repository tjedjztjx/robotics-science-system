# Robotics Science & Systems (SEMTM0043/42, TB-1) — Team HutongRacers

Code, raw data and analysis for the University of Bristol unit *Robotics Science & Systems*, 2026/27.
Robot: Pololu 3pi+ with M5Stack StampC3 (Arduino), plus the course Processing digital twin.
Team: J (team lead, motors / controller / twin) and Xue Yuhan (sensors / environment). Team name in every sketch:
`robot.initialise("HutongRacers")`.

Project: **repeatable box parking** (supervision 2026-11-12). The robot finds a box of unknown size made of 25 mm
black tape, measures it with its own ground sensors, and parks in the middle of it, from a start that is not
measured. Every physical run is paired with a run of the digital twin, with predictions written down before the
real run ("locked predictions").

This repository is a copy of the working course folder on J's laptop (`D:\Bristol\Robotics Science & Systems (TB-1)`),
with the same folder names, so paths in the notes still work. Compiled build output, course slides and templates,
and private notes are left out (see `.gitignore`).

## Layout

Each `LineStop_*`, `Motors_*` and `Reflectance_*` folder is one Arduino sketch (open the `.ino` in the Arduino IDE,
board M5Stack StampC3, *USB CDC On Boot = Disabled*). Its `measurements/` sub-folder holds the raw data recorded with
that exact sketch, and `analysis/` (if present) the scripts and their outputs. `DigitalTwin_*` folders are Processing 4
sketches (the course digital twin, modified).

| Stage | Firmware (robot) | Twin (Processing) | Key notes |
|---|---|---|---|
| Motor stop response (J individual report) | `Motors_StopPilot`, `Motors_StopTrials`, `Motors_StepResponse` | `DigitalTwin_LineStop` (`MotorsModel.pde`) | `EXPERIMENT_INDEX.md` section A |
| Stop at a line | `LineStop`, `LineStop_XueCar`, `LineStop_Interleaved*`, `LineStop_Brake*` | `DigitalTwin_LineStop` | `LineStop/analysis/review_20261105/session_summary.md` |
| Sensor edge profile (Xue) | `Reflectance_EdgeProfile` | — | `exports/xue_sensor_data_only/` |
| Park after the line (open / closed loop) | `LineStop_ParkAfterLine*`, `LineStop_ParkClosedLoop_Untethered*` | `DigitalTwin_Park` | `DigitalTwin_Park/locked_predictions_park*.md`, `ablation_park.md` |
| Edge angle (mapping step 1) | `LineStop_EdgeAngle_Untethered` | `DigitalTwin_EdgeAngle` | `DigitalTwin_EdgeAngle/locked_predictions_edge.md` |
| Turns and navigation | `LineStop_ParkFromAnywhere_Untethered*` (spin calibration, goto) | `DigitalTwin_ParkNav` | `notes/field_map_20261117.md` |
| Box size (mapping step 2) | `LineStop_BoxSize_Untethered` | — | `LineStop_MapPark_Untethered/PLAN_*.md` |
| Measure + park along and across (steps 3-4) | `LineStop_MapPark_Untethered`, `LineStop_MapPark2_Untethered`, `..._XueCar_...` | — | `LineStop_MapPark2_Untethered/PLAN_20261121.md` |
| Arbitrary start (align to the edge, then park) | `LineStop_MapPark3_Untethered`, `LineStop_MapPark3b_Untethered`, `..._XueCar_...` | `DigitalTwin_MapPark3` (VARIANT 2 / 3 / 3b) | `DigitalTwin_MapPark3/analysis/fit_mappark_v1.md`, `DigitalTwin_MapPark3/locked_predictions_mappark3.md` |

Other folders:
- `exports/` – data packs sent to Xue (firmware + instructions) and Xue's sensor data (`xue_sensor_data_only/`).
- `XueReturns/` – Xue's returned runs on her own car, as she sent them; `Xue_*_20261121.zip` – packs sent to Xue on 11-21.
- `media/` – run videos.
- `printable_materials/` – test sheets and the field drawing used on the floor.
- `readings_J_20261121.csv` and `*_manual_readings.csv` files – hand measurements (tape measure) taken after each run.

## Raw data format

Tethered runs (USB serial) were captured with `capture_trials.py`; untethered runs were logged to the robot's flash
and read out afterwards with `dump_flash.py` (never erases). Either way a session folder `sNNN/` (or a named folder)
contains:
- `serial_raw.log` (tethered) or `../flash_dump_raw.log` + `../manifest.csv` with a SHA-256 per file (untethered):
  the raw bytes as received. Everything else is split out of these.
- `linestop_snapshots.csv`: one row per 10 ms control update,
  `trial_num, sample_num, timestamp_ms, requested_left_pwm, requested_right_pwm, left_encoder_count, right_encoder_count, dn1..dn5, state`.
- `events.log`: `#` lines (commands, detections, phase changes, computed box size, stop decisions).
- `metadata.json`: firmware name, constants and capture time.

Encoder scale used everywhere: 2π·16 mm / 358.3 counts = 0.2806 mm per count. Hand readings: `a` = entry tape outer edge
to the front bumper, `b` = car's left side to the box's left inner edge (cm); see each folder's notes.
Failed or aborted runs are kept; they are excluded from statistics only for reasons written before the analysis.

## Re-running the analysis

```
pip install -r requirements.txt
python run_all_analysis.py          # re-runs the saved analyses into _repro/ and compares them
```
Single experiments: the `analyse_*.py` script in the sketch folder, e.g.
`python LineStop_MapPark3_Untethered/analyse_mappark3.py LineStop_MapPark3_Untethered/measurements/20261121_jcar_C`.

Digital twin (Processing 4.4): open the `DigitalTwin_*` folder in Processing and press Run, or run
`processing-java --sketch=<folder> --run`. Each run writes `sim_measurements/<date_time>_<model>/` in the same format
as the robot logs, so the same analysis scripts work on both. The motor parameter set is chosen by `MOTOR_SET`
in the main `.pde` file (every older set is kept in `configureMotors`).

## Status (2026-11-21)

Done: motor stop model, stop-at-line, park after the line (open vs closed loop), edge angle, box-size measurement,
centring along and across the box (MapPark2: 14 and 18 cm boxes 5/5 inside), first arbitrary-start runs (MapPark3).
Twin of MapPark2/3/3b with predictions locked for the 2026-11-26 demo (`DigitalTwin_MapPark3`). All 11-21 blocks are in: A, C (`LineStop_MapPark2/3_Untethered/measurements/20261121_jcar_*`), E (`LineStop_MapPark3b_Untethered/measurements/20261121_jcar_E`), Xue's B and D on her car (`XueReturns/20261121_B`, `_D`), hand readings `handreadings_20261121.csv`, videos `media/20261121/`.

Note on untethered logs: `dump_flash.py` only accepts state names made of capital letters, so rows from states with digits (e.g. `TURN1`, `TURN2`) land in `non_csv_messages.log`; `DigitalTwin_MapPark3/analysis/coast_stats.py` merges them back.

Use of AI tools: code and analysis were developed with AI assistance (Category 4, as declared in the reports).
