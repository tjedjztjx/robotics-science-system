# AI brief: Xue's 2-hour parking session (2026-11-17 pack)

You are helping **Xue Yuhan** (team HutongRacers, SEMTM0043 Robotics Science & Systems, University of
Bristol) run a short, pre-planned robot experiment alone on her Windows laptop. Her teammate J wrote the
code (with AI help) and will analyse the data later. **Your job: set up, upload the right firmware to the
right car, help her run the trials in `XUE_TASKS_zh.md`, copy the data off the robot, and package it with
`RETURN.md`.** Talk to Xue in simple Chinese. Do not redesign the experiment or tune parameters.

## Context (short)
- Robot: Pololu 3Pi+ with an M5Stamp C3 (ESP32-C3) on top, talking to the 3Pi+ middleware over I2C.
  `robot.initialise("HutongRacers")` must stay exactly as is (both cars).
- Group project "Repeatable Parking". Supervisor Ning Zhou (11-12) asked for: park in the centre of a
  marked box, try closed-loop control, later start from arbitrary positions.
- Earlier result: after hitting the entry tape the robot drops to PWM 60 and stops early by a predicted
  coast distance. On J's car, open loop ended ~13 deg turned left (b = 1.73 cm vs target 7); an encoder
  heading hold (closed loop) fixed it (b = 6.99 cm). Today repeats this on Xue's car and checks the
  other two box sizes on J's car.

## The two cars (they look alike: label them with tape BEFORE anything else)
| Car | Thresholds (DN2, DN3, DN4) | Folders to use |
|---|---|---|
| **J's car** ("J") | {1750, 1408, 1893} | `firmware/ParkOpenLoop_JCar`, `firmware/ParkClosedLoop_JCar` |
| **Xue's car** ("X") | {1981, 1418, 2054} | `firmware/ParkOpenLoop_XueCar`, `firmware/ParkClosedLoop_XueCar` |
Uploading the wrong car's firmware gives wrong line detection. Identity check after every upload: send
`L` over serial (see Dump) — **J's car already holds files `s003_...` to `s011_...` (or later)**; Xue's car
starts at session 1. If that does not match the label, stop and ask Xue.

## What the firmware does (all four folders)
Button press -> 1 s rest (blue LED) -> drive straight at PWM 120 (green) -> 2 consecutive samples above
threshold on DN2/DN3/DN4 = entry tape -> PWM 60 (yellow) -> when the mean wheel travel since the tape
reaches `TARGET_PAST_LINE_MM - COAST_LEAD_MM`, zero PWM -> 2 s logging while it coasts (blue) -> LED off =
trial finished **and saved to flash**. A press during a trial aborts it (zero PWM).
- `TARGET_PAST_LINE_MM = 25 (tape) + BOX_INNER_LENGTH_MM/2 + 47.5 (half car) - trigger offset`, trigger offset
  = `T_TRIGGER_FROM_SEAM_MM - 195` (J 12.3 mm, Xue 12.0 mm).
- Closed loop only: every 10 ms, `u = 0.2 * ((R - R0) - (L - L0))` counts since start, clamped +-20 PWM;
  left = base + u, right = base - u. Holds the starting heading.
- `ParkClosedLoop_JCar` is **v2**: COAST_LEAD 35.0 mm (fitted by J on the 14 cm box). Xue-car versions use
  21.5 mm (not fitted to her car — that is intended; do not change it).
- **Only allowed edit:** `BOX_INNER_LENGTH_MM` in `Controller.h` = `95.0f`, `140.0f` or `180.0f` for the
  9.5 / 14 / 18 cm box. Write every edit in `progress_log.md` (time, car, folder, old -> new value).

LED: blue = rest/coast, green = fast, yellow = slow after the tape, off = saved. Orange 1.5 s at power-on =
flash log not working (stop, tell Xue). Magenta at a press = flash nearly full (dump, then ask J).

## Setup (Windows), once
1. Arduino IDE 2.x. File > Preferences > Additional boards manager URLs:
   `https://static-cdn.m5stack.com/resource/arduino/package_m5stack_index.json`.
   Boards Manager: install **M5Stack** version **3.3.9** (used by J; 3.3.10 probably works but is untested).
2. Library Manager: **LSM6** (Pololu, 2.0.1) and **LIS3MDL** (Pololu, 2.0.0).
3. Board settings: FQBN `m5stack:esp32:m5stack_stamp_c3` (M5StampC3), **USB CDC On Boot = Disabled**,
   **Partition Scheme = Default 4MB with spiffs** (LittleFS uses that partition). With the CLI bundled in
   the IDE (`C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`):
   `arduino-cli compile -b m5stack:esp32:m5stack_stamp_c3:CDCOnBoot=default,PartitionScheme=default <folder>`
   `arduino-cli upload  -b m5stack:esp32:m5stack_stamp_c3:CDCOnBoot=default,PartitionScheme=default -p COMx <folder>`
   (`CDCOnBoot=default` is the "Disabled" option.) `arduino-cli board list` shows the port.
4. Python 3: `python -m venv .venv`, `.venv\Scripts\pip install -r tools\requirements.txt`.
5. The robot's power switch must be ON for motors; USB alone powers only the Stamp. Close the Serial
   Monitor before uploading or dumping, and release the port straight after (J's rule).

## Running untethered
Upload with USB, then **unplug USB**, keep the car ON (or switch off/on: a new session number starts,
nothing is overwritten). Place the car, press the button once per trial. **Never lift the car while it
runs** (lifted sensors read "black"). Xue writes readings after each trial (see Measurements).

## Dump (copy the data off the car) — do this before switching cars and at the end
Plug USB in with the car still ON, Serial Monitor closed:
`.venv\Scripts\python tools\dump_flash.py measurements\<YYYYMMDD>_<car>_<block> --port COMx`
(e.g. `measurements\20261117_xuecar_open14`). It sends `D`, saves `flash_dump_raw.log`,
`manifest.csv` (size + sha256 per file; check every `size_match` is True) and one folder per session.
Each dump copies the whole flash (old sessions included): that is fine. `L` instead of `D` only lists
files (a serial terminal or a 3-line pyserial script can send it).
**Never erase the flash.** (Erase = hold the button while switching on for 5 s. Not needed today. If it
ever seems needed: only after a successful dump with all sizes matching, and ask J first.)

## Field map (cm; origin = bottom-right corner of the 6-sheet field, x to the LEFT, y UP)
| Box (inner) | Centre (x, y) | Rotation |
|---|---|---|
| 14 cm | (64, 15.6) | 0 deg |
| 9.5 cm | (65.12, 73.71) | ~30.7 deg (lower edge rises to the right in J's photo) |
| 18 cm | (20, 43.8) | ~23.4 deg |
Tape 2.5 cm wide. Car 9 cm wide (track), 9.5 cm long. J's start pose for future work: (4, 4.75), heading +y.

## Placement and measurements (same as J's)
- Place the car about **20 cm before the chosen entry edge**, square to that edge (follow the box, not the
  paper), bumper centre slit on the edge's midpoint. Use the same entry edge for every trial of a block.
- After the LED goes off, measure in cm:
  - **a** = entry tape OUTER edge -> bumper centre slit, along the driving direction.
    Target **12.0 / 14.25 / 16.25** for the 9.5 / 14 / 18 cm box.
  - **b** = bumper centre slit -> the box's inner side on the car's LEFT, perpendicular to that side.
    Target **4.75 / 7 / 9** (half the box). Negative if the slit is past that side.
  - `on_line` = yes if any part of the car touches the tape.
- Record in `templates/readings.csv` (copy it to the return folder), one row per trial, including failed or
  aborted trials with the reason in `notes`.

## Rules
1. Do not change any parameter between groups that are compared (open vs closed, car vs car), except
   `BOX_INNER_LENGTH_MM` as above. No tuning.
2. Never delete or overwrite raw data or dump folders. A bad trial stays; write why in `notes` before
   any analysis.
3. Record time, and battery changes (if batteries are swapped or the car gets slow) in `progress_log.md`.
4. If something breaks (no line detection, FAULT messages, orange LED, upload fails twice): stop that
   block, write what happened, move to the next block or finish with a dump. Do not improvise new code.
5. Xue must be able to explain what she did: keep explanations short and concrete.
6. Finish with `RETURN.md` at least 15 minutes before the 2 hours end.
