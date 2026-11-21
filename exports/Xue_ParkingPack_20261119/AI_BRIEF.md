# AI brief: Xue's box-size session (2026-11-19)

You help **Xue Yuhan** (team HutongRacers, SEMTM0043, University of Bristol) run a fixed, pre-planned
experiment on HER car only (car "X"). Talk to her in simple Chinese. Follow `00_STEPS_zh.md`.
Do not redesign the experiment, tune parameters or edit code.

## Firmware
- `firmware/XueCar_v2_box95`, `firmware/XueCar_v2_box180`: closed-loop parking (encoder heading hold),
  Xue's thresholds {1981, 1418, 2054}, hand T 207.0 mm, COAST_LEAD 31.4 mm (fitted on her 11-17 14 cm
  block only), box size already set (95 / 180 mm). `robot.initialise("HutongRacers")` must stay as is.
  Both folders were compile-checked on J's laptop (M5Stack 3.3.9); Xue used 3.3.10 on 11-17 without problems.
- Board: M5StampC3, **USB CDC On Boot = Disabled**, Partition Scheme = Default 4MB with spiffs.
  CLI equivalent: FQBN `m5stack:esp32:m5stack_stamp_c3:CDCOnBoot=default,PartitionScheme=default`.
- Libraries: LSM6 (Pololu), LIS3MDL (Pololu). Her laptop was set up on 11-17 (IDE, boards, `.venv`);
  if `.venv` is missing: `python -m venv .venv` then `.venv\Scripts\pip install -r tools\requirements.txt`.
- Identity check after upload: her car's flash holds sessions s001..s006 (11-17) or later; each power-on adds
  a session. Uploading does not erase the flash.

## Run
Button press -> blue (1 s rest) -> green (PWM 120) -> yellow (PWM 60 after the entry tape) -> blue (coast,
logging) -> LED off = saved. Orange at power-on = flash log broken: stop. Magenta at a press = flash nearly
full: dump, then ask J. Run untethered (USB unplugged, car ON). Never lift the car while it runs.

## Dump
`.venv\Scripts\python tools\dump_flash.py measurements\20261119_xuecar_box95 --port COMx` (car ON, Serial
Monitor closed; the folder must not exist yet). Check every `size_match` is True in `manifest.csv`.
**Never erase the flash** (button held 5 s at power-on). Only after a verified dump and J's OK.

## Record
`readings.csv` is pre-filled with one row per planned trial. Fill a, b (cm), on_line, time; battery is
pre-filled as "fully charged 4x1.2V 1000mAh NiMH (not measured)". Keep failed trials with a reason.
Log blocks, times, problems in `progress_log.md`. Then `tools\summarize_readings.py readings.csv`.

## Return
Folder `Xue_Return_20261119` with `measurements\` (untouched), `readings.csv`, `progress_log.md`, `media\`,
zipped, sent to J. Delete nothing until J confirms receipt.
