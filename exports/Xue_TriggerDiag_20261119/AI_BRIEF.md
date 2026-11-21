# AI brief: Xue's trigger-timing diagnostic (2026-11-19, ~30 min)

Help **Xue Yuhan** (team HutongRacers, SEMTM0043) run a fixed experiment on HER car (port COM8 on 11-17/19).
Talk to her in simple Chinese, follow `00_STEPS_zh.md`. Do not change code or parameters.

- Firmware already on her car: `XueCar_v2_box95` (closed loop, Xue thresholds {1981, 1418, 2054}, lead 31.4,
  box 95). Copy in `firmware/` only for re-upload if needed (M5StampC3, USB CDC On Boot = Disabled,
  Partition Scheme = Default 4MB with spiffs). `robot.initialise("HutongRacers")` stays.
- Erasing the flash at the start is approved by J: all earlier sessions were returned and size-checked
  (XueReturns/20261119 on J's laptop). Erase = hold the button while switching on, 5 s, white -> green.
- 5 runs, 9.5 cm box, lower edge, start ~200 mm; Xue measures the actual start distance d0 (cm), then a, b, on tape.
- Dump: `tools\dump_flash.py measurements\20261119_xuecar_diag95 --port COMx --timeout 300` (60 s default is too short
  when the flash holds a lot). All `size_match` must be True.
- Analysis: `tools\diag_scale_trigger.py <dump>\sNNN readings.csv` (sNNN = the session with the 5 trials). Prints per run
  r = (d0 + a) / encoder start->rest, and the bumper position past the tape edge at the first SLOWING row.
  Reference: J's car on 11-19: r 1.000, trigger 29.3 mm past the edge (95 % CI 28.3-30.3).
- `.venv`: reuse the 11-17 one, or `python -m venv .venv` + `pip install -r tools\requirements.txt`.
- Return `Xue_Return_20261119_diag.zip` with measurements\ (untouched), readings.csv, progress_log.md.
