# LineStop_ParkAfterLine_Untethered (2026-11-17)

Same controller as `LineStop_ParkAfterLine` (14 cm box, tape 25 mm, DRIVE 120 / SLOW 60, COAST_LEAD 21.5 mm).
Added `FlashLog.*` so trials can run without the USB cable (J's request; the cable may drag the robot).

- Everything still prints to Serial. Each trial (#TRIAL_BEGIN .. #TRIAL_END) is buffered in RAM (96 KB on
  J's car; a trial is ~22-40 KB) and written to LittleFS as `/sNNN_tTT.log` only after #TRIAL_END.
  Boot lines go to `/sNNN_t00.log`. NNN = power-on counter, so nothing is overwritten. Never auto-erased.
- Refuses trials (`#REFUSED,FLASH_NEARLY_FULL`, magenta LED) when < 200 KB free (of 1.4 MB).
- Erase: hold the button while switching on, keep holding 5 s (white LED -> green). Dump first.
- Orange LED for 1.5 s at power-on = flash log not working.
- Dump: plug USB in (robot stays on), then
  `python dump_flash.py measurements\<folder> --port COM3`
  -> `flash_dump_raw.log`, `manifest.csv` (size + sha256 per file), and one capture-style folder per session.
- Partition scheme: default (1.5 MB SPIFFS partition, used by LittleFS). FQBN
  `m5stack:esp32:m5stack_stamp_c3:CDCOnBoot=default,PartitionScheme=default`.

Check 2026-11-17: boot record and one dry trial (369 rows) dumped from flash were byte-identical to the
Serial capture of the same run (scratchpad dumptest2). Sessions s003/s004 on the flash are these tests.
Note: lifting the robot makes the sensors read dark, so it "sees" a line at once.
