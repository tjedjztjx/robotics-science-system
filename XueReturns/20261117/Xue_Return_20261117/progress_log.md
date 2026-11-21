# Xue session progress log (date: 2026-11-17 , start time: 14:45 , end time: 16:30 )

## Blocks done
| # | Time | Car (J/X) | Box | Controller | Firmware folder | Dump folder | Trials | Notes |
|---|---|---|---|---|---|---|---|---|
| 2 | 15:07-15:14 | X | 14 | open | ParkOpenLoop_XueCar (box 140) | measurements\20261117_xuecar_open14 | 6 | identity check OK (only s001 on flash before block); dump OK, session s002, 6 trials COMPLETE, all size_match True |
| 3 | 15:18-15:34 | J | 9.5 | closed | ParkClosedLoop_JCar (box 95) | - | 0 | NOT RUN: upload to J car failed twice (see Problems); skipped per rule 4 |
| 4 | 15:43-15:55 | X | 14 | closed | ParkClosedLoop_XueCar (box 140) | measurements\20261117_xuecar_closed14 | 5 | identity check OK (s001-s004 on flash, session s004); dump OK, s004_t01-t05 present, all size_match True |
| 6a | 16:06-16:23 | X | 9.5 | closed | ParkClosedLoop_XueCar (box 95) | measurements\20261117_xuecar_closed95 | 5 | session s006; dump OK, all size_match True. NOTE: flash has s006_t01-t07 (7 trial files) but only 5 trials were measured; which 2 files are unmeasured is still to confirm with Xue (t01 is larger, 33600 bytes) |
| 5 | | J | 18 | closed | ParkClosedLoop_JCar (box 180) | | | |

## Code edits (only BOX_INNER_LENGTH_MM is allowed)
| Time | Car | Folder | Old -> new |
|---|---|---|---|
| 15:18 | J | ParkClosedLoop_JCar | BOX_INNER_LENGTH_MM 140.0f -> 95.0f |
| 16:06 | X | ParkClosedLoop_XueCar | BOX_INNER_LENGTH_MM 140.0f -> 95.0f (block 6a) |

## Sensor spacing (task 1), mm, photo file name
- Car X, measured 16:02 with a ruler (Xue gave cm; converted): DN1-DN2: 22, DN2-DN3: 10, DN3-DN4: 10, DN4-DN5: 24, DN3 to bumper centre slit: 5 (0.5 cm as read; worth re-checking)
- Photo: (file name to be added)

## Battery / power notes

## Setup notes
- Uploaded with Arduino IDE (GUI); M5Stack boards package 3.3.10 (not 3.3.9), port COM8 for X car; settings M5StampC3, USB CDC On Boot Disabled, Default 4MB with spiffs.
- arduino-cli not found at the path in the brief, so the IDE was used instead.

## Problems
- 15:26-15:34 J car upload failed. Attempt 1: wrong port selected (COM8 = X car). Attempts 2-3 on COM3: compile OK, then 'Could not open COM3, the port is busy or doesn't exist' (OSError 22, Windows semaphore timeout). Replugged USB between tries. Block 3 skipped; nothing was written to J car's flash. code_changes\ParkClosedLoop_JCar_box95 is the version we tried to upload (never reached the car).

## Questions for J
