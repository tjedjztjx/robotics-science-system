# DigitalTwin_Park (2026-11-17)

Copy of `DigitalTwin_LineStop` (which is unchanged) for the box-parking task.

Changes:
- `Controller.pde`: rewritten to mirror J's parking firmware (open loop / closed loop, boxes 95/140/180 mm,
  coast lead 21.5 or 35.0 mm). Writes `sim_measurements/<date_time>_<MOTOR_SET>/` with the usual
  `linestop_snapshots.csv` + `events.log` and `sim_park_trials.csv` (true end pose, a, b in cm, heading).
- `MotorsModel.pde`: new response model `RAMP` (command delay, middleware PWM ramp, speed map, breakaway).
- `DigitalTwin_Park.pde`: `MOTOR_SET = "park_v1"` with the fitted RAMP parameters (source in the comment).
- `RobotSimulation.pde`: DN2-DN4 at the effective trigger point (35.2 mm ahead of the axle, +-10 mm).
- `surface.png` from `make_surface.py`: three boxes in the box frame (see its docstring).
- `locked_predictions_park.md`: predictions for the 9.5 / 18 cm boxes, fixed before the real test.

Run (J's laptop): from any folder,
```
$app="D:\processing\Processing\app"
& "$app\resources\jdk-17.0.14+7\bin\java.exe" "-Dcompose.application.resources.dir=$app\resources" -cp "$app\resources\modes\java\mode\*;$app\resources\core\library\*;$app\*" processing.mode.java.Commander "--sketch=<this folder>" "--output=<temp folder>" --force --run
```
(`-Dcompose.application.resources.dir` is needed; without it Commander stops in Preferences.init.)
- 2026-11-19: `MOTOR_SET = "park_v2_trig"` moves the DN2-DN4 trigger point from 35.2 to 30.0 mm ahead of the axle (`sensorAheadMm()` in DigitalTwin_Park.pde), fitted on the 11-19 diagnostic. Default stays `park_v1`. Run with `run_config.txt` (line 1 = set). Predictions: `locked_predictions_park_v2_trig.md`.
