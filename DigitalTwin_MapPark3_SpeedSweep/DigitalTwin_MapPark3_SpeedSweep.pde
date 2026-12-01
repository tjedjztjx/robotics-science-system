import processing.net.*;
import processing.core.PApplet;
import java.net.*;

/** @brief Initial application-window width in screen pixels. */
final int WINDOW_WIDTH = 1000;
/** @brief Initial application-window height in screen pixels. */
final int WINDOW_HEIGHT = 800;
/** @brief Surface image (make_surface.py, 1 px = 1 mm) is centred on the world origin. */
final float SURFACE_OFFSET_X_MM = -420.0;  // real field image centre (make_surface.py)
/** @brief Initial surface-image y offset from the world origin, in mm. */
final float SURFACE_OFFSET_Y_MM = 445.5;

/** @brief MapPark3 batch settings (run_config.txt overrides, one "key=value" per line):
 *   motor_set=mappark_v1   variant=3b (2 = MapPark2, 3 = MapPark3, 3b = MapPark3b)   trials=<file in sketch folder>
 *   fast=200 (model steps per frame; 0 = real time, for the live demo)   exit=1 (quit when the batch is done). */
String VARIANT = "3b";
/** @brief Speed sweep (2026-11-26): straight and turn PWM for the whole run (firmware value 60). run_config: drive_pwm=, turn_pwm= */
int SIM_DRIVE_PWM = 60;
int SIM_TURN_PWM = -1;  // -1 = same as drive
String TRIALS_FILE = "trials_demo.csv";
int FAST_STEPS_PER_FRAME = 0;
boolean EXIT_WHEN_DONE = false;
/** @brief DN2-DN4 effective trigger point ahead of the axle, mm (park_v2_trig, 11-19). */
float SENSOR_AHEAD_MM = 30.0;

/** @brief Application-level owner of the simulated robot and UI. */
Simulator simulator;

/** @brief Configures Processing's initial drawing surface. */
void settings() {
  size(WINDOW_WIDTH, WINDOW_HEIGHT);
}

/** @brief Creates the resizable simulator window and its application state. */
void setup() {
  
  // Keep a normal window (rather than fullscreen) so students can resize it
  // or place it beside their controller code. Starting at the display size
  // gives the same practical benefit as maximising it at launch.
  surface.setResizable(true);
  
  //surface.setSize(displayWidth, displayHeight);
  //surface.setLocation(0, 0);
  surface.setTitle("CW2026 Digital Twin - MapPark3 speed sweep");
  String[] cfg = loadStrings("run_config.txt");
  if (cfg != null) for (String line : cfg) {
    String[] kv = split(trim(line), '=');
    if (kv.length != 2) continue;
    String k = trim(kv[0]), v = trim(kv[1]);
    if (k.equals("motor_set")) MOTOR_SET = v;
    else if (k.equals("variant")) VARIANT = v;
    else if (k.equals("trials")) TRIALS_FILE = v;
    else if (k.equals("fast")) FAST_STEPS_PER_FRAME = int(v);
    else if (k.equals("exit")) EXIT_WHEN_DONE = v.equals("1");
    else if (k.equals("drive_pwm")) SIM_DRIVE_PWM = int(v);
    else if (k.equals("turn_pwm")) SIM_TURN_PWM = int(v);
  }
  simulator = new Simulator(this, SURFACE_OFFSET_X_MM, SURFACE_OFFSET_Y_MM);
  configureMotors(simulator.robot.motors);
  // start with the whole lab field in view (+/- to zoom, arrows to pan, T to follow the robot)
  simulator.viewCentreX = SURFACE_OFFSET_X_MM; simulator.viewCentreY = SURFACE_OFFSET_Y_MM - 150; simulator.zoom = 0.6;

}

/**
 * @brief Motor parameter set used for this run; it also names the output
 * folder (Controller_c.MODEL_LABEL). Every set below stays in the code, so any
 * earlier run can be rerun by putting its name back here.
 *   "delay_slew_t206"        wheels-off-ground values only
 *   "floorfit_t206"          + floor fit, 11-05 afternoon (PWM 80/160)
 *   "floorfit2_interleaved"  + floor fit, 11-05 evening interleaved batch
 *   "table_t206_v3"          + measured speed per PWM and the 13 ms stop
 *                            timing offset (2026-11-11, see configureMotors)
 *   "lag", "instant_measured" 10-29 comparisons (wheels-off values with a
 *                            different response model; run then with 222 mm)
 * Runs before 11-05 used START_TRAVEL_TO_LINE_MM = 222 (Controller.pde).
 */
String MOTOR_SET = "mappark_v1";
/** @brief Condition list: "predict" (default) or "ablation". run_config.txt in the sketch folder
 * (line 1 MOTOR_SET, line 2 condition list) overrides both, for batch runs; delete it for normal use. */
String RUN_CONDITIONS = "predict";

/** @brief Time from the stop command to the first STOPPING row on the real
 * robot, in ms. The stop delays fitted on the floor are measured from that
 * row (t0 in interleaved_fit.py), but the twin starts the delay at the stop
 * command. In all 20 interleaved trials the command went out at the
 * confirming row's timestamp (#CMD before = after) and the next row came
 * 13 ms later (17 ms in one trial). */
final float STOP_ROW_OFFSET_MS = 13.0;

/**
 * @brief Sets the motor parameters named by MOTOR_SET. Remove the call in
 * setup() to run the supplied motor model.
 */
void configureMotors(MotorsModel_c motors) {
  MotorModel_c left = motors.left;
  MotorModel_c right = motors.right;
  String set = MOTOR_SET;

  // Wheels off the ground, J's robot, 10-21/22 (used by every set).
  // Settled speed: Motors_StepResponse sweep, line fitted on PWM 45-140.
  // Left: no motion at 35, unreliable at 40, moving from 45; right: no
  // motion at 15, moving from 20.
  left.useMeasuredResponse = true;
  left.noMotionUpToPWM = 40;
  left.gainCpsPerPWM = 13.832;
  left.interceptCps = -88.3;
  left.saturationCps = 1979.7;
  right.useMeasuredResponse = true;
  right.noMotionUpToPWM = 17.5;
  right.gainCpsPerPWM = 13.652;
  right.interceptCps = -18.4;
  right.saturationCps = 2243.3;

  // Response over time. Stops: Motors_StopTrials, fitted on PWM 80/160 and
  // checked on 120. Other changes: Motors_StepResponse, 80 <-> 160 steps.
  // DELAY_SLEW fitted best in both; LAG is kept for comparison.
  left.responseModel = left.DELAY_SLEW;
  left.stopDelayMs = 56.0;
  left.stopRateCps2 = 6770.3;
  left.changeDelayMs = 29.9;
  left.changeRateCps2 = 4730.5;
  left.stopTimeConstantMs = 204.9;
  left.changeTimeConstantMs = 142.8;
  right.responseModel = right.DELAY_SLEW;
  right.stopDelayMs = 53.0;
  right.stopRateCps2 = 8378.1;
  right.changeDelayMs = 23.1;
  right.changeRateCps2 = 5127.0;
  right.stopTimeConstantMs = 180.8;
  right.changeTimeConstantMs = 136.7;

  if (set.equals("lag")) {
    left.responseModel = left.LAG;
    right.responseModel = right.LAG;
  } else if (set.equals("instant_measured")) {
    left.responseModel = left.INSTANT;
    right.responseModel = right.INSTANT;
  } else if (set.equals("floorfit_t206")) {
    // Floor fit, 2026-11-05 afternoon: PWM 80 and 160, 120 held out.
    left.gainCpsPerPWM = 11.671;
    left.interceptCps = -24.9;
    left.stopDelayMs = 57.5;
    left.stopRateCps2 = 6074;
    right.gainCpsPerPWM = 13.038;
    right.interceptCps = -34.2;
    right.stopDelayMs = 50.6;
    right.stopRateCps2 = 7208;
  } else if (set.equals("floorfit2_interleaved") || set.equals("table_t206_v3")) {
    // Floor fit, 2026-11-05 evening: interleaved PWM 80 and 160 only
    // (LineStop_Interleaved/analysis/interleaved_fit.py, fit_params.csv).
    left.gainCpsPerPWM = 12.319;
    left.interceptCps = 11.4;
    left.stopDelayMs = 52.4;
    left.stopRateCps2 = 6374;
    right.gainCpsPerPWM = 12.098;
    right.interceptCps = -35.2;
    right.stopDelayMs = 57.2;
    right.stopRateCps2 = 7424;
  }

  if (set.equals("table_t206_v3")) {
    // 1. Settled speed: mean encoder speed in the 200 ms before the stop, per
    //    PWM, interleaved batch (encoder_check.csv, speed_obs). Speed is not
    //    a straight line in PWM; between table points it is interpolated.
    //    100 and 140 are therefore no longer checks; 110 and 130 are new.
    left.speedTablePWM = new float[] {80, 100, 140, 160};
    left.speedTableCps = new float[] {997, 1278, 1855, 1982};
    right.speedTablePWM = new float[] {80, 100, 140, 160};
    right.speedTableCps = new float[] {933, 1207, 1730, 1901};
    // 2. Same stop delay as measured, but counted from the stop command.
    left.stopDelayMs = 52.4 + STOP_ROW_OFFSET_MS;
    right.stopDelayMs = 57.2 + STOP_ROW_OFFSET_MS;
  }
  // ABLATION variants (2026-11-17), no new fitting: every value comes from park_v1.
  //   abl_A  supplied model: linear 0.25 mm/ms at PWM 200, instant response, identical wheels.
  //   abl_B  + measured floor speeds (park_v1 speed map per wheel), still instant (no delay, ramp, breakaway).
  //   abl_C  + delay and PWM ramp, SAME for both wheels (mean of park_v1: 27.5 ms, 312.5 PWM/s, breakaway 42.5).
  //   park_v1 = abl_C with each wheel's own delay, ramp and breakaway (start-up asymmetry).
  if (set.equals("abl_A")) {
    left.useMeasuredResponse = false;  right.useMeasuredResponse = false;
    left.responseModel = left.INSTANT; right.responseModel = right.INSTANT;
    return;
  }
  if (set.equals("abl_B") || set.equals("abl_C")) {
    boolean ramp = set.equals("abl_C");
    left.responseModel = left.RAMP;  right.responseModel = right.RAMP;
    left.rampMapPWM = new float[] {0, 60, 120};  left.rampMapCps = new float[] {0, 810, 1522};
    right.rampMapPWM = new float[] {0, 60, 120}; right.rampMapCps = new float[] {0, 870, 1544};
    left.rampDelayMs = ramp ? 27.5 : 0;   right.rampDelayMs = ramp ? 27.5 : 0;
    left.rampPwmPerS = ramp ? 312.5 : 1e6; right.rampPwmPerS = ramp ? 312.5 : 1e6;
    left.breakawayPwm = ramp ? 42.5 : 0;  right.breakawayPwm = ramp ? 42.5 : 0;
    return;
  }
  if (set.equals("park_v1")) {
    // DigitalTwin_Park, 2026-11-17. RAMP model fitted ONLY on J's car, open loop, 14 cm box,
    // 11-17 session s007 (5 trials; LineStop_ParkAfterLine_Untethered/analysis/fit_park_ramp.py,
    // park_ramp_fit.csv). Settled floor speeds at PWM 60 and 120 from the same trials (last
    // 300 ms of each phase; fit_park_motor.py). Grid-fitted per wheel: delay, ramp rate, breakaway.
    // Pooled cumulative-count RMS: left 9.8, right 8.6 counts. Reproduces the open-loop heading
    // change (11.8 deg vs real 11.1..12.7 deg) because the left wheel starts later.
    left.responseModel = left.RAMP;
    left.rampDelayMs = 30;  left.rampPwmPerS = 300;  left.breakawayPwm = 45;
    left.rampMapPWM = new float[] {0, 60, 120};  left.rampMapCps = new float[] {0, 810, 1522};
    right.responseModel = right.RAMP;
    right.rampDelayMs = 25; right.rampPwmPerS = 325; right.breakawayPwm = 40;
    right.rampMapPWM = new float[] {0, 60, 120}; right.rampMapCps = new float[] {0, 870, 1544};
  }
  if (set.equals("mappark_v0") || set.equals("mappark_v1")) {
    // mappark_v0 = park_v1 exactly (11-17 fit, nothing from 11-21), used as the "no new fitting" baseline.
    left.responseModel = left.RAMP;
    left.rampDelayMs = 30;  left.rampPwmPerS = 300;  left.breakawayPwm = 45;
    left.rampMapPWM = new float[] {0, 60, 120};  left.rampMapCps = new float[] {0, 810, 1522};
    right.responseModel = right.RAMP;
    right.rampDelayMs = 25; right.rampPwmPerS = 325; right.breakawayPwm = 40;
    right.rampMapPWM = new float[] {0, 60, 120}; right.rampMapCps = new float[] {0, 870, 1544};
  }
  if (set.equals("mappark_v1")) {
    // mappark_v1 (2026-11-21 evening), fitted ONLY on 11-21 blocks A (MapPark2, s074/s075) and C (MapPark3, s080/s082),
    // J's car (DigitalTwin_MapPark3/analysis/fit_mappark_v1.md):
    // 1. Floor speed today: INSIDE phase (PWM 60 +- heading hold), 25 runs: left 727 cps at mean PWM 62.0, right 721 cps
    //    at 58.0 -> 703 / 746 cps at PWM 60 (park_v1: 810 / 870). The 120 point is scaled by the same factor.
    left.rampMapCps = new float[] {0, 703, 1321};
    right.rampMapCps = new float[] {0, 746, 1323};
    // 2. Down-ramp after a stop command, per motion (coast_stats.py on A + C, coast after the stop command):
    //    forward 25.3-25.9 mm at 0.20 mm/ms -> 300 PWM/s (unchanged); reverse 21.4-22.5 mm at 0.17-0.19 -> 330;
    //    90 deg in-place turn 27.4-29.5 deg at 0.26 deg/ms (wheel 21.3 mm at 0.19 mm/ms) -> 358.
    float[] rates = {300, 330, 358};
    left.stopRatePwmPerS = rates; right.stopRatePwmPerS = rates;
    // Short in-place turns (MapPark3 ALIGN, 9-20 deg): car coasts 24.0 deg (20.8-27.3, n = 30) at 0.15 deg/ms;
    // the twin gives 29.6 deg (26.9-30.5) at 0.24 deg/ms because it has no inertia (it reaches full turn speed at once).
    // Both overshoot the target by more than the turn itself, so both show the same ALIGN oscillation (fit_mappark_v1.md).
  }
}


/** @brief Advances the application state and renders one frame. */
void draw() {
  simulator.update();
  simulator.draw();
}

/** @brief Forwards keyboard input to the simulator controls.
 * @see Simulator#handleKey(char, int)
 */
void keyPressed() {
  simulator.handleKey(key, keyCode);
}

/** @brief Physical wheel separation of the simulated robot, mm (ParkNav: set from the spin calibration). */
float SIM_WHEEL_SEPARATION_MM = 84.3;  // spin calibration 2026-11-17 (physical rotation of the body)
