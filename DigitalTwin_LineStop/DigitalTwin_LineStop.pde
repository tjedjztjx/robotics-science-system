import processing.net.*;
import processing.core.PApplet;
import java.net.*;

/** @brief Initial application-window width in screen pixels. */
final int WINDOW_WIDTH = 1000;
/** @brief Initial application-window height in screen pixels. */
final int WINDOW_HEIGHT = 800;
/** @brief Initial surface-image x offset from the world origin, in mm.
 * @note 0 puts the paper seam of surface.png (two A3 sheets, tape 210 mm past
 * the seam) at world x = 0, as Controller_c expects. */
final float SURFACE_OFFSET_X_MM = 0.0;
/** @brief Initial surface-image y offset from the world origin, in mm. */
final float SURFACE_OFFSET_Y_MM = 0.0;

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
  surface.setTitle("CW2026 Digital Twin - LineStop");
  simulator = new Simulator(this, SURFACE_OFFSET_X_MM, SURFACE_OFFSET_Y_MM);
  configureMotors(simulator.robot.motors);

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
final String MOTOR_SET = "table_t206_v3";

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
