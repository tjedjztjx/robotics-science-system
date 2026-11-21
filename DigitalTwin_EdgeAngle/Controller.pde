/**
 * @brief Simulated edge-angle test, mirroring LineStop_EdgeAngle_Untethered (2026-11-17).
 * @details Car starts with its bumper 200 mm before a straight tape edge (box frame surface: 180 mm box
 * entry edge, outer edge at x = 0, lane y = -300), heading rotated by the trial angle from square-on.
 * 1 s rest, PWM 60 with heading hold (encoder counts since DRIVE, Kp 0.2, clamp 20), records the wheel
 * travel at each DN channel's first black sample (10 ms updates), stops 80 mm after the first hit.
 * Estimate = atan2(s_DN5 - s_DN1, 66 mm), as the firmware. Positive true angle = heading rotated CCW
 * (the car's left side, DN1, reaches the edge first).
 */
class Controller_c {
  final int UPDATE_INTERVAL_MS = 10;
  final int BASELINE_MS = 1000, AFTER_STOP_MS = 1000, GAP_MS = 300;
  final int DRIVE_PWM = 60;
  final float STEER_KP = 0.2;
  final int STEER_MAX_PWM = 20;
  final float EDGE_PAST_MM = 80, DN15_SPACING_MM = 66, CAR_LENGTH_MM = 95;
  final float MM_PER_COUNT = TWO_PI * 16.0 / 358.3;
  final float LANE_Y = -300;
  /** @brief True start angles (deg); each also run with the car shifted along the edge to vary sample phase. */
  final float[] ANGLES = {0, 15, 30, -15, -30};
  final float[] SHIFTS = {0, 0.7, 1.4};   // mm start offsets along the travel direction (sampling phase)
  final String MODEL_LABEL = MOTOR_SET;
  final boolean EXIT_WHEN_DONE = true;
  final int IDLE = 0, BASELINE = 1, DRIVING = 2, STOPPING = 3, GAP = 4, DONE = 5;
  int signal = 0, phase = IDLE, trialNum = 0;
  long phaseStartMs = 0, driveL = 0, driveR = 0;
  float[] edgeS = new float[5];
  float firstS = -1, angle = 0, shift = 0;
  PrintWriter trials;
  TaskTimer_c update_timer = new TaskTimer_c(UPDATE_INTERVAL_MS);

  void reset() { signal = 0; phase = IDLE; }
  int getSignal() { return signal; }
  void setSignal(int r) { if (r == 0) { reset(); return; } if (signal == 0) { signal = 1; phase = IDLE; } }

  long encL(Robot_c r) { return Math.round(r.odometry.encoders.left); }
  long encR(Robot_c r) { return Math.round(r.odometry.encoders.right); }

  void update(Robot_c robot) {
    long now = robot.getMillis();
    if (!update_timer.isReady(now)) return;
    update_timer.resetTimer(now);
    robot.getSurfaceSensors();
    if (signal != 1 || phase == DONE) return;
    if (phase == IDLE) {
      trials = createWriter(sketchPath("sim_measurements/" + nf(year(), 4) + nf(month(), 2) + nf(day(), 2) + "_"
        + nf(hour(), 2) + nf(minute(), 2) + nf(second(), 2) + "_" + MODEL_LABEL + "_edge/sim_edge_trials.csv"));
      trials.println("trial_num,true_angle_deg,start_shift_mm,s1,s2,s3,s4,s5,est_angle_deg,est_error_deg");
      startTrial(robot, now);
      return;
    }
    if (phase == GAP) {
      if (now - phaseStartMs < GAP_MS) return;
      if (trialNum >= ANGLES.length * SHIFTS.length) {
        trials.flush(); trials.close(); phase = DONE; println("edge trials done"); if (EXIT_WHEN_DONE) exit(); return;
      }
      startTrial(robot, now);
      return;
    }
    if (phase == BASELINE && now - phaseStartMs >= BASELINE_MS) {
      driveL = encL(robot); driveR = encR(robot);
      robot.setMotorPWM(DRIVE_PWM, DRIVE_PWM);
      phase = DRIVING; phaseStartMs = now;
      return;
    }
    if (phase == DRIVING) {
      float s = 0.5 * ((encL(robot) - driveL) + (encR(robot) - driveR)) * MM_PER_COUNT;
      float[] dn = robot.surface.reading;
      for (int i = 0; i < 5; i++) if (edgeS[i] < 0 && dn[i] >= 1200) { edgeS[i] = s; if (firstS < 0) firstS = s; }
      boolean all = true;
      for (int i = 0; i < 5; i++) if (edgeS[i] < 0) all = false;
      if (firstS >= 0 && (all || s - firstS >= EDGE_PAST_MM)) {
        robot.setMotorPWM(0, 0);
        float est = degrees(atan2(edgeS[4] - edgeS[0], DN15_SPACING_MM));
        trials.println(trialNum + "," + nf(angle, 0, 1) + "," + nf(shift, 0, 1) + "," + nf(edgeS[0], 0, 2) + "," + nf(edgeS[1], 0, 2) + ","
          + nf(edgeS[2], 0, 2) + "," + nf(edgeS[3], 0, 2) + "," + nf(edgeS[4], 0, 2) + "," + nf(est, 0, 2) + "," + nf(est - angle, 0, 2));
        phase = STOPPING; phaseStartMs = now;
      } else {
        long e = (encR(robot) - driveR) - (encL(robot) - driveL);
        int u = Math.round(constrain(STEER_KP * e, -STEER_MAX_PWM, STEER_MAX_PWM));
        robot.setMotorPWM(DRIVE_PWM + u, DRIVE_PWM - u);
      }
      return;
    }
    if (phase == STOPPING && now - phaseStartMs >= AFTER_STOP_MS) { phase = GAP; phaseStartMs = now; }
  }

  void startTrial(Robot_c robot, long now) {
    trialNum++;
    angle = ANGLES[(trialNum - 1) / SHIFTS.length];
    shift = SHIFTS[(trialNum - 1) % SHIFTS.length];
    for (int i = 0; i < 5; i++) edgeS[i] = -1;
    firstS = -1;
    float th = radians(angle);
    // bumper centre 200 mm before the tape edge (x = 0), measured along the car's heading
    float d = 200 + CAR_LENGTH_MM / 2.0 - shift;
    robot.resetForRun(-d * cos(th), LANE_Y - d * sin(th), th, 0, 0);
    robot.getSurfaceSensors();
    robot.setMotorPWM(0, 0);
    phase = BASELINE; phaseStartMs = now;
  }

  void publishTelemetry(Robot_c robot) { }
}
