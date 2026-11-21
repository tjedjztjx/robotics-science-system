/**
 * @brief Simulated box parking, mirroring J's firmware LineStop_ParkAfterLine_Untethered (open loop)
 * and LineStop_ParkClosedLoop_Untethered(_v2) (closed loop), 2026-11-17.
 * @details Each trial: 1 s at rest; drive at DRIVE_PWM until DN2-DN4 confirm the entry tape
 * (2 consecutive samples); then SLOW_PWM until the mean wheel travel since the confirming sample
 * reaches target - coastLead; then zero PWM and 2 s of recording. Closed loop: every 10 ms update
 * u = clamp(0.2 * ((R - R0) - (L - L0)), +-20) with counts since DRIVE, left = base + u,
 * right = base - u (DRIVING and SLOWING), exactly as Controller.cpp steer().
 *
 * The geometry is the box frame (make_surface.py): entry tape outer edge at x = 0, car drives +x,
 * starting with its bumper 200 mm before the tape, square to it and centred (real placement).
 * Rows/events use the LineStop CSV format; sim_park_trials.csv adds the true end pose and the
 * hand-measurement equivalents a and b (cm), as J measures them:
 *   a = entry tape outer edge -> bumper centre, along the driving direction;
 *   b = bumper centre -> the box's inner side on the car's LEFT.
 */
class Controller_c {
  final int UPDATE_INTERVAL_MS = 10;
  final int TELEMETRY_INTERVAL_MS = 50;
  final int BASELINE_MS = 1000;
  final int DRIVE_TIMEOUT_MS = 4000;
  final int AFTER_STOP_MS = 2000;
  final int SLOW_TIMEOUT_MS = 3000;
  final int CONFIRM_SAMPLES = 2;
  final String TEAM = "HutongRacers";
  final int[] DETECT_CHANNEL = {1, 2, 3};
  /** @brief J's thresholds; the ideal sensor gives 400 (white) / 2000 (black). */
  final float[] LINE_THRESHOLD = {1750, 1408, 1893};
  final int DRIVE_PWM = 120, SLOW_PWM = 60;
  final float STEER_KP = 0.2;
  final int STEER_MAX_PWM = 20;
  // Firmware target geometry (Controller.h): T and tape-near distances from the 11-12 single line.
  final float TAPE_NEAR_FROM_SEAM_MM = 195.0, T_TRIGGER_FROM_SEAM_MM = 207.3;
  final float TAPE_WIDTH_MM = 25.0, CAR_LENGTH_MM = 95.0;
  final float START_BUMPER_BEFORE_TAPE_MM = 200.0;
  final float MM_PER_COUNT = TWO_PI * 16.0 / 358.3;

  /** @brief One simulated condition per entry: {box inner mm, closed (0/1), coast lead mm}.
   * 14 cm open/closed with lead 21.5 = the real 11-17 blocks s007 / s011 (fit check);
   * 9.5 and 18 cm closed with lead 35.0 = firmware v2 (predictions); 14 cm closed 35.0 for reference. */
  final float[][] PREDICT_CONDITIONS = {
    {140, 0, 21.5}, {140, 1, 21.5}, {140, 1, 35.0}, {95, 1, 35.0}, {180, 1, 35.0},
    {95, 0, 35.0}, {180, 0, 35.0}};
  /** @brief Ablation: the three real blocks with readings (14 open s007, 14 closed s011, 9.5 closed v2). */
  final float[][] ABLATION_CONDITIONS = {{140, 0, 21.5}, {140, 1, 21.5}, {95, 1, 35.0}};
  final float[][] CONDITIONS = RUN_CONDITIONS.equals("ablation") ? ABLATION_CONDITIONS : PREDICT_CONDITIONS;
  final int TRIALS_PER_CONDITION = 1;  // the model is deterministic
  final int GAP_MS = 500;
  final String MODEL_LABEL = MOTOR_SET;
  final boolean EXIT_WHEN_DONE = true;

  final int IDLE = 0, BASELINE = 1, DRIVING = 2, SLOWING = 3, STOPPING = 4, GAP = 5, DONE = 6;
  int signal = 0, phase = IDLE;
  int trialNum = 0, sampleNum = 0;
  float boxMm = 140, coastLeadMm = 21.5;
  boolean closedLoop = false;
  long phaseStartMs = 0;
  boolean timedOut = false;
  String detectChannel = "";
  int[] aboveCount = new int[3];
  int[] firstCrossSample = new int[3];
  long[] firstCrossMs = new long[3];
  long driveL = 0, driveR = 0, lineL = 0, lineR = 0;
  float laneY = 0, travelledAtStop = 0;
  String runFolder = "";
  PrintWriter rows, events, trials;

  TaskTimer_c update_timer = new TaskTimer_c( UPDATE_INTERVAL_MS );
  TaskTimer_c telemetry_timer = new TaskTimer_c( TELEMETRY_INTERVAL_MS );

  float targetPastLineMm() {
    return TAPE_NEAR_FROM_SEAM_MM + TAPE_WIDTH_MM + boxMm / 2.0 + CAR_LENGTH_MM / 2.0 - T_TRIGGER_FROM_SEAM_MM;
  }

  void reset() {
    if (rows != null) { logEvent("#SIM_BATCH_END,ABORTED_BY_RESET"); closeFiles(); }
    signal = 0;
    phase = IDLE;
  }
  int getSignal() { return signal; }
  void setSignal(int requested) {
    if (requested == 0) { reset(); return; }
    if (signal == 0) { signal = 1; phase = IDLE; }
  }

  void update(Robot_c robot) {
    long now = robot.getMillis();
    if (!update_timer.isReady(now)) return;
    update_timer.resetTimer(now);
    robot.getSurfaceSensors();
    robot.getEncoders();
    robot.getPose();
    if (signal == 1) runTrials(robot, now);
    if (telemetry_timer.isReady(now)) { telemetry_timer.resetTimer(now); publishTelemetry(robot); }
  }

  long encL(Robot_c robot) { return Math.round(robot.odometry.encoders.left); }
  long encR(Robot_c robot) { return Math.round(robot.odometry.encoders.right); }

  void runTrials(Robot_c robot, long now) {
    if (phase == DONE) return;
    if (phase == IDLE) {
      openFiles();
      startTrial(robot, now);
    } else if (phase == GAP) {
      if (now - phaseStartMs < GAP_MS) return;
      if (trialNum >= CONDITIONS.length * TRIALS_PER_CONDITION) { finishBatch(); return; }
      startTrial(robot, now);
    }
    if (phase == BASELINE && now - phaseStartMs >= BASELINE_MS) {
      for (int i = 0; i < aboveCount.length; i++) aboveCount[i] = 0;
      driveL = encL(robot); driveR = encR(robot);
      command(robot, now, DRIVE_PWM, DRIVE_PWM, "DRIVE");
      phase = DRIVING;
      phaseStartMs = now;
    }
    int sampled = phase;
    writeRow(robot, now);
    if (sampled == DRIVING) {
      int hit = checkLine(robot, now);
      if (hit >= 0) {
        lineL = encL(robot); lineR = encR(robot);
        command(robot, now, SLOW_PWM, SLOW_PWM, "LINE_SLOW");
        detectChannel = "DN" + (DETECT_CHANNEL[hit] + 1);
        logEvent("#LINE_DETECTED," + trialNum + "," + now + "," + detectChannel + "," + lineL + "," + lineR
          + ",first_cross_sample=" + firstCrossSample[hit] + ",first_cross_ts=" + firstCrossMs[hit]
          + ",confirm_sample=" + (sampleNum - 1));
        logPose("CONFIRM", robot, now);
        phase = SLOWING;
        phaseStartMs = now;
      } else if (now - phaseStartMs >= DRIVE_TIMEOUT_MS) {
        command(robot, now, 0, 0, "TIMEOUT_STOP");
        timedOut = true;
        phase = STOPPING;
        phaseStartMs = now;
      } else if (closedLoop) {
        steer(robot, DRIVE_PWM);
      }
    } else if (sampled == SLOWING) {
      long dl = encL(robot) - lineL, dr = encR(robot) - lineR;
      float travelled = 0.5 * (dl + dr) * MM_PER_COUNT;
      boolean reached = travelled >= targetPastLineMm() - coastLeadMm;
      boolean slowTimeout = now - phaseStartMs >= SLOW_TIMEOUT_MS;
      if (reached || slowTimeout) {
        command(robot, now, 0, 0, reached ? "PARK_STOP" : "SLOW_TIMEOUT_STOP");
        travelledAtStop = travelled;
        logEvent("#PARK_STOP," + trialNum + "," + now + "," + (reached ? "REACHED" : "SLOW_TIMEOUT") + ","
          + dl + "," + dr + ",travelled_mm=" + nf(travelled, 0, 1));
        if (!reached) timedOut = true;
        phase = STOPPING;
        phaseStartMs = now;
      } else if (closedLoop) {
        steer(robot, SLOW_PWM);
      }
    } else if (sampled == STOPPING && now - phaseStartMs >= AFTER_STOP_MS) {
      command(robot, now, 0, 0, "FINAL_STOP");
      logPose("REST", robot, now);
      logEvent("#TRIAL_END," + trialNum + "," + (timedOut ? "TIMEOUT" : "COMPLETE"));
      writeTrialSummary(robot);
      phase = GAP;
      phaseStartMs = now;
    }
  }

  /** @brief Same rule as Controller.cpp steer(); no #CMD line (the CSV rows carry the PWM). */
  void steer(Robot_c robot, int base) {
    long e = (encR(robot) - driveR) - (encL(robot) - driveL);
    float u = constrain(STEER_KP * e, -STEER_MAX_PWM, STEER_MAX_PWM);
    int ui = Math.round(u);
    robot.setMotorPWM(base + ui, base - ui);
  }

  void startTrial(Robot_c robot, long now) {
    trialNum++;
    sampleNum = 0;
    timedOut = false;
    detectChannel = "";
    float[] c = CONDITIONS[(trialNum - 1) / TRIALS_PER_CONDITION];
    boxMm = c[0];
    closedLoop = c[1] > 0.5;
    coastLeadMm = c[2];
    laneY = boxMm == 95 ? 300 : (boxMm == 140 ? 0 : -300);
    float startX = -START_BUMPER_BEFORE_TAPE_MM - CAR_LENGTH_MM / 2.0;
    robot.resetForRun(startX, laneY, 0, 0, 0);
    robot.getSurfaceSensors();
    logEvent("#TRIAL_BEGIN," + trialNum + "," + now);
    logEvent("#TRIAL_CONFIG," + trialNum + ",Park_sim_v1,team=" + TEAM + ",mode=TRIAL"
      + ",update_ms=" + UPDATE_INTERVAL_MS + ",baseline_ms=" + BASELINE_MS
      + ",drive_timeout_ms=" + DRIVE_TIMEOUT_MS + ",after_stop_ms=" + AFTER_STOP_MS
      + ",drive_pwm=" + DRIVE_PWM + ",confirm_samples=" + CONFIRM_SAMPLES
      + ",slow_pwm=" + SLOW_PWM + ",target_past_line_mm=" + nf(targetPastLineMm(), 0, 1)
      + ",coast_lead_mm=" + nf(coastLeadMm, 0, 1) + ",box_inner_mm=" + int(boxMm)
      + ",controller=" + (closedLoop ? "closed" : "open")
      + ",thr_dn2=" + int(LINE_THRESHOLD[0]) + ",thr_dn3=" + int(LINE_THRESHOLD[1])
      + ",thr_dn4=" + int(LINE_THRESHOLD[2]) + ",model=" + MODEL_LABEL);
    logPose("START", robot, now);
    command(robot, now, 0, 0, "BASELINE");
    phase = BASELINE;
    phaseStartMs = now;
  }

  int checkLine(Robot_c robot, long now) {
    int hit = -1;
    for (int i = 0; i < DETECT_CHANNEL.length; i++) {
      if (robot.surface.reading[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) {
        if (aboveCount[i] == 0) { firstCrossSample[i] = sampleNum - 1; firstCrossMs[i] = now; }
        aboveCount[i]++;
        if (aboveCount[i] >= CONFIRM_SAMPLES && hit < 0) hit = i;
      } else {
        aboveCount[i] = 0;
      }
    }
    return hit;
  }

  void command(Robot_c robot, long now, int l, int r, String label) {
    robot.setMotorPWM(l, r);
    logEvent("#CMD," + trialNum + "," + label + "," + now + "," + now + "," + l + "," + r + ",1");
  }

  String phaseName() {
    if (phase == BASELINE) return "BASELINE";
    if (phase == DRIVING) return "DRIVING";
    if (phase == SLOWING) return "SLOWING";
    if (phase == STOPPING) return "STOPPING";
    return "OTHER";
  }

  void writeRow(Robot_c robot, long now) {
    float[] dn = robot.surface.reading;
    rows.println(trialNum + "," + sampleNum + "," + now + ","
      + round(robot.motors.left.pwm) + "," + round(robot.motors.right.pwm) + ","
      + encL(robot) + "," + encR(robot) + ","
      + round(dn[0]) + "," + round(dn[1]) + "," + round(dn[2]) + ","
      + round(dn[3]) + "," + round(dn[4]) + "," + phaseName());
    sampleNum++;
  }

  void logPose(String label, Robot_c robot, long now) {
    RobotPose_c pose = robot.odometry.pose;
    logEvent("#SIM_POSE," + trialNum + "," + label + "," + now + "," + nf(pose.x, 0, 2) + ","
      + nf(pose.y, 0, 2) + "," + nf(pose.theta, 0, 4));
  }

  void logEvent(String line) { events.println(line); }

  /** @brief True end pose -> a, b (cm), heading, tape contact (body as a 95 mm circle). */
  void writeTrialSummary(Robot_c robot) {
    RobotPose_c pose = robot.odometry.pose;
    float half = CAR_LENGTH_MM / 2.0;
    float bx = pose.x + half * cos(pose.theta), by = pose.y + half * sin(pose.theta);
    float a = bx;                                  // tape outer edge at x = 0
    float b = (laneY + boxMm / 2.0) - by;          // inner side on the car's left (+y)
    float innerX0 = TAPE_WIDTH_MM, innerX1 = TAPE_WIDTH_MM + boxMm;
    float innerY0 = laneY - boxMm / 2.0, innerY1 = laneY + boxMm / 2.0;
    boolean onTape = pose.x - half < innerX0 || pose.x + half > innerX1
      || pose.y - half < innerY0 || pose.y + half > innerY1;
    long l = encL(robot) - lineL, r = encR(robot) - lineR;
    trials.println(trialNum + "," + int(boxMm) + "," + (closedLoop ? "closed" : "open") + ","
      + nf(coastLeadMm, 0, 1) + "," + (timedOut ? "TIMEOUT" : "COMPLETE") + "," + detectChannel + ","
      + nf(a / 10.0, 0, 2) + "," + nf(b / 10.0, 0, 2) + "," + nf(degrees(pose.theta), 0, 2) + ","
      + nf(0.5 * (l + r) * MM_PER_COUNT, 0, 1) + "," + nf(travelledAtStop, 0, 1) + "," + (onTape ? "yes" : "no") + ","
      + nf(pose.x, 0, 2) + "," + nf(pose.y - laneY, 0, 2));
    rows.flush(); events.flush(); trials.flush();
  }

  void openFiles() {
    runFolder = "sim_measurements/" + nf(year(), 4) + nf(month(), 2) + nf(day(), 2) + "_"
      + nf(hour(), 2) + nf(minute(), 2) + nf(second(), 2) + "_" + MODEL_LABEL + "/";
    rows = createWriter(sketchPath(runFolder + "linestop_snapshots.csv"));
    events = createWriter(sketchPath(runFolder + "events.log"));
    trials = createWriter(sketchPath(runFolder + "sim_park_trials.csv"));
    rows.println("trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,"
      + "left_encoder_count,right_encoder_count,dn1,dn2,dn3,dn4,dn5,state");
    trials.println("trial_num,box_inner_mm,controller,coast_lead_mm,status,detect_channel,a_cm,b_cm,"
      + "heading_deg,encoder_line_to_rest_mm,travelled_at_stop_mm,on_tape,rest_x_mm,rest_y_from_lane_mm");
    trialNum = 0;
    println("Simulated parking trials -> " + sketchPath(runFolder));
  }

  void finishBatch() {
    logEvent("#SIM_BATCH_END,COMPLETE");
    closeFiles();
    phase = DONE;
    println("Simulated parking trials done: " + trialNum + " trials.");
    if (EXIT_WHEN_DONE) exit();
  }

  void closeFiles() {
    rows.flush(); rows.close(); rows = null;
    events.flush(); events.close(); events = null;
    trials.flush(); trials.close(); trials = null;
  }

  void publishTelemetry(Robot_c robot) { }
}
