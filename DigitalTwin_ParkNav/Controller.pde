/**
 * @brief Simulated "park from anywhere", mirroring LineStop_ParkFromAnywhere_Untethered (2026-11-17).
 * @details Field frame X = -x_map, Y = y_map (mm), heading CCW from +X (surface.png from make_field.py).
 * MODE "spin": one +360 deg in-place turn. MODE "goto": turn to face the pre-approach point (bumper 200 mm
 * before the 14 cm box's entry tape, centred), drive there at NAV_PWM with heading hold on encoder
 * odometry, turn to the box direction, then drive at 120 until DN2-DN4 confirm the tape, PWM 60, stop at
 * target - lead (v2). Turns: left = -s(TURN_PWM + u), right = s(TURN_PWM - u), u = 0.2 (|dR| - |dL|).
 * The controller's odometry uses B_EFF_MM (as the firmware); the simulated body uses
 * SIM_WHEEL_SEPARATION_MM (physical). Writes sim_nav_trials.csv with a, b (cm), heading and poses.
 */
class Controller_c {
  final int UPDATE_INTERVAL_MS = 10, TELEMETRY_INTERVAL_MS = 50;
  final int BASELINE_MS = 1000, DRIVE_TIMEOUT_MS = 4000, AFTER_STOP_MS = 2000, SLOW_TIMEOUT_MS = 3000;
  final int CONFIRM_SAMPLES = 2;
  final String TEAM = "HutongRacers";
  final int[] DETECT_CHANNEL = {1, 2, 3};
  final float[] LINE_THRESHOLD = {1750, 1408, 1893};
  final int DRIVE_PWM = 120, SLOW_PWM = 60;
  final float STEER_KP = 0.2;
  final int STEER_MAX_PWM = 20;
  final float TAPE_NEAR_FROM_SEAM_MM = 195.0, T_TRIGGER_FROM_SEAM_MM = 207.3;
  final float TAPE_WIDTH_MM = 25.0, CAR_LENGTH_MM = 95.0, BOX_INNER_LENGTH_MM = 140.0;
  final float COAST_LEAD_MM = 35.0;
  final float MM_PER_COUNT = TWO_PI * 16.0 / 358.3;
  // ParkFromAnywhere constants (must equal the firmware build that is tested).
  float B_EFF_MM = 84.3;   // spin calibration 2026-11-17 (see firmware Controller.h)
  final int TURN_PWM = 60;
  float TURN_LEAD_DEG = 26.1;
  final float TURN_LEAD_FRAC = 0.6;
  float turnTotal = 0;
  final float TURN_BAL_KP = 0.2;
  final int TURN_BAL_MAX_PWM = 15;
  final int NAV_PWM = 80;
  final float NAV_LEAD_MM = 40.0;
  final float NAV_FREEZE_MM = 60, LOOKAHEAD_MM = 150;  // guidance as firmware v2
  float preX = 0, preY = 0;
  final int SETTLE_MS = 500, TURN_TIMEOUT_MS = 6000, NAV_TIMEOUT_MS = 6000;
  final float[][] STARTS = {{-40, 47.5, 90}, {-700, 450, 180}};  // pose 1, pose 2 (mm, mm, deg)
  final float BOX_CX = -640, BOX_CY = 156, BOX_ENTRY_DEG = 180, START_BUMPER_BEFORE_TAPE_MM = 200;
  /** @brief Trials: {mode (0 spin, 1 goto), start pose index (1/2)}. */
  float[][] TRIALS = {{0, 1}, {1, 1}, {1, 2}};
  final int GAP_MS = 500;
  final String MODEL_LABEL = MOTOR_SET;
  final boolean EXIT_WHEN_DONE = true;

  final int IDLE = 0, BASELINE = 1, SPIN = 2, TURNA = 3, SETTLEA = 4, NAV = 5, SETTLEB = 6, TURNB = 7,
    SETTLEC = 8, DRIVING = 9, SLOWING = 10, STOPPING = 11, GAP = 12, DONE = 13;
  int signal = 0, phase = IDLE, trialNum = 0, sampleNum = 0, mode = 1, pose = 1;
  long phaseStartMs = 0;
  boolean timedOut = false;
  String detectChannel = "";
  int[] aboveCount = new int[3];
  long lineL = 0, lineR = 0, odoL = 0, odoR = 0, turnL0 = 0, turnR0 = 0;
  float px = 0, py = 0, pth = 0, startTh = 0, turnTarget = 0, navHeading = 0, navDist = 0, boxTh = 0, targetHeading = 0;
  float spinEncDeg = 0;
  String runFolder = "";
  PrintWriter rows, events, trials;
  TaskTimer_c update_timer = new TaskTimer_c(UPDATE_INTERVAL_MS);
  TaskTimer_c telemetry_timer = new TaskTimer_c(TELEMETRY_INTERVAL_MS);

  float targetPastLineMm() {
    return TAPE_NEAR_FROM_SEAM_MM + TAPE_WIDTH_MM + BOX_INNER_LENGTH_MM / 2.0 + CAR_LENGTH_MM / 2.0 - T_TRIGGER_FROM_SEAM_MM;
  }
  void reset() { if (rows != null) { logEvent("#SIM_BATCH_END,ABORTED_BY_RESET"); closeFiles(); } signal = 0; phase = IDLE; }
  int getSignal() { return signal; }
  void setSignal(int requested) { if (requested == 0) { reset(); return; } if (signal == 0) { signal = 1; phase = IDLE; } }

  void update(Robot_c robot) {
    long now = robot.getMillis();
    if (!update_timer.isReady(now)) return;
    update_timer.resetTimer(now);
    robot.getSurfaceSensors();
    if (signal == 1) runTrials(robot, now);
  }

  long encL(Robot_c r) { return Math.round(r.odometry.encoders.left); }
  long encR(Robot_c r) { return Math.round(r.odometry.encoders.right); }

  void odoReset(Robot_c r, float x, float y, float th) { px = x; py = y; pth = th; odoL = encL(r); odoR = encR(r); }
  void odoUpdate(Robot_c r) {
    long l = encL(r), rr = encR(r);
    float dl = (l - odoL) * MM_PER_COUNT, dr = (rr - odoR) * MM_PER_COUNT;
    odoL = l; odoR = rr;
    float dth = (dr - dl) / B_EFF_MM, ds = 0.5 * (dl + dr);
    px += ds * cos(pth + 0.5 * dth); py += ds * sin(pth + 0.5 * dth); pth += dth;
  }
  float wrap(float a) { return atan2(sin(a), cos(a)); }

  void runTrials(Robot_c robot, long now) {
    if (phase == DONE) return;
    if (phase == IDLE) { openFiles(); startTrial(robot, now); }
    else if (phase == GAP) {
      if (now - phaseStartMs < GAP_MS) return;
      if (trialNum >= TRIALS.length) { finishBatch(); return; }
      startTrial(robot, now);
    }
    int sampled = phase;
    writeRow(robot, now);
    if (sampled != BASELINE) odoUpdate(robot);
    if (sampled == BASELINE) {
      if (now - phaseStartMs < BASELINE_MS) return;
      float[] s = STARTS[pose - 1];
      startTh = radians(s[2]);
      odoReset(robot, s[0], s[1], startTh);
      logPose("START", robot, now);
      turnL0 = odoL; turnR0 = odoR;
      if (mode == 0) { turnTarget = startTh + TWO_PI; phase = SPIN; }
      else {
        boxTh = radians(BOX_ENTRY_DEG);
        float back = BOX_INNER_LENGTH_MM / 2.0 + TAPE_WIDTH_MM + START_BUMPER_BEFORE_TAPE_MM + CAR_LENGTH_MM / 2.0;
        float qx = BOX_CX - back * cos(boxTh), qy = BOX_CY - back * sin(boxTh);
        preX = qx; preY = qy;
        navHeading = startTh + wrap(atan2(qy - s[1], qx - s[0]) - startTh);
        navDist = dist(s[0], s[1], qx, qy);
        turnTarget = navHeading;
        logEvent("#PLAN," + trialNum + ",pre_x=" + nf(qx, 0, 1) + ",pre_y=" + nf(qy, 0, 1) + ",nav_heading_deg="
          + nf(degrees(navHeading), 0, 1) + ",nav_dist_mm=" + nf(navDist, 0, 1));
        phase = TURNA;
      }
      phaseStartMs = now;
      return;
    }
    if (sampled == SPIN) { if (turnStep(robot, now, STOPPING)) spinEncDeg = degrees(pth - startTh); return; }
    if (sampled == TURNA) { turnStep(robot, now, SETTLEA); return; }
    if (sampled == SETTLEA) {
      if (now - phaseStartMs < SETTLE_MS) return;
      logPose("AFTER_TURNA", robot, now);
      targetHeading = navHeading;
      command(robot, now, NAV_PWM, NAV_PWM, "NAV");
      phase = NAV; phaseStartMs = now; return;
    }
    if (sampled == NAV) {
      float[] s = STARTS[pose - 1];
      float proj = (px - s[0]) * cos(navHeading) + (py - s[1]) * sin(navHeading);
      if (proj >= navDist - NAV_LEAD_MM || now - phaseStartMs >= NAV_TIMEOUT_MS) {
        command(robot, now, 0, 0, "NAV_STOP");
        phase = SETTLEB; phaseStartMs = now;
      } else {
        if (dist(px, py, preX, preY) > NAV_FREEZE_MM) targetHeading = pth + wrap(atan2(preY - py, preX - px) - pth);
        steer(robot, NAV_PWM);
      }
      return;
    }
    if (sampled == SETTLEB) {
      if (now - phaseStartMs < SETTLE_MS) return;
      logPose("AFTER_NAV", robot, now);
      turnL0 = odoL; turnR0 = odoR;
      turnTarget = pth + wrap(boxTh - pth);
      phase = TURNB; phaseStartMs = now; return;
    }
    if (sampled == TURNB) { turnStep(robot, now, SETTLEC); return; }
    if (sampled == SETTLEC) {
      if (now - phaseStartMs < SETTLE_MS) return;
      logPose("AFTER_TURNB", robot, now);
      targetHeading = pth + wrap(boxTh - pth);
      for (int i = 0; i < aboveCount.length; i++) aboveCount[i] = 0;
      command(robot, now, DRIVE_PWM, DRIVE_PWM, "DRIVE");
      phase = DRIVING; phaseStartMs = now; return;
    }
    if (sampled == DRIVING) {
      int hit = checkLine(robot);
      if (hit >= 0) {
        lineL = encL(robot); lineR = encR(robot);
        command(robot, now, SLOW_PWM, SLOW_PWM, "LINE_SLOW");
        detectChannel = "DN" + (DETECT_CHANNEL[hit] + 1);
        logEvent("#LINE_DETECTED," + trialNum + "," + now + "," + detectChannel);
        phase = SLOWING; phaseStartMs = now;
      } else if (now - phaseStartMs >= DRIVE_TIMEOUT_MS) {
        command(robot, now, 0, 0, "TIMEOUT_STOP"); timedOut = true; phase = STOPPING; phaseStartMs = now;
      } else { guideApproach(); steer(robot, DRIVE_PWM); }
      return;
    }
    if (sampled == SLOWING) {
      float travelled = 0.5 * ((encL(robot) - lineL) + (encR(robot) - lineR)) * MM_PER_COUNT;
      boolean reached = travelled >= targetPastLineMm() - COAST_LEAD_MM;
      if (reached || now - phaseStartMs >= SLOW_TIMEOUT_MS) {
        command(robot, now, 0, 0, reached ? "PARK_STOP" : "SLOW_TIMEOUT_STOP");
        if (!reached) timedOut = true;
        phase = STOPPING; phaseStartMs = now;
      } else { targetHeading = pth + wrap(boxTh - pth); steer(robot, SLOW_PWM); }
      return;
    }
    if (sampled == STOPPING && now - phaseStartMs >= AFTER_STOP_MS) {
      command(robot, now, 0, 0, "FINAL_STOP");
      logPose("REST", robot, now);
      logEvent("#TRIAL_END," + trialNum + "," + (timedOut ? "TIMEOUT" : "COMPLETE"));
      writeTrialSummary(robot);
      phase = GAP; phaseStartMs = now;
    }
  }

  /** @return true on the update where the turn stops. */
  boolean turnStep(Robot_c robot, long now, int next) {
    float err = turnTarget - pth;
    if (turnTotal == 0) turnTotal = abs(err);
    float lead = min(radians(TURN_LEAD_DEG), TURN_LEAD_FRAC * turnTotal);
    if (abs(err) <= lead || now - phaseStartMs >= TURN_TIMEOUT_MS) {
      command(robot, now, 0, 0, "TURN_STOP");
      phase = next; phaseStartMs = now; turnTotal = 0;
      return true;
    }
    int s = err > 0 ? 1 : -1;
    float ub = constrain(TURN_BAL_KP * (abs(odoR - turnR0) - abs(odoL - turnL0)), -TURN_BAL_MAX_PWM, TURN_BAL_MAX_PWM);
    int u = Math.round(ub);
    robot.setMotorPWM(-s * (TURN_PWM + u), s * (TURN_PWM - u));
    return false;
  }

  void guideApproach() {
    float cross = -(px - BOX_CX) * sin(boxTh) + (py - BOX_CY) * cos(boxTh);
    targetHeading = pth + wrap(boxTh - atan2(cross, LOOKAHEAD_MM) - pth);
  }

  void steer(Robot_c robot, int base) {
    float u = constrain(STEER_KP * B_EFF_MM / MM_PER_COUNT * (pth - targetHeading), -STEER_MAX_PWM, STEER_MAX_PWM);
    int ui = Math.round(u);
    robot.setMotorPWM(base + ui, base - ui);
  }

  void startTrial(Robot_c robot, long now) {
    trialNum++; sampleNum = 0; timedOut = false; detectChannel = ""; spinEncDeg = 0;
    float[] t = TRIALS[trialNum - 1];
    mode = int(t[0]); pose = int(t[1]);
    float[] s = STARTS[pose - 1];
    robot.resetForRun(s[0], s[1], radians(s[2]), 0, 0);
    robot.getSurfaceSensors();
    logEvent("#TRIAL_BEGIN," + trialNum + "," + now);
    logEvent("#TRIAL_CONFIG," + trialNum + ",ParkNav_sim_v3,mode=" + (mode == 0 ? "SPIN" : "GOTO") + ",start_pose=" + pose
      + ",b_eff_mm=" + nf(B_EFF_MM, 0, 1) + ",sim_wheel_sep_mm=" + nf(SIM_WHEEL_SEPARATION_MM, 0, 1)
      + ",turn_lead_deg=" + nf(TURN_LEAD_DEG, 0, 1) + ",model=" + MODEL_LABEL);
    command(robot, now, 0, 0, "BASELINE");
    phase = BASELINE; phaseStartMs = now;
  }

  int checkLine(Robot_c robot) {
    int hit = -1;
    for (int i = 0; i < DETECT_CHANNEL.length; i++) {
      if (robot.surface.reading[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) {
        aboveCount[i]++;
        if (aboveCount[i] >= CONFIRM_SAMPLES && hit < 0) hit = i;
      } else aboveCount[i] = 0;
    }
    return hit;
  }

  void command(Robot_c robot, long now, int l, int r, String label) {
    robot.setMotorPWM(l, r);
    logEvent("#CMD," + trialNum + "," + label + "," + now + "," + now + "," + l + "," + r + ",1");
  }

  String phaseName() {
    String[] n = {"OTHER", "BASELINE", "SPIN", "TURNA", "SETTLEA", "NAV", "SETTLEB", "TURNB", "SETTLEC",
      "DRIVING", "SLOWING", "STOPPING", "OTHER", "OTHER"};
    return n[phase];
  }

  void writeRow(Robot_c robot, long now) {
    float[] dn = robot.surface.reading;
    rows.println(trialNum + "," + sampleNum + "," + now + "," + round(robot.motors.left.pwm) + "," + round(robot.motors.right.pwm)
      + "," + encL(robot) + "," + encR(robot) + "," + round(dn[0]) + "," + round(dn[1]) + "," + round(dn[2]) + ","
      + round(dn[3]) + "," + round(dn[4]) + "," + phaseName());
    sampleNum++;
  }

  void logPose(String label, Robot_c robot, long now) {
    RobotPose_c p = robot.odometry.pose;
    logEvent("#POSE," + trialNum + "," + label + "," + now + ",odo," + nf(px, 0, 1) + "," + nf(py, 0, 1) + "," + nf(degrees(pth), 0, 2)
      + ",true," + nf(p.x, 0, 1) + "," + nf(p.y, 0, 1) + "," + nf(degrees(p.theta), 0, 2));
  }
  void logEvent(String line) { events.println(line); }

  /** @brief a, b in the 14 cm box frame (entry from +X moving -X): a = tape outer edge -> bumper,
   * b = bumper -> inner side on the car's left (the -Y side when heading -X). */
  void writeTrialSummary(Robot_c robot) {
    RobotPose_c p = robot.odometry.pose;
    float half = CAR_LENGTH_MM / 2.0;
    float bx = p.x + half * cos(p.theta), by = p.y + half * sin(p.theta);
    float tapeOuterX = BOX_CX + BOX_INNER_LENGTH_MM / 2.0 + TAPE_WIDTH_MM;
    float a = tapeOuterX - bx;
    float b = by - (BOX_CY - BOX_INNER_LENGTH_MM / 2.0);
    float hdgErr = degrees(wrap(p.theta - radians(BOX_ENTRY_DEG)));
    trials.println(trialNum + "," + (mode == 0 ? "spin" : "goto") + "," + pose + "," + (timedOut ? "TIMEOUT" : "COMPLETE") + ","
      + (mode == 1 ? nf(a / 10.0, 0, 2) : "") + "," + (mode == 1 ? nf(b / 10.0, 0, 2) : "") + ","
      + (mode == 1 ? nf(hdgErr, 0, 2) : "") + "," + nf(spinEncDeg, 0, 1) + ","
      + (mode == 0 ? nf(degrees(p.theta - radians(STARTS[pose - 1][2])), 0, 1) : "") + ","
      + nf(p.x, 0, 1) + "," + nf(p.y, 0, 1) + "," + nf(degrees(p.theta), 0, 2));
    rows.flush(); events.flush(); trials.flush();
  }

  void openFiles() {
    runFolder = "sim_measurements/" + nf(year(), 4) + nf(month(), 2) + nf(day(), 2) + "_" + nf(hour(), 2) + nf(minute(), 2)
      + nf(second(), 2) + "_" + MODEL_LABEL + "_nav/";
    rows = createWriter(sketchPath(runFolder + "linestop_snapshots.csv"));
    events = createWriter(sketchPath(runFolder + "events.log"));
    trials = createWriter(sketchPath(runFolder + "sim_nav_trials.csv"));
    rows.println("trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count,dn1,dn2,dn3,dn4,dn5,state");
    trials.println("trial_num,mode,start_pose,status,a_cm,b_cm,heading_err_deg,spin_enc_deg,spin_true_deg,rest_x_mm,rest_y_mm,rest_theta_deg");
    trialNum = 0;
    println("Simulated nav trials -> " + sketchPath(runFolder));
  }
  void finishBatch() { logEvent("#SIM_BATCH_END,COMPLETE"); closeFiles(); phase = DONE; println("Simulated nav trials done: " + trialNum); if (EXIT_WHEN_DONE) exit(); }
  void closeFiles() { rows.flush(); rows.close(); rows = null; events.flush(); events.close(); events = null; trials.flush(); trials.close(); trials = null; }
  void publishTelemetry(Robot_c robot) { }
}
