/**
 * @brief Simulated LineStop trials, mirroring LineStop/Controller.cpp.
 * @details Each trial: BASELINE_MS at rest, drive straight at the trial's PWM
 * until one of DN2-DN4 reads >= its threshold for CONFIRM_SAMPLES consecutive
 * updates (or DRIVE_TIMEOUT_MS passes), then 0 PWM and AFTER_STOP_MS more
 * recording. Trials run back to back from the same start pose, TRIALS_PER_PWM
 * times for every value in DRIVE_PWMS, starting when the sketch launches.
 *
 * Rows and events use the same format as LineStop/capture_trials.py, so
 * LineStop/analysis/linestop_analysis.py reads a simulated run folder
 * unchanged. The simulation also knows the true pose, which the real robot
 * cannot report: it is written as #SIM_POSE events and to sim_trials.csv.
 *
 * Use Sandbox mode only; Live comparison resets the robot pose itself.
 */
class Controller_c {
  /** @brief Minimum interval between control/acquisition updates, in ms. */
  final int UPDATE_INTERVAL_MS = 10;
  /** @brief Interval reserved for telemetry work, in ms. */
  final int TELEMETRY_INTERVAL_MS = 50;
  // Keep these values aligned with LineStop/Controller.h.
  final int BASELINE_MS = 1000;
  final int DRIVE_TIMEOUT_MS = 4000;
  final int AFTER_STOP_MS = 2000;
  final int CONFIRM_SAMPLES = 2;
  final String TEAM = "HutongRacers";
  /** @brief Detection channels DN2, DN3, DN4 (reading index 1..3). */
  final int[] DETECT_CHANNEL = {1, 2, 3};
  /** @brief A reading >= its threshold counts as black. The ideal sensor
   * model returns 400 (white) or 2000 (black), so any value between works. */
  final float[] LINE_THRESHOLD = {1750, 1408, 1893};

  // Simulation-only settings.
  final int[] DRIVE_PWMS = {80, 100, 110, 130, 140, 160};
  final int TRIALS_PER_PWM = 3;
  /** @brief Rest between trials, in ms. Not recorded. */
  final int GAP_MS = 500;
  /** @brief Label for the motor model under test; names the output folder. */
  final String MODEL_LABEL = MOTOR_SET;  // chosen in DigitalTwin_LineStop.pde
  /** @brief World x of the tape's near edge, in mm (see surface.png). */
  final float LINE_NEAR_EDGE_X_MM = 210;
  /**
   * @brief Robot travel from the start pose until DN3 reaches the tape edge,
   * in mm. On the floor the robot starts with its two markers on the paper
   * seam, 210 mm before the tape. Replace this estimate with the measured
   * seam-to-T-dot distance (markers' position when the real sensor first
   * reads black), so both systems trigger after the same travel.
   */
  // 10-28 measured: front bumper seam from paper seam to first black reading,
  // 223 / 222 / 221.5 mm (tape near edge 212 mm from the seam).
  final float START_TRAVEL_TO_LINE_MM = 206.2;
  /** @brief Quit the sketch once all trials are written (for batch runs). */
  final boolean EXIT_WHEN_DONE = true;

  final int IDLE = 0, BASELINE = 1, DRIVING = 2, STOPPING = 3, GAP = 4, DONE = 5;
  int signal = 0, phase = IDLE;
  int trialNum = 0, sampleNum = 0, drivePwm = 0;
  long phaseStartMs = 0;
  boolean timedOut = false;
  String detectChannel = "";
  int[] aboveCount = new int[3];
  int[] firstCrossSample = new int[3];
  long[] firstCrossMs = new long[3];
  float[] firstCrossX = new float[3];
  float confirmX = 0;
  String runFolder = "";
  PrintWriter rows, events, trials;

  /** @brief TaskTimer_c to keep aligned with code from Arduino platform */
  TaskTimer_c update_timer = new TaskTimer_c( UPDATE_INTERVAL_MS );
  TaskTimer_c telemetry_timer = new TaskTimer_c( TELEMETRY_INTERVAL_MS );

  /** @brief Stops any batch in progress and returns to the idle state. */
  void reset() {
    if (rows != null) {
      logEvent("#SIM_BATCH_END,ABORTED_BY_RESET");
      closeFiles();
    }
    signal = 0;
    phase = IDLE;
  }

  /** @return The latched start signal: 0 while waiting, 1 once started. */
  int getSignal() {
    return signal;
  }
  /**
   * @brief Updates the latched start signal.
   * @param requested Zero resets the controller; a non-zero value starts a
   * new batch of trials on the next update.
   */
  void setSignal(int requested) {
    if (requested == 0) {
      reset();
      return;
    }
    if (signal == 0) {
      signal = 1;
      phase = IDLE;
    }
  }

  /**
   * @brief Runs at most one periodic controller update.
   * @param robot Simulated robot supplying cached readings and accepting PWM.
   */
  void update(Robot_c robot) {
    long now = robot.getMillis();
    if( !update_timer.isReady(now) ) {
      return;
    }
    update_timer.resetTimer( now );

    robot.getSurfaceSensors();
    robot.getEncoders();
    robot.getPose();

    if (signal == 1) {
      runTrials(robot, now);
    }

    if( telemetry_timer.isReady(now) ) {
      telemetry_timer.resetTimer(now);
      publishTelemetry(robot); // Note: in simulation this is a dummy call
    }
  }

  /** @brief Advances the trial state machine by one update. */
  void runTrials(Robot_c robot, long now) {
    if (phase == DONE) return;
    if (phase == IDLE) {
      openFiles();
      startTrial(robot, now);
    } else if (phase == GAP) {
      if (now - phaseStartMs < GAP_MS) return;
      if (trialNum >= DRIVE_PWMS.length * TRIALS_PER_PWM) {
        finishBatch();
        return;
      }
      startTrial(robot, now);
    }

    if (phase == BASELINE && now - phaseStartMs >= BASELINE_MS) {
      for (int i = 0; i < aboveCount.length; i++) aboveCount[i] = 0;
      command(robot, now, drivePwm, "DRIVE");
      phase = DRIVING;
      phaseStartMs = now;
    }

    int sampled = phase;
    writeRow(robot, now);
    if (sampled == DRIVING) {
      int hit = checkLine(robot, now);
      if (hit >= 0) {
        command(robot, now, 0, "LINE_STOP");
        detectChannel = "DN" + (DETECT_CHANNEL[hit] + 1);
        confirmX = robot.odometry.pose.x;
        // Counts are from the row just written, i.e. at the confirming sample.
        logEvent("#LINE_DETECTED," + trialNum + "," + now + "," + detectChannel + ","
          + encoder(robot.odometry.encoders.left) + "," + encoder(robot.odometry.encoders.right)
          + ",first_cross_sample=" + firstCrossSample[hit] + ",first_cross_ts=" + firstCrossMs[hit]
          + ",confirm_sample=" + (sampleNum - 1));
        logPose("CONFIRM", robot, now);
        phase = STOPPING;
        phaseStartMs = now;
      } else if (now - phaseStartMs >= DRIVE_TIMEOUT_MS) {
        command(robot, now, 0, "TIMEOUT_STOP");
        logEvent("#LINE_TIMEOUT," + trialNum + "," + now + ","
          + encoder(robot.odometry.encoders.left) + "," + encoder(robot.odometry.encoders.right));
        timedOut = true;
        phase = STOPPING;
        phaseStartMs = now;
      }
    } else if (sampled == STOPPING && now - phaseStartMs >= AFTER_STOP_MS) {
      command(robot, now, 0, "FINAL_STOP");
      logPose("REST", robot, now);
      logEvent("#TRIAL_END," + trialNum + "," + (timedOut ? "TIMEOUT" : "COMPLETE"));
      writeTrialSummary(robot);
      phase = GAP;
      phaseStartMs = now;
    }
  }

  /** @brief Puts the robot back at the start pose and begins the next trial. */
  void startTrial(Robot_c robot, long now) {
    trialNum++;
    sampleNum = 0;
    timedOut = false;
    detectChannel = "";
    drivePwm = DRIVE_PWMS[(trialNum - 1) / TRIALS_PER_PWM];
    float startX = LINE_NEAR_EDGE_X_MM - START_TRAVEL_TO_LINE_MM - robot.sensors[2].localX;
    robot.resetForRun(startX, 0, 0, 0, 0);
    robot.getSurfaceSensors(); // the readings above were taken at the old pose
    logEvent("#TRIAL_BEGIN," + trialNum + "," + now);
    logEvent("#TRIAL_CONFIG," + trialNum + ",LineStop_sim_v1,team=" + TEAM + ",mode=TRIAL"
      + ",update_ms=" + UPDATE_INTERVAL_MS + ",baseline_ms=" + BASELINE_MS
      + ",drive_timeout_ms=" + DRIVE_TIMEOUT_MS + ",after_stop_ms=" + AFTER_STOP_MS
      + ",drive_pwm=" + drivePwm + ",confirm_samples=" + CONFIRM_SAMPLES
      + ",thr_dn2=" + int(LINE_THRESHOLD[0]) + ",thr_dn3=" + int(LINE_THRESHOLD[1])
      + ",thr_dn4=" + int(LINE_THRESHOLD[2]) + ",model=" + MODEL_LABEL);
    logPose("START", robot, now);
    command(robot, now, 0, "BASELINE");
    phase = BASELINE;
    phaseStartMs = now;
  }

  /**
   * @brief Counts consecutive above-threshold samples per channel.
   * @return Index into DETECT_CHANNEL of the first channel with
   * CONFIRM_SAMPLES in a row, or -1.
   */
  int checkLine(Robot_c robot, long now) {
    int hit = -1;
    for (int i = 0; i < DETECT_CHANNEL.length; i++) {
      if (robot.surface.reading[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) {
        if (aboveCount[i] == 0) {
          firstCrossSample[i] = sampleNum - 1;
          firstCrossMs[i] = now;
          firstCrossX[i] = robot.odometry.pose.x;
        }
        aboveCount[i]++;
        if (aboveCount[i] >= CONFIRM_SAMPLES && hit < 0) hit = i;
      } else {
        aboveCount[i] = 0;
      }
    }
    if (hit >= 0) logPose("FIRST_CROSS", robot, firstCrossMs[hit], firstCrossX[hit]);
    return hit;
  }

  /** @brief Requests equal PWM on both wheels and logs it like the robot. */
  void command(Robot_c robot, long now, int pwm, String label) {
    robot.setMotorPWM(pwm, pwm);
    logEvent("#CMD," + trialNum + "," + label + "," + now + "," + now + "," + pwm + "," + pwm + ",1");
  }

  String phaseName() {
    if (phase == BASELINE) return "BASELINE";
    if (phase == DRIVING) return "DRIVING";
    if (phase == STOPPING) return "STOPPING";
    return "OTHER";
  }

  /** @brief Writes one snapshot row in the LineStop CSV format. */
  void writeRow(Robot_c robot, long now) {
    float[] dn = robot.surface.reading;
    rows.println(trialNum + "," + sampleNum + "," + now + ","
      + round(robot.motors.left.pwm) + "," + round(robot.motors.right.pwm) + ","
      + encoder(robot.odometry.encoders.left) + "," + encoder(robot.odometry.encoders.right) + ","
      + round(dn[0]) + "," + round(dn[1]) + "," + round(dn[2]) + ","
      + round(dn[3]) + "," + round(dn[4]) + "," + phaseName());
    sampleNum++;
  }

  long encoder(float counts) {
    return Math.round(counts);
  }

  void logPose(String label, Robot_c robot, long now) {
    logPose(label, robot, now, robot.odometry.pose.x);
  }

  /** @brief Logs the true pose; x may be a value saved at an earlier sample. */
  void logPose(String label, Robot_c robot, long now, float x) {
    RobotPose_c pose = robot.odometry.pose;
    logEvent("#SIM_POSE," + trialNum + "," + label + "," + now + "," + nf(x, 0, 2) + ","
      + nf(pose.y, 0, 2) + "," + nf(pose.theta, 0, 4));
  }

  void logEvent(String line) {
    events.println(line);
  }

  /** @brief One row per trial, in mm from the true simulated pose. */
  void writeTrialSummary(Robot_c robot) {
    RobotPose_c pose = robot.odometry.pose;
    int hit = detectChannel.equals("") ? -1 : int(detectChannel.substring(2)) - 2;
    float dn3RestX = pose.x + robot.sensors[2].localX * cos(pose.theta);
    trials.println(trialNum + "," + drivePwm + "," + (timedOut ? "TIMEOUT" : "COMPLETE") + ","
      + detectChannel + ","
      + (hit >= 0 ? nf(firstCrossX[hit], 0, 2) : "") + ","
      + (hit >= 0 ? nf(confirmX, 0, 2) : "") + ","
      + nf(pose.x, 0, 2) + "," + nf(pose.y, 0, 2) + "," + nf(pose.theta, 0, 4) + ","
      + (hit >= 0 ? nf(pose.x - firstCrossX[hit], 0, 2) : "") + ","
      + nf(dn3RestX - LINE_NEAR_EDGE_X_MM, 0, 2));
    rows.flush();
    events.flush();
    trials.flush();
  }

  /** @brief Creates sim_measurements/<date>_<time>_<model>/ in the sketch folder. */
  void openFiles() {
    runFolder = "sim_measurements/" + nf(year(), 4) + nf(month(), 2) + nf(day(), 2) + "_"
      + nf(hour(), 2) + nf(minute(), 2) + nf(second(), 2) + "_" + MODEL_LABEL + "/";
    rows = createWriter(sketchPath(runFolder + "linestop_snapshots.csv"));
    events = createWriter(sketchPath(runFolder + "events.log"));
    trials = createWriter(sketchPath(runFolder + "sim_trials.csv"));
    rows.println("trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,"
      + "left_encoder_count,right_encoder_count,dn1,dn2,dn3,dn4,dn5,state");
    trials.println("trial_num,drive_pwm,status,detect_channel,first_cross_x_mm,confirm_x_mm,"
      + "rest_x_mm,rest_y_mm,rest_theta_rad,first_cross_to_rest_mm,dn3_past_line_edge_mm");
    trialNum = 0;
    println("Simulated LineStop trials -> " + sketchPath(runFolder));
  }

  void finishBatch() {
    logEvent("#SIM_BATCH_END,COMPLETE");
    closeFiles();
    phase = DONE;
    println("Simulated LineStop trials done: " + trialNum + " trials.");
    if (EXIT_WHEN_DONE) exit();
  }

  void closeFiles() {
    rows.flush(); rows.close(); rows = null;
    events.flush(); events.close(); events = null;
    trials.flush(); trials.close(); trials = null;
  }

  /**
   * @brief Placeholder matching the StampC3 controller's telemetry task.
   * @note Simulator owns TCP reception and graphing. This empty method keeps
   * the 50 ms controller task visible without creating a second transport.
   */
  void publishTelemetry(Robot_c robot) {
  }
}
