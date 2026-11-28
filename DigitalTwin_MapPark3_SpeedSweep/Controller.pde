/**
 * @brief Simulated MapPark2 / MapPark3 / MapPark3b (2026-11-21): a line-by-line port of the firmware
 * LineStop_MapPark3_Untethered/Controller.cpp (VARIANT "3"), LineStop_MapPark3b_Untethered ("3b": no in-place
 * align turn, BACK_MM 140, A_MAX_MM 450) and LineStop_MapPark2_Untethered ("2": no ALIGN prefix at all).
 * Same constants, same 10 ms update, same 2-sample confirmation, same encoder heading hold and in-place turns.
 * The only things the twin adds: the trial list (start poses, TRIALS_FILE) and the true end pose, written to
 * sim_mappark_trials.csv with the hand-reading quantities a, b (cm) and "inside / on tape".
 * Box frame (used for start poses, a and b): car drives towards +X, entry edge = box's -X side, car's left = +Y;
 * selectBox() places it on the real field (surface.png from make_surface.py).
 * Hand-reading definitions as the lab sheets: a = entry tape OUTER edge -> front bumper (along X);
 * b = box LEFT inner edge -> bumper centre (across); targets a = 25 + L/2 + 47.5 mm, b = W/2.
 */
class Controller_c {
  final int UPDATE_INTERVAL_MS = 10;
  final int BASELINE_MS = 1000, DRIVE_TIMEOUT_MS = 4000, AFTER_STOP_MS = 2000;
  final int CONFIRM_SAMPLES = 2;
  final int[] DETECT_CHANNEL = {1, 2, 3};
  final float[] LINE_THRESHOLD = {1750, 1408, 1893};
  final int DRIVE_PWM = SIM_DRIVE_PWM;  // speed sweep; firmware 60
  final float STEER_KP = 0.2;
  final int STEER_MAX_PWM = 20;
  final float MM_PER_COUNT = TWO_PI * 16.0 / 358.3;
  final float TAPE_WIDTH_MM = 25.0;
  // Firmware Controller.h (MapPark2/3/3b, identical in all three)
  final int INSIDE_TIMEOUT_MS = 4000, SETTLE_MS = 1000, REVERSE_TIMEOUT_MS = 3000;
  final float K_MM = -0.24, D_OFF_MM = 11.4, REV_COAST_MM = 22.0, BUMPER_FROM_CENTRE_MM = 47.5;
  final float LEAD_FRAC = 0.6;
  final float B_EFF_MM = 84.3, TURN_LEAD_DEG = 26.1;
  final int TURN_PWM = SIM_TURN_PWM > 0 ? SIM_TURN_PWM : SIM_DRIVE_PWM;  // speed sweep; firmware 60
  final float TURN_BAL_KP = 0.2;
  final int TURN_BAL_MAX_PWM = 15;
  final int TURN_TIMEOUT_MS = 4000, SIDE_TIMEOUT_MS = 2500;
  final float D_ON0_MM = 11.5, LAG_MS = 15.0;
  final float[] EDGE_THRESHOLD = {1850, 1750, 1408, 1893, 1750};
  final float DN15_SPACING_MM = 66.0, EDGE_PAST_MM = 55.0;
  final float ALIGN_TOL_DEG = 3.0, ALIGN_LEAD_FRAC = 0.5;
  // Variant-specific (set in startBatch from VARIANT)
  float BACK_MM = 80.0, A_MAX_MM = 1e9;
  int ALIGN_MAX_PASSES = 3;
  final int GAP_MS = 500;
  final String MODEL_LABEL = MOTOR_SET + "_pwm" + SIM_DRIVE_PWM;

  final int IDLE = 0, BASELINE = 1, A_DRIVE = 2, A_SETTLE = 3, A_BACK = 4, A_SETTLE2 = 5, A_TURN = 6, A_SETTLE3 = 7,
    DRIVING = 8, ON_ENTRY = 9, INSIDE = 10, SETTLE = 11, REVERSING = 12, SETTLE2 = 13, TURN1 = 14, SETTLE3 = 15,
    SIDE_DRIVE = 16, SETTLE4 = 17, SIDE_REV = 18, SETTLE5 = 19, TURN2 = 20, STOPPING = 21, GAP = 22, DONE = 23;
  final String[] PHASE_NAMES = {"OTHER", "BASELINE", "ADRIVE", "ASETTLE", "ABACK", "ASETTLE2", "ATURN", "ASETTLE3",
    "DRIVING", "ONENTRY", "INSIDE", "SETTLE", "REVERSING", "SETTLE2", "TURN1", "SETTLE3", "SIDEDRIVE", "SETTLE4",
    "SIDEREV", "SETTLE5", "TURN2", "STOPPING", "OTHER", "OTHER"};
  int signal = 0, phase = IDLE, trialNum = 0, sampleNum = 0;
  long phaseStart = 0;
  boolean timedOut = false;

  // firmware state
  long initL = 0, initR = 0, turnL0 = 0, turnR0 = 0, segL = 0, segR = 0, driveL = 0, driveR = 0;
  float turnTargetCounts = 0, turnTotalCounts = 0, sideTargetMm = 0, sideOnMm = 0, revLeadMm = 0;
  boolean sideFound = false;
  float[] edgeS = {-1, -1, -1, -1, -1};
  float firstS = -1, alignDeg = 0, alignCounts = 0, backTargetMm = 0;
  int alignPass = 0;
  float leadFracNow = 0.6;
  float boxLMm = 0, targetMm = 0, fwdSpeed = 0;
  long[] posHist = new long[6];
  long[] timeHist = new long[6];
  int histN = 0;
  long entryOnL = 0, entryOnR = 0, entryOffL = 0, entryOffR = 0;
  int whiteCount = 0;
  int[] aboveCount = new int[3];

  // trial list
  ArrayList<float[]> trialList = new ArrayList<float[]>();   // {box_cm, d_mm, angle_deg, lateral_mm}
  ArrayList<String> trialNotes = new ArrayList<String>();
  float boxInner = 141, boxCx = 0, boxCy = -350, boxPhi = 0;   // boxPhi = direction the car drives in (world)
  ArrayList<String> trialEdge = new ArrayList<String>();
  String lastResult = "";

  // Box positions = the 6-sheet lab field (notes/field_map_20261117.md, same field on 11-21; make_surface.py).
  // World frame: X to the right in J's photo, Y up, origin = bottom-right field corner (X = -x_map).
  // edge = which side of the box the car enters from, seen in J's photo: bottom (default), left, right, top.
  // (Runs made before 2026-11-21 19:00 UTC used two square boxes side by side instead; see analysis/fit_mappark_v1.md.)
  void selectBox(float boxCm, String edge) {
    float rot;
    if (boxCm >= 16)      { boxInner = 184.6; boxCx = -200.0; boxCy = 438.0; rot = 23.4; }
    else if (boxCm >= 12) { boxInner = 141.0; boxCx = -640.0; boxCy = 156.0; rot = 0.0; }
    else                  { boxInner = 95.5;  boxCx = -651.2; boxCy = 737.1; rot = 30.7; }
    float e = 90;                                    // bottom edge: car drives up the photo (box +v)
    if (edge.equals("left")) e = 0;                  // from the left side: car drives to the right (box +u)
    else if (edge.equals("right")) e = 180;
    else if (edge.equals("top")) e = 270;
    boxPhi = radians(rot + e);
  }
  // world pose -> box frame (car drives +X, entry edge on -X, left = +Y)
  float[] toBox(float x, float y, float th) {
    float dx = x - boxCx, dy = y - boxCy, c = cos(boxPhi), s = sin(boxPhi);
    return new float[] {c * dx + s * dy, -s * dx + c * dy, th - boxPhi};
  }
  String runFolder = "";
  PrintWriter rows, events, trials;
  TaskTimer_c update_timer = new TaskTimer_c(UPDATE_INTERVAL_MS);

  void reset() { if (rows != null) { logEvent("#SIM_BATCH_END,ABORTED_BY_RESET"); closeFiles(); } signal = 0; phase = IDLE; }
  int getSignal() { return signal; }
  void setSignal(int requested) { if (requested == 0) { reset(); return; } if (signal == 0) { signal = 1; phase = IDLE; } }
  void publishTelemetry(Robot_c robot) { }

  void update(Robot_c robot) {
    long now = robot.getMillis();
    if (!update_timer.isReady(now)) return;
    update_timer.resetTimer(now);
    robot.getSurfaceSensors();
    if (signal == 1) runTrials(robot, now);
  }

  long encL(Robot_c r) { return Math.round(r.odometry.encoders.left); }
  long encR(Robot_c r) { return Math.round(r.odometry.encoders.right); }
  float headingCounts(Robot_c r) { return (float)((encR(r) - initR) - (encL(r) - initL)); }
  float headingDeg(Robot_c r) { return degrees(headingCounts(r) * MM_PER_COUNT / B_EFF_MM); }
  float segPos(Robot_c r) { return 0.5 * ((encL(r) - segL) + (encR(r) - segR)) * MM_PER_COUNT; }
  float posFromEntryOff(Robot_c r) { return 0.5 * ((encL(r) - entryOffL) + (encR(r) - entryOffR)) * MM_PER_COUNT; }
  void holdHeading(float targetCounts) { driveL = initL; driveR = initR + Math.round(targetCounts); }

  void command(Robot_c robot, long now, int l, int r, String label) {
    robot.setMotorPWM(l, r);
    logEvent("#CMD," + trialNum + "," + label + "," + now + "," + now + "," + l + "," + r + ",1");
  }
  void toPhase(int p, long now) { phase = p; phaseStart = now; }

  void loadTrials() {
    trialList.clear(); trialNotes.clear(); trialEdge.clear();
    String[] lines = loadStrings(TRIALS_FILE);
    if (lines == null) { println("Missing " + TRIALS_FILE); return; }
    for (String line : lines) {
      line = trim(line);
      if (line.length() == 0 || line.startsWith("#") || line.startsWith("box")) continue;
      String[] p = split(line, ',');
      if (p.length < 4) continue;
      trialList.add(new float[] {float(trim(p[0])), float(trim(p[1])), float(trim(p[2])), float(trim(p[3]))});
      trialNotes.add(p.length > 4 ? trim(p[4]) : "");
      trialEdge.add(p.length > 5 ? trim(p[5]).toLowerCase() : "bottom");
    }
  }

  void configureVariant() {
    if (VARIANT.equals("3b")) { BACK_MM = 140.0; A_MAX_MM = 450.0; ALIGN_MAX_PASSES = 0; }
    else { BACK_MM = 80.0; A_MAX_MM = 1e9; ALIGN_MAX_PASSES = 3; }
  }

  void runTrials(Robot_c robot, long now) {
    if (phase == DONE) return;
    if (phase == IDLE) { configureVariant(); loadTrials(); openFiles(); startTrial(robot, now); }
    else if (phase == GAP) {
      if (now - phaseStart < GAP_MS) return;
      if (trialNum >= trialList.size()) { finishBatch(); return; }
      startTrial(robot, now);
    }
    if (phase == BASELINE && now - phaseStart >= BASELINE_MS) {
      for (int i = 0; i < 3; i++) aboveCount[i] = 0;
      driveL = encL(robot); driveR = encR(robot);
      initL = driveL; initR = driveR; sideFound = false;
      segL = initL; segR = initR;
      for (int i = 0; i < 5; i++) edgeS[i] = -1;
      firstS = -1; alignDeg = 0; alignCounts = 0; alignPass = 0;
      if (VARIANT.equals("2")) { startMapPark2(robot, now); }
      else { command(robot, now, DRIVE_PWM, DRIVE_PWM, "A_DRIVE"); toPhase(A_DRIVE, now); }
    }
    if (phase == BASELINE || phase == GAP || phase == DONE) { if (phase == BASELINE) writeRow(robot, now); return; }
    int sampled = phase;
    writeRow(robot, now);
    float[] dn = robot.surface.reading;

    if (sampled == A_DRIVE) {
      float sNow = segPos(robot);
      for (int i = 0; i < 5; i++) {
        if (edgeS[i] < 0 && dn[i] >= EDGE_THRESHOLD[i]) {
          edgeS[i] = sNow;
          logEvent("#EDGE_HIT," + trialNum + "," + now + ",DN" + (i + 1) + "," + round(dn[i]) + ",s_mm=" + nf(sNow, 0, 1));
          if (firstS < 0) firstS = sNow;
        }
      }
      boolean all = true;
      for (int i = 0; i < 5; i++) if (edgeS[i] < 0) all = false;
      if (firstS >= 0 && (all || sNow - firstS >= EDGE_PAST_MM)) {
        command(robot, now, 0, 0, "EDGE_STOP");
        if (edgeS[0] >= 0 && edgeS[4] >= 0) {
          alignDeg = degrees(atan2(edgeS[4] - edgeS[0], DN15_SPACING_MM));
          backTargetMm = 0.5 * (edgeS[0] + edgeS[4]) - BACK_MM;
          logEvent("#EDGE_ANGLE," + trialNum + ",s1=" + nf(edgeS[0], 0, 1) + ",s2=" + nf(edgeS[1], 0, 1) + ",s3=" + nf(edgeS[2], 0, 1)
            + ",s4=" + nf(edgeS[3], 0, 1) + ",s5=" + nf(edgeS[4], 0, 1) + ",angle_deg=" + nf(alignDeg, 0, 2) + ",back_target_mm=" + nf(backTargetMm, 0, 1));
          toPhase(A_SETTLE, now);
        } else {
          logEvent("#ALIGN_FAIL," + trialNum + ",INCOMPLETE");
          timedOut = true; toPhase(STOPPING, now);
        }
      } else if (now - phaseStart >= DRIVE_TIMEOUT_MS || sNow >= A_MAX_MM) {
        command(robot, now, 0, 0, "TIMEOUT_STOP");
        logEvent("#ALIGN_FAIL," + trialNum + ",NO_EDGE,s_mm=" + nf(sNow, 0, 1));
        timedOut = true; toPhase(STOPPING, now);
      } else steer(robot, DRIVE_PWM);
    } else if (sampled == A_SETTLE) {
      if (now - phaseStart >= SETTLE_MS) {
        holdHeading(0);
        float pos0 = segPos(robot);
        revLeadMm = min(REV_COAST_MM, LEAD_FRAC * (pos0 - backTargetMm));
        if (revLeadMm < 0) revLeadMm = 0;
        command(robot, now, -DRIVE_PWM, -DRIVE_PWM, "A_BACK");
        toPhase(A_BACK, now);
      }
    } else if (sampled == A_BACK) {
      float pos = segPos(robot);
      boolean reached = pos <= backTargetMm + revLeadMm;
      boolean tout = now - phaseStart >= REVERSE_TIMEOUT_MS;
      if (reached || tout) {
        command(robot, now, 0, 0, reached ? "A_BACK_STOP" : "A_BACK_TIMEOUT_STOP");
        logEvent("#BACK_STOP," + trialNum + "," + now + "," + (reached ? "REACHED" : "TIMEOUT") + ",pos_mm=" + nf(pos, 0, 1) + ",lead_mm=" + nf(revLeadMm, 0, 1));
        if (!reached) timedOut = true;
        toPhase(A_SETTLE2, now);
      } else steer(robot, -DRIVE_PWM);
    } else if (sampled == A_SETTLE2 || sampled == A_SETTLE3) {
      if (now - phaseStart >= SETTLE_MS) {
        alignCounts = radians(alignDeg) * B_EFF_MM / MM_PER_COUNT;
        float errDeg = degrees((alignCounts - headingCounts(robot)) * MM_PER_COUNT / B_EFF_MM);
        if (sampled == A_SETTLE3)
          logEvent("#ALIGN_CHECK," + trialNum + "," + now + ",pass=" + alignPass + ",target_deg=" + nf(alignDeg, 0, 2) + ",err_deg=" + nf(errDeg, 0, 2));
        if (abs(errDeg) > ALIGN_TOL_DEG && alignPass < ALIGN_MAX_PASSES) {
          alignPass++;
          leadFracNow = ALIGN_LEAD_FRAC;
          startTurn(robot, alignCounts);
          toPhase(A_TURN, now);
        } else {
          logEvent("#ALIGN_DONE," + trialNum + "," + now + ",passes=" + alignPass + ",target_deg=" + nf(alignDeg, 0, 2) + ",residual_err_deg=" + nf(errDeg, 0, 2));
          startMapPark2(robot, now);
        }
      }
    } else if (sampled == A_TURN) {
      turnStep(robot, now, A_SETTLE3);
    } else if (sampled == DRIVING) {
      int hit = checkLine(dn);
      if (hit >= 0) {
        entryOnL = encL(robot); entryOnR = encR(robot);
        logEvent("#ENTRY_ON," + trialNum + "," + now + ",DN" + (DETECT_CHANNEL[hit] + 1) + "," + entryOnL + "," + entryOnR
          + ",heading_vs_normal_deg=" + nf(headingDeg(robot), 0, 2));
        whiteCount = 0;
        toPhase(ON_ENTRY, now);
        steer(robot, DRIVE_PWM);
      } else if (now - phaseStart >= DRIVE_TIMEOUT_MS) {
        command(robot, now, 0, 0, "TIMEOUT_STOP");
        logEvent("#LINE_TIMEOUT," + trialNum + "," + now);
        timedOut = true; toPhase(STOPPING, now);
      } else steer(robot, DRIVE_PWM);
    } else if (sampled == ON_ENTRY) {
      boolean allWhite = true;
      for (int i = 0; i < 3; i++) if (dn[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) allWhite = false;
      whiteCount = allWhite ? whiteCount + 1 : 0;
      if (whiteCount >= CONFIRM_SAMPLES) {
        entryOffL = encL(robot); entryOffR = encR(robot);
        logEvent("#ENTRY_OFF," + trialNum + "," + now + "," + entryOffL + "," + entryOffR);
        for (int i = 0; i < 3; i++) aboveCount[i] = 0;
        toPhase(INSIDE, now);
      } else if (now - phaseStart >= INSIDE_TIMEOUT_MS) {
        command(robot, now, 0, 0, "TAPE_TIMEOUT_STOP");
        logEvent("#TAPE_TIMEOUT," + trialNum); timedOut = true; toPhase(STOPPING, now);
        return;
      }
      steer(robot, DRIVE_PWM);
    } else if (sampled == INSIDE) {
      int hit = checkLine(dn);
      if (hit >= 0) {
        command(robot, now, 0, 0, "FAR_STOP");
        long fl = encL(robot), fr = encR(robot);
        float inner = 0.5 * ((fl - entryOffL) + (fr - entryOffR)) * MM_PER_COUNT;
        float tape = 0.5 * ((entryOffL - entryOnL) + (entryOffR - entryOnR)) * MM_PER_COUNT;
        logEvent("#FAR_ON," + trialNum + "," + now + ",DN" + (DETECT_CHANNEL[hit] + 1) + "," + fl + "," + fr);
        logEvent("#BOX_SIZE," + trialNum + ",inner_raw_mm=" + nf(inner, 0, 1) + ",tape_raw_mm=" + nf(tape, 0, 1));
        boxLMm = inner + K_MM;
        targetMm = boxLMm / 2.0 + BUMPER_FROM_CENTRE_MM - D_OFF_MM;
        long dt = now - phaseStart;
        fwdSpeed = dt > 0 ? inner / dt : 0.25;
        logEvent("#PARK_PLAN," + trialNum + ",box_l_mm=" + nf(boxLMm, 0, 1) + ",target_from_entry_off_mm=" + nf(targetMm, 0, 1)
          + ",fwd_speed_mm_per_ms=" + nf(fwdSpeed, 0, 4));
        toPhase(SETTLE, now);
      } else if (now - phaseStart >= INSIDE_TIMEOUT_MS) {
        command(robot, now, 0, 0, "INSIDE_TIMEOUT_STOP");
        logEvent("#INSIDE_TIMEOUT," + trialNum); timedOut = true; toPhase(STOPPING, now);
      } else steer(robot, DRIVE_PWM);
    } else if (sampled == SETTLE) {
      if (now - phaseStart >= SETTLE_MS) {
        holdHeading(0);
        histN = 0;
        float pos0 = posFromEntryOff(robot);
        revLeadMm = min(REV_COAST_MM, LEAD_FRAC * (pos0 - targetMm));
        if (revLeadMm < 0) revLeadMm = 0;
        command(robot, now, -DRIVE_PWM, -DRIVE_PWM, "REVERSE");
        toPhase(REVERSING, now);
      }
    } else if (sampled == REVERSING) {
      float pos = posFromEntryOff(robot);
      long pc = (encL(robot) + encR(robot)) / 2;
      for (int i = 5; i > 0; i--) { posHist[i] = posHist[i - 1]; timeHist[i] = timeHist[i - 1]; }
      posHist[0] = pc; timeHist[0] = now; if (histN < 6) histN++;
      float revSpeed = 0;
      if (histN >= 6 && timeHist[0] > timeHist[5]) revSpeed = (posHist[5] - posHist[0]) * MM_PER_COUNT / (float)(timeHist[0] - timeHist[5]);
      boolean reached = pos <= targetMm + revLeadMm;
      boolean tout = now - phaseStart >= REVERSE_TIMEOUT_MS;
      if (reached || tout) {
        command(robot, now, 0, 0, reached ? "PARK_STOP" : "REVERSE_TIMEOUT_STOP");
        logEvent("#PARK_STOP," + trialNum + "," + now + "," + (reached ? "REACHED" : "REVERSE_TIMEOUT") + ",pos_from_entry_off_mm=" + nf(pos, 0, 1)
          + ",lead_mm=" + nf(revLeadMm, 0, 1) + ",rev_speed_mm_per_ms=" + nf(revSpeed, 0, 4));
        if (!reached) timedOut = true;
        toPhase(SETTLE2, now);
      } else steer(robot, -DRIVE_PWM);
    } else if (sampled == SETTLE2) {
      if (now - phaseStart >= SETTLE_MS) {
        logEvent("#ALONG_DONE," + trialNum + "," + now + ",pos_from_entry_off_mm=" + nf(posFromEntryOff(robot), 0, 1) + ",heading_deg=" + nf(headingDeg(robot), 0, 2));
        logPose("ALONG_DONE", robot, now);
        leadFracNow = LEAD_FRAC;
        startTurn(robot, HALF_PI * B_EFF_MM / MM_PER_COUNT);
        toPhase(TURN1, now);
      }
    } else if (sampled == TURN1) {
      turnStep(robot, now, SETTLE3);
    } else if (sampled == SETTLE3) {
      if (now - phaseStart >= SETTLE_MS) {
        segL = encL(robot); segR = encR(robot);
        holdHeading(HALF_PI * B_EFF_MM / MM_PER_COUNT);
        for (int i = 0; i < 3; i++) aboveCount[i] = 0;
        histN = 0;
        logEvent("#SIDE_START," + trialNum + "," + now + ",heading_deg=" + nf(headingDeg(robot), 0, 2));
        command(robot, now, DRIVE_PWM, DRIVE_PWM, "SIDE_DRIVE");
        toPhase(SIDE_DRIVE, now);
      }
    } else if (sampled == SIDE_DRIVE) {
      float v = speedNow((encL(robot) + encR(robot)) / 2, now);
      int hit = checkLine(dn);
      if (hit >= 0 || now - phaseStart >= SIDE_TIMEOUT_MS) {
        command(robot, now, 0, 0, hit >= 0 ? "SIDE_STOP" : "SIDE_TIMEOUT_STOP");
        sideOnMm = segPos(robot);
        sideFound = hit >= 0;
        float dOn = D_ON0_MM + LAG_MS * v;
        sideTargetMm = sideOnMm - (dOn + boxLMm / 2.0 - BUMPER_FROM_CENTRE_MM);
        logEvent("#SIDE_ON," + trialNum + "," + now + "," + (sideFound ? "FOUND" : "TIMEOUT") + ",side_on_mm=" + nf(sideOnMm, 0, 1)
          + ",speed_mm_per_ms=" + nf(v, 0, 4) + ",d_on_mm=" + nf(dOn, 0, 1) + ",width_used_mm=" + nf(boxLMm, 0, 1) + ",side_target_mm=" + nf(sideTargetMm, 0, 1));
        toPhase(SETTLE4, now);
      } else steer(robot, DRIVE_PWM);
    } else if (sampled == SETTLE4) {
      if (now - phaseStart >= SETTLE_MS) {
        float pos0 = segPos(robot);
        if (!sideFound || pos0 <= sideTargetMm) {
          logEvent("#SIDE_REV_SKIPPED," + trialNum + ",pos_mm=" + nf(pos0, 0, 1) + ",side_target_mm=" + nf(sideTargetMm, 0, 1));
          toPhase(SETTLE5, now);
        } else {
          revLeadMm = min(REV_COAST_MM, LEAD_FRAC * (pos0 - sideTargetMm));
          command(robot, now, -DRIVE_PWM, -DRIVE_PWM, "SIDE_REV");
          toPhase(SIDE_REV, now);
        }
      }
    } else if (sampled == SIDE_REV) {
      float pos = segPos(robot);
      boolean reached = pos <= sideTargetMm + revLeadMm;
      boolean tout = now - phaseStart >= REVERSE_TIMEOUT_MS;
      if (reached || tout) {
        command(robot, now, 0, 0, reached ? "SIDE_PARK_STOP" : "SIDE_REV_TIMEOUT_STOP");
        logEvent("#SIDE_STOP," + trialNum + "," + now + "," + (reached ? "REACHED" : "TIMEOUT") + ",pos_mm=" + nf(pos, 0, 1) + ",lead_mm=" + nf(revLeadMm, 0, 1));
        if (!reached) timedOut = true;
        toPhase(SETTLE5, now);
      } else steer(robot, -DRIVE_PWM);
    } else if (sampled == SETTLE5) {
      if (now - phaseStart >= SETTLE_MS) {
        logEvent("#SIDE_DONE," + trialNum + "," + now + ",pos_mm=" + nf(segPos(robot), 0, 1) + ",heading_deg=" + nf(headingDeg(robot), 0, 2));
        leadFracNow = LEAD_FRAC;
        startTurn(robot, 0);
        toPhase(TURN2, now);
      }
    } else if (sampled == TURN2) {
      turnStep(robot, now, STOPPING);
    } else if (sampled == STOPPING && now - phaseStart >= AFTER_STOP_MS) {
      command(robot, now, 0, 0, "FINAL_STOP");
      logPose("REST", robot, now);
      logEvent("#TRIAL_END," + trialNum + "," + (timedOut ? "TIMEOUT" : "COMPLETE"));
      writeTrialSummary(robot);
      toPhase(GAP, now);
    }
  }

  void steer(Robot_c robot, int base) {
    long e = (encR(robot) - driveR) - (encL(robot) - driveL);
    float u = constrain(STEER_KP * e, -STEER_MAX_PWM, STEER_MAX_PWM);
    int ui = Math.round(u);
    robot.setMotorPWM(base + ui, base - ui);
  }

  void startTurn(Robot_c robot, float targetCounts) {
    turnTargetCounts = targetCounts;
    turnTotalCounts = abs(targetCounts - headingCounts(robot));
    turnL0 = encL(robot); turnR0 = encR(robot);
  }

  void turnStep(Robot_c robot, long now, int next) {
    float err = turnTargetCounts - headingCounts(robot);
    float lead = radians(TURN_LEAD_DEG) * B_EFF_MM / MM_PER_COUNT;
    if (lead > leadFracNow * turnTotalCounts) lead = leadFracNow * turnTotalCounts;
    boolean tout = now - phaseStart >= TURN_TIMEOUT_MS;
    if (abs(err) <= lead || tout) {
      command(robot, now, 0, 0, "TURN_STOP");
      logEvent("#TURN_STOP," + trialNum + "," + now + ",target_deg=" + nf(degrees(turnTargetCounts * MM_PER_COUNT / B_EFF_MM), 0, 1)
        + ",err_deg=" + nf(degrees(err * MM_PER_COUNT / B_EFF_MM), 0, 1) + "," + (tout ? "TIMEOUT" : "REACHED"));
      if (tout) timedOut = true;
      toPhase(next, now);
      return;
    }
    int s = err > 0 ? 1 : -1;
    long al = Math.abs(encL(robot) - turnL0), ar = Math.abs(encR(robot) - turnR0);
    float ub = constrain(TURN_BAL_KP * (ar - al), -TURN_BAL_MAX_PWM, TURN_BAL_MAX_PWM);
    int u = Math.round(ub);
    robot.setMotorPWM(-s * (TURN_PWM + u), s * (TURN_PWM - u));
  }

  float speedNow(long pc, long t) {
    for (int i = 5; i > 0; i--) { posHist[i] = posHist[i - 1]; timeHist[i] = timeHist[i - 1]; }
    posHist[0] = pc; timeHist[0] = t; if (histN < 6) histN++;
    int k = histN - 1;
    if (k == 0 || timeHist[0] <= timeHist[k]) return 0;
    return (posHist[0] - posHist[k]) * MM_PER_COUNT / (float)(timeHist[0] - timeHist[k]);
  }

  void startMapPark2(Robot_c robot, long now) {
    initR += Math.round(alignCounts);
    holdHeading(0);
    for (int i = 0; i < 3; i++) aboveCount[i] = 0;
    sideFound = false; histN = 0;
    logEvent("#MAPPARK2_START," + trialNum + "," + now + ",heading_vs_normal_deg=" + nf(headingDeg(robot), 0, 2));
    logPose("MAPPARK2_START", robot, now);
    command(robot, now, DRIVE_PWM, DRIVE_PWM, "DRIVE");
    toPhase(DRIVING, now);
  }

  int checkLine(float[] dn) {
    int hit = -1;
    for (int i = 0; i < 3; i++) {
      if (dn[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) {
        aboveCount[i]++;
        if (aboveCount[i] >= CONFIRM_SAMPLES && hit < 0) hit = i;
      } else aboveCount[i] = 0;
    }
    return hit;
  }

  void startTrial(Robot_c robot, long now) {
    trialNum++; sampleNum = 0; timedOut = false;
    float[] t = trialList.get(trialNum - 1);
    selectBox(t[0], trialEdge.get(trialNum - 1));
    // start pose in the BOX frame (car drives +X towards the entry edge, entry edge = -X side, car's left = +Y):
    // bumper centre d mm before the entry tape outer edge, measured along the box normal;
    // heading angle_deg CCW from the normal (+ = nose to the car's left); lateral offset of the bumper centre (+ = left).
    float thL = radians(t[2]);
    float outerX = -boxInner / 2.0 - TAPE_WIDTH_MM;
    float bxL = outerX - t[1], byL = t[3];
    float xL = bxL - BUMPER_FROM_CENTRE_MM * cos(thL), yL = byL - BUMPER_FROM_CENTRE_MM * sin(thL);
    float x = boxCx + cos(boxPhi) * xL - sin(boxPhi) * yL, y = boxCy + sin(boxPhi) * xL + cos(boxPhi) * yL, th = thL + boxPhi;
    robot.resetForRun(x, y, th, 0, 0);
    robot.getSurfaceSensors();
    logEvent("#TRIAL_BEGIN," + trialNum + "," + now);
    logEvent("#TRIAL_CONFIG," + trialNum + ",MapPark" + VARIANT + "_sim_v1,box_cm=" + nf(t[0], 0, 1) + ",box_inner_mm=" + nf(boxInner, 0, 1)
      + ",start_d_mm=" + nf(t[1], 0, 1) + ",start_angle_deg=" + nf(t[2], 0, 1) + ",start_lateral_mm=" + nf(t[3], 0, 1)
      + ",model=" + MODEL_LABEL + ",sensor_ahead_mm=" + nf(SENSOR_AHEAD_MM, 0, 1) + ",note=" + trialNotes.get(trialNum - 1));
    command(robot, now, 0, 0, "BASELINE");
    toPhase(BASELINE, now);
  }

  void writeRow(Robot_c robot, long now) {
    float[] dn = robot.surface.reading;
    rows.println(trialNum + "," + sampleNum + "," + now + "," + round(robot.motors.left.pwm) + "," + round(robot.motors.right.pwm)
      + "," + encL(robot) + "," + encR(robot) + "," + round(dn[0]) + "," + round(dn[1]) + "," + round(dn[2]) + ","
      + round(dn[3]) + "," + round(dn[4]) + "," + PHASE_NAMES[phase]);
    sampleNum++;
  }

  void logPose(String label, Robot_c robot, long now) {
    RobotPose_c p = robot.odometry.pose;
    logEvent("#POSE," + trialNum + "," + label + "," + now + ",true," + nf(p.x, 0, 1) + "," + nf(p.y, 0, 1) + "," + nf(degrees(p.theta), 0, 2));
  }
  void logEvent(String line) { events.println(line); }

  void writeTrialSummary(Robot_c robot) {
    RobotPose_c p = robot.odometry.pose;
    float[] q = toBox(p.x, p.y, p.theta);          // q = car pose in the box frame
    float bx = q[0] + BUMPER_FROM_CENTRE_MM * cos(q[2]), by = q[1] + BUMPER_FROM_CENTRE_MM * sin(q[2]);
    float outerX = -boxInner / 2.0 - TAPE_WIDTH_MM;
    float a = bx - outerX;
    float b = boxInner / 2.0 - by;
    float h = boxInner / 2.0;
    // car = 95 mm circle about the axle centre; "inside" = fully inside the inner square (no tape touched)
    boolean inside = q[0] - 47.5 >= -h && q[0] + 47.5 <= h && q[1] - 47.5 >= -h && q[1] + 47.5 <= h;
    float[] t = trialList.get(trialNum - 1);
    trials.println(trialNum + "," + VARIANT + "," + nf(t[0], 0, 1) + "," + nf(t[1], 0, 1) + "," + nf(t[2], 0, 1) + "," + nf(t[3], 0, 1) + ","
      + (timedOut ? "TIMEOUT" : "COMPLETE") + "," + nf(a / 10.0, 0, 2) + "," + nf(b / 10.0, 0, 2) + ","
      + nf(degrees(atan2(sin(q[2]), cos(q[2]))), 0, 2) + "," + (inside ? "yes" : "no") + ","
      + nf(q[0], 0, 1) + "," + nf(q[1], 0, 1) + "," + nf(alignDeg, 0, 2) + "," + nf(boxLMm, 0, 1) + "," + trialNotes.get(trialNum - 1));
    rows.flush(); events.flush(); trials.flush();
    lastResult = "Trial " + trialNum + " (" + nf(t[0], 0, 1) + " cm box): " + (timedOut ? "TIMEOUT  " : "") + "a = " + nf(a / 10.0, 0, 1)
      + " cm, b = " + nf(b / 10.0, 0, 1) + " cm, heading " + nf(degrees(atan2(sin(q[2]), cos(q[2]))), 0, 1) + " deg, " + (inside ? "INSIDE" : "NOT inside");
    println(lastResult);
  }

  void openFiles() {
    runFolder = "sim_measurements/" + nf(year(), 4) + nf(month(), 2) + nf(day(), 2) + "_" + nf(hour(), 2) + nf(minute(), 2)
      + nf(second(), 2) + "_" + MODEL_LABEL + "_mp" + VARIANT + "/";
    rows = createWriter(sketchPath(runFolder + "linestop_snapshots.csv"));
    events = createWriter(sketchPath(runFolder + "events.log"));
    trials = createWriter(sketchPath(runFolder + "sim_mappark_trials.csv"));
    rows.println("trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count,dn1,dn2,dn3,dn4,dn5,state");
    trials.println("trial_num,variant,box_cm,start_d_mm,start_angle_deg,start_lateral_mm,status,a_cm,b_cm,heading_deg,inside,rest_x_from_centre_mm,rest_y_from_centre_mm,edge_angle_est_deg,box_l_mm,note");
    logEvent("#CONFIG,0,MapPark" + VARIANT + "_sim_v1,model=" + MODEL_LABEL + ",trials_file=" + TRIALS_FILE + ",back_mm=" + nf(BACK_MM, 0, 1)
      + ",align_max_passes=" + ALIGN_MAX_PASSES + ",sim_wheel_sep_mm=" + nf(SIM_WHEEL_SEPARATION_MM, 0, 1));
    trialNum = 0;
    println("Simulated MapPark" + VARIANT + " trials -> " + sketchPath(runFolder));
  }
  void finishBatch() { logEvent("#SIM_BATCH_END,COMPLETE"); closeFiles(); phase = DONE; println("Simulated trials done: " + trialNum); if (EXIT_WHEN_DONE) exit(); }
  void closeFiles() { rows.flush(); rows.close(); rows = null; events.flush(); events.close(); events = null; trials.flush(); trials.close(); trials = null; }
}
