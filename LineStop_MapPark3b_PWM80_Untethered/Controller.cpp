#include "Controller.h"

void Controller_c::printConfig(const char *tag) {
  flashLog.printf("#%s,%lu,LineStop_mappark3b_pwm80_v1,steer_kp=%.3f,steer_max_pwm=%d,team=%s,mode=%s,update_ms=%lu,baseline_ms=%lu,drive_timeout_ms=%lu,after_stop_ms=%lu,drive_pwm=%d,confirm_samples=%u,slow_pwm=%d,target_past_line_mm=%.1f,coast_lead_mm=%.1f,slow_timeout_ms=%lu",
    tag, trial_num, STEER_KP, STEER_MAX_PWM, team, CALIBRATE_MODE ? "CALIBRATE" : "TRIAL", UPDATE_INTERVAL_MS, BASELINE_MS,
    DRIVE_TIMEOUT_MS, AFTER_STOP_MS, drivePwm(), CONFIRM_SAMPLES, SLOW_PWM, TARGET_PAST_LINE_MM,
    COAST_LEAD_MM, SLOW_TIMEOUT_MS);
  for (uint8_t i = 0; i < N_DETECT; ++i)
    flashLog.printf(",thr_dn%u=%u", DETECT_CHANNEL[i] + 1, LINE_THRESHOLD[i]);
  flashLog.println();
}

const char *Controller_c::phaseName() {
  switch (phase) {
    case BASELINE: return "BASELINE";
    case A_DRIVE: return "ADRIVE";
    case A_SETTLE: return "ASETTLE";
    case A_BACK: return "ABACK";
    case A_SETTLE2: return "ASETTLE2";
    case A_TURN: return "ATURN";
    case A_SETTLE3: return "ASETTLE3";
    case DRIVING: return "DRIVING";
    case SLOWING: return "SLOWING";
    case ON_ENTRY: return "ONENTRY";
    case INSIDE: return "INSIDE";
    case SETTLE: return "SETTLE";
    case REVERSING: return "REVERSING";
    case SETTLE2: return "SETTLE2";
    case TURN1: return "TURN1";
    case SETTLE3: return "SETTLE3";
    case SIDE_DRIVE: return "SIDEDRIVE";
    case SETTLE4: return "SETTLE4";
    case SIDE_REV: return "SIDEREV";
    case SETTLE5: return "SETTLE5";
    case TURN2: return "TURN2";
    case STOPPING: return "STOPPING";
    default: return "OTHER";
  }
}

bool Controller_c::thresholdsSet() {
  for (uint8_t i = 0; i < N_DETECT; ++i)
    if (LINE_THRESHOLD[i] == 0) return false;
  return true;
}

void Controller_c::begin(Robot_c &robot, const char *team_name) {
  team = team_name;
  if (!CALIBRATE_MODE)
    flashLog.println("trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count,dn1,dn2,dn3,dn4,dn5,state");
  printConfig("CONFIG");
  if (!command(robot, 0, 0, "BOOT_STOP")) { fail(robot, "BOOT_STOP_NOT_ACKNOWLEDGED"); return; }
  if (CALIBRATE_MODE) flashLog.println("#CAL_HEADER,timestamp_ms,dn1,dn2,dn3,dn4,dn5");
  else if (!thresholdsSet()) flashLog.println("#WARNING,LINE_THRESHOLD_NOT_SET,trials_refused");
  else flashLog.println("#READY,place_robot_before_line_then_press_button_once");
}

bool Controller_c::buttonEdge(unsigned long now) {
  bool pressed = digitalRead(3) == LOW;
  if (pressed != raw_pressed) { raw_pressed = pressed; button_change_ts = now; }
  if (now - button_change_ts >= 40 && stable_pressed != raw_pressed) {
    stable_pressed = raw_pressed;
    return stable_pressed;
  }
  return false;
}

bool Controller_c::command(Robot_c &robot, int left, int right, const char *label) {
  unsigned long before = robot.getMillis();
  bool ok = robot.setMotorPWM(left, right);
  unsigned long after = robot.getMillis();
  // Command request/acknowledgement times are not physical actuation times.
  flashLog.printf("#CMD,%lu,%s,%lu,%lu,%d,%d,%u\n", trial_num, label, before, after, left, right, ok ? 1U : 0U);
  return ok;
}

void Controller_c::fail(Robot_c &robot, const char *reason) {
  robot.setMotorPWM(0, 0);
  phase = FAULT;
  robot.setLED(255, 0, 0, 50);
  flashLog.printf("#FAULT,%lu,%s\n", trial_num, reason);
  flashLog.printf("#TRIAL_END,%lu,FAULT\n", trial_num);
}

bool Controller_c::sample(Robot_c &robot) {
  unsigned long read_start = robot.getMillis();
  if (!robot.getEncoders()) { fail(robot, "ENCODER_READ_FAILED"); return false; }
  if (!robot.getSurfaceSensors()) { fail(robot, "SURFACE_READ_FAILED"); return false; }
  unsigned long read_end = robot.getMillis();
  // Only successful reads become rows; timestamp approximates read completion.
  if (read_end - read_start > 3) flashLog.printf("#SLOW_READ,%lu,%lu,%lu\n", trial_num, read_start, read_end);
  const uint16_t *dn = robot.surface.reading;
  if (!logThisRow()) { ++sample_num; return true; }
  flashLog.printf("%lu,%lu,%lu,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%s\n", trial_num, sample_num, read_end,
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount(),
    dn[0], dn[1], dn[2], dn[3], dn[4], phaseName());
  ++sample_num;
  return true;
}

// Returns the index into DETECT_CHANNEL of the first channel whose reading has
// been >= threshold for CONFIRM_SAMPLES consecutive samples, or -1.
int Controller_c::checkLine(const uint16_t *dn, unsigned long ts) {
  int hit = -1;
  for (uint8_t i = 0; i < N_DETECT; ++i) {
    if (dn[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) {
      if (above_count[i] == 0) { first_cross_sample[i] = sample_num - 1; first_cross_ts[i] = ts; }
      if (above_count[i] < 255) ++above_count[i];
      if (above_count[i] >= CONFIRM_SAMPLES && hit < 0) hit = i;
    } else {
      above_count[i] = 0;
    }
  }
  return hit;
}

void Controller_c::calibrate(Robot_c &robot, unsigned long now) {
  if (now - cal_ts < CALIBRATE_PRINT_MS) return;
  cal_ts = now;
  if (!robot.getSurfaceSensors()) { flashLog.println("#CAL_READ_FAILED"); return; }
  const uint16_t *dn = robot.surface.reading;
  flashLog.printf("#CAL,%lu,%u,%u,%u,%u,%u\n", now, dn[0], dn[1], dn[2], dn[3], dn[4]);
  // Hand-marking aid: green while any detection channel reads >= its
  // threshold, so the trigger point can be found by pushing the robot slowly.
  bool black = false;
  for (uint8_t i = 0; i < N_DETECT; ++i)
    if (dn[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) black = true;
  robot.setLED(0, black ? 255 : 0, 0, black ? 35 : 0);
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {
  (void)server; // Logs Serial CSV, not Digital Twin telemetry.
  unsigned long now = robot.getMillis();
  if (!update_timer.isReady(now)) return;
  update_timer.resetTimer(now);
  if (phase == FAULT) { robot.setMotorPWM(0, 0); return; }
  if (CALIBRATE_MODE) { calibrate(robot, now); return; }
  bool pressed = buttonEdge(now);
  if (phase == WAITING || phase == FINISHED) {
    if (!pressed) {
      if (now - ready_ts >= 1000) {
        ready_ts = now;
        flashLog.println(thresholdsSet() ? "#READY,place_robot_before_line_then_press_button_once"
                                       : "#WARNING,LINE_THRESHOLD_NOT_SET,trials_refused");
      }
      return;
    }
    if (!thresholdsSet()) { flashLog.println("#REFUSED,LINE_THRESHOLD_NOT_SET"); return; }
    if (trial_num >= N_SEQUENCE) { flashLog.println("#REFUSED,SEQUENCE_DONE"); return; }
    if (flashLog.ok() && !flashLog.hasRoom()) {
      flashLog.println("#REFUSED,FLASH_NEARLY_FULL"); robot.setLED(255, 0, 255, 50); return;
    }
    ++trial_num; sample_num = 0; timed_out = false;
    flashLog.printf("#TRIAL_BEGIN,%lu,%lu\n", trial_num, now);
    printConfig("TRIAL_CONFIG");
    if (!command(robot, 0, 0, "BASELINE")) { fail(robot, "BASELINE_COMMAND_FAILED"); return; }
    phase = BASELINE; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
  } else if (pressed) {
    if (!command(robot, 0, 0, "BUTTON_ABORT")) { fail(robot, "ABORT_COMMAND_FAILED"); return; }
    phase = FINISHED; robot.setLED(255, 80, 0, 35);
    flashLog.printf("#TRIAL_END,%lu,ABORTED\n", trial_num);
    return;
  }
  now = robot.getMillis();
  if (phase == BASELINE && now - phase_start >= BASELINE_MS) {
    for (uint8_t i = 0; i < N_DETECT; ++i) above_count[i] = 0;
    drive_left = (long)robot.getLeftEncoderCount(); drive_right = (long)robot.getRightEncoderCount();
    init_l = drive_left; init_r = drive_right; side_found = false;
    seg_l = init_l; seg_r = init_r;
    for (int i = 0; i < 5; ++i) edge_s[i] = -1;
    first_s = -1; align_deg = 0; align_counts = 0; align_pass = 0;
    if (!command(robot, drivePwm(), drivePwm(), "A_DRIVE")) { fail(robot, "DRIVE_COMMAND_FAILED"); return; }
    phase = A_DRIVE; phase_start = robot.getMillis(); robot.setLED(0, 255, 0, 35);
  }
  if (phase == WAITING || phase == FINISHED || phase == FAULT || phase == SLOWING) return;
  Phase sampled = phase;
  if (!sample(robot)) return;
  if (sampled == A_DRIVE) {
    unsigned long ts = robot.getMillis();
    float s_now = segPos(robot);
    const uint16_t *dn = robot.surface.reading;
    for (int i = 0; i < 5; ++i) {
      if (edge_s[i] < 0 && dn[i] >= EDGE_THRESHOLD[i]) {
        edge_s[i] = s_now;
        flashLog.printf("#EDGE_HIT,%lu,%lu,DN%d,%u,s_mm=%.1f\n", trial_num, ts, i + 1, dn[i], s_now);
        if (first_s < 0) first_s = s_now;
      }
    }
    bool all = true;
    for (int i = 0; i < 5; ++i) if (edge_s[i] < 0) all = false;
    if (first_s >= 0 && (all || s_now - first_s >= EDGE_PAST_MM)) {
      if (!command(robot, 0, 0, "EDGE_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      if (edge_s[0] >= 0 && edge_s[4] >= 0) {
        align_deg = degrees(atan2f(edge_s[4] - edge_s[0], DN15_SPACING_MM));
        float s_mid = 0.5f * (edge_s[0] + edge_s[4]);
        back_target_mm = s_mid - BACK_MM;
        flashLog.printf("#EDGE_ANGLE,%lu,s1=%.1f,s2=%.1f,s3=%.1f,s4=%.1f,s5=%.1f,angle_deg=%.2f,back_target_mm=%.1f\n", trial_num,
          edge_s[0], edge_s[1], edge_s[2], edge_s[3], edge_s[4], align_deg, back_target_mm);
        phase = A_SETTLE; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
      } else {
        flashLog.printf("#ALIGN_FAIL,%lu,INCOMPLETE,s1=%.1f,s5=%.1f\n", trial_num, edge_s[0], edge_s[4]);
        timed_out = true;
        phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(255, 80, 0, 35);
      }
    } else if (ts - phase_start >= DRIVE_TIMEOUT_MS || s_now >= A_MAX_MM) {
      if (!command(robot, 0, 0, "TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#ALIGN_FAIL,%lu,NO_EDGE,s_mm=%.1f\n", trial_num, s_now);
      timed_out = true;
      phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(255, 80, 0, 35);
    } else if (!steer(robot, DRIVE_PWM)) { return; }
  } else if (sampled == A_SETTLE) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      holdHeading(0);
      float pos0 = segPos(robot);
      rev_lead_mm = REV_COAST_MM;
      if (rev_lead_mm > LEAD_FRAC * (pos0 - back_target_mm)) rev_lead_mm = LEAD_FRAC * (pos0 - back_target_mm);
      if (rev_lead_mm < 0) rev_lead_mm = 0;
      if (!command(robot, -DRIVE_PWM, -DRIVE_PWM, "A_BACK")) { fail(robot, "REVERSE_COMMAND_FAILED"); return; }
      phase = A_BACK; phase_start = robot.getMillis(); robot.setLED(255, 0, 255, 35);
    }
  } else if (sampled == A_BACK) {
    float pos = segPos(robot);
    bool reached = pos <= back_target_mm + rev_lead_mm;
    bool tout = robot.getMillis() - phase_start >= REVERSE_TIMEOUT_MS;
    if (reached || tout) {
      if (!command(robot, 0, 0, reached ? "A_BACK_STOP" : "A_BACK_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#BACK_STOP,%lu,%lu,%s,pos_mm=%.1f,lead_mm=%.1f\n", trial_num, robot.getMillis(),
        reached ? "REACHED" : "TIMEOUT", pos, rev_lead_mm);
      if (!reached) timed_out = true;
      phase = A_SETTLE2; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
    } else if (!steer(robot, -DRIVE_PWM)) { return; }
  } else if (sampled == A_SETTLE2 || sampled == A_SETTLE3) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      align_counts = radians(align_deg) * B_EFF_MM / MM_PER_COUNT;
      float err_deg = degrees((align_counts - headingCounts(robot)) * MM_PER_COUNT / B_EFF_MM);
      if (sampled == A_SETTLE3)
        flashLog.printf("#ALIGN_CHECK,%lu,%lu,pass=%u,target_deg=%.2f,err_deg=%.2f\n", trial_num, robot.getMillis(),
          align_pass, align_deg, err_deg);
      if (fabsf(err_deg) > ALIGN_TOL_DEG && align_pass < ALIGN_MAX_PASSES) {
        ++align_pass;
        lead_frac_now = ALIGN_LEAD_FRAC;
        startTurn(robot, align_counts);
        phase = A_TURN; phase_start = robot.getMillis(); robot.setLED(255, 255, 255, 35);
      } else {
        flashLog.printf("#ALIGN_DONE,%lu,%lu,passes=%u,target_deg=%.2f,residual_err_deg=%.2f\n", trial_num, robot.getMillis(),
          align_pass, align_deg, err_deg);
        startMapPark2(robot);
      }
    }
  } else if (sampled == A_TURN) {
    turnStep(robot, A_SETTLE3);
  } else if (sampled == DRIVING) {
    unsigned long ts = robot.getMillis();
    int hit = checkLine(robot.surface.reading, ts);
    if (hit >= 0) {
      entry_on_l = (long)robot.getLeftEncoderCount(); entry_on_r = (long)robot.getRightEncoderCount();
      flashLog.printf("#ENTRY_ON,%lu,%lu,DN%u,%ld,%ld,first_cross_sample=%lu,confirm_sample=%lu,heading_vs_normal_deg=%.2f\n",
        trial_num, ts, DETECT_CHANNEL[hit] + 1, entry_on_l, entry_on_r, first_cross_sample[hit], sample_num - 1,
        degrees(headingCounts(robot) * MM_PER_COUNT / B_EFF_MM));
      white_count = 0;
      phase = ON_ENTRY; phase_start = robot.getMillis(); robot.setLED(255, 255, 0, 35);  // yellow on tape
      if (!steer(robot, DRIVE_PWM)) return;
    } else if (ts - phase_start >= DRIVE_TIMEOUT_MS) {
      if (!command(robot, 0, 0, "TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#LINE_TIMEOUT,%lu,%lu,%ld,%ld\n", trial_num, ts,
        (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount());
      timed_out = true;
      phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(255, 80, 0, 35);
    } else if (!steer(robot, DRIVE_PWM)) { return; }
  } else if (sampled == ON_ENTRY) {
    const uint16_t *dn = robot.surface.reading;
    bool all_white = true;
    for (uint8_t i = 0; i < N_DETECT; ++i)
      if (dn[DETECT_CHANNEL[i]] >= LINE_THRESHOLD[i]) all_white = false;
    white_count = all_white ? (uint8_t)(white_count + 1) : 0;
    if (white_count >= CONFIRM_SAMPLES) {
      entry_off_l = (long)robot.getLeftEncoderCount(); entry_off_r = (long)robot.getRightEncoderCount();
      flashLog.printf("#ENTRY_OFF,%lu,%lu,%ld,%ld,confirm_sample=%lu\n", trial_num, robot.getMillis(),
        entry_off_l, entry_off_r, sample_num - 1);
      for (uint8_t i = 0; i < N_DETECT; ++i) above_count[i] = 0;
      phase = INSIDE; phase_start = robot.getMillis(); robot.setLED(0, 255, 255, 35);  // cyan inside
    } else if (robot.getMillis() - phase_start >= INSIDE_TIMEOUT_MS) {
      if (!command(robot, 0, 0, "TAPE_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#TAPE_TIMEOUT,%lu\n", trial_num); timed_out = true;
      phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(255, 80, 0, 35);
      return;
    }
    if (!steer(robot, DRIVE_PWM)) return;
  } else if (sampled == INSIDE) {
    unsigned long ts = robot.getMillis();
    int hit = checkLine(robot.surface.reading, ts);
    if (hit >= 0) {
      if (!command(robot, 0, 0, "FAR_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      long fl = (long)robot.getLeftEncoderCount(), fr = (long)robot.getRightEncoderCount();
      float inner = 0.5f * (float)((fl - entry_off_l) + (fr - entry_off_r)) * MM_PER_COUNT;
      float tape = 0.5f * (float)((entry_off_l - entry_on_l) + (entry_off_r - entry_on_r)) * MM_PER_COUNT;
      flashLog.printf("#FAR_ON,%lu,%lu,DN%u,%ld,%ld,first_cross_sample=%lu,confirm_sample=%lu\n",
        trial_num, ts, DETECT_CHANNEL[hit] + 1, fl, fr, first_cross_sample[hit], sample_num - 1);
      flashLog.printf("#BOX_SIZE,%lu,inner_raw_mm=%.1f,tape_raw_mm=%.1f\n", trial_num, inner, tape);
      box_l_mm = inner + K_MM;
      target_mm = box_l_mm / 2.0f + BUMPER_FROM_CENTRE_MM - D_OFF_MM;
      unsigned long dt = ts - phase_start;  // INSIDE phase: constant forward speed, mm per ms
      fwd_speed = dt > 0 ? inner / (float)dt : 0.25f;
      flashLog.printf("#PARK_PLAN,%lu,box_l_mm=%.1f,target_from_entry_off_mm=%.1f,fwd_speed_mm_per_ms=%.4f\n",
        trial_num, box_l_mm, target_mm, fwd_speed);
      phase = SETTLE; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
    } else if (ts - phase_start >= INSIDE_TIMEOUT_MS) {
      if (!command(robot, 0, 0, "INSIDE_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#INSIDE_TIMEOUT,%lu\n", trial_num); timed_out = true;
      phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(255, 80, 0, 35);
    } else if (!steer(robot, DRIVE_PWM)) { return; }
  } else if (sampled == SETTLE) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      holdHeading(0);
      hist_n = 0;
      {
        float pos0 = 0.5f * (float)(((long)robot.getLeftEncoderCount() - entry_off_l) + ((long)robot.getRightEncoderCount() - entry_off_r)) * MM_PER_COUNT;
        rev_lead_mm = REV_COAST_MM;
        if (rev_lead_mm > LEAD_FRAC * (pos0 - target_mm)) rev_lead_mm = LEAD_FRAC * (pos0 - target_mm);
        if (rev_lead_mm < 0) rev_lead_mm = 0;
      }
      if (!command(robot, -DRIVE_PWM, -DRIVE_PWM, "REVERSE")) { fail(robot, "REVERSE_COMMAND_FAILED"); return; }
      phase = REVERSING; phase_start = robot.getMillis(); robot.setLED(255, 0, 255, 35);  // magenta reversing
    }
  } else if (sampled == REVERSING) {
    long l = (long)robot.getLeftEncoderCount(), r = (long)robot.getRightEncoderCount();
    float pos = 0.5f * (float)((l - entry_off_l) + (r - entry_off_r)) * MM_PER_COUNT;
    long pc = (l + r) / 2;
    unsigned long tnow = robot.getMillis();
    for (uint8_t i = 5; i > 0; --i) { pos_hist[i] = pos_hist[i - 1]; time_hist[i] = time_hist[i - 1]; }
    pos_hist[0] = pc; time_hist[0] = tnow; if (hist_n < 6) ++hist_n;
    float rev_speed = 0;
    if (hist_n >= 6 && time_hist[0] > time_hist[5])
      rev_speed = (float)(pos_hist[5] - pos_hist[0]) * MM_PER_COUNT / (float)(time_hist[0] - time_hist[5]);
    float lead = rev_lead_mm;
    bool reached = pos <= target_mm + lead;
    bool rev_timeout = tnow - phase_start >= REVERSE_TIMEOUT_MS;
    if (reached || rev_timeout) {
      if (!command(robot, 0, 0, reached ? "PARK_STOP" : "REVERSE_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#PARK_STOP,%lu,%lu,%s,pos_from_entry_off_mm=%.1f,lead_mm=%.1f,rev_speed_mm_per_ms=%.4f\n",
        trial_num, tnow, reached ? "REACHED" : "REVERSE_TIMEOUT", pos, lead, rev_speed);
      if (!reached) timed_out = true;
      phase = SETTLE2; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
    } else if (!steer(robot, -DRIVE_PWM)) { return; }
  } else if (sampled == SETTLE2) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      flashLog.printf("#ALONG_DONE,%lu,%lu,pos_from_entry_off_mm=%.1f,heading_deg=%.2f\n", trial_num, robot.getMillis(),
        0.5f * (float)(((long)robot.getLeftEncoderCount() - entry_off_l) + ((long)robot.getRightEncoderCount() - entry_off_r)) * MM_PER_COUNT,
        degrees(headingCounts(robot) * MM_PER_COUNT / B_EFF_MM));
      lead_frac_now = LEAD_FRAC;
      startTurn(robot, (PI / 2.0f) * B_EFF_MM / MM_PER_COUNT);
      phase = TURN1; phase_start = robot.getMillis(); robot.setLED(255, 255, 255, 35);  // white turning
    }
  } else if (sampled == TURN1) {
    turnStep(robot, SETTLE3);
  } else if (sampled == SETTLE3) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      seg_l = (long)robot.getLeftEncoderCount(); seg_r = (long)robot.getRightEncoderCount();
      holdHeading((PI / 2.0f) * B_EFF_MM / MM_PER_COUNT);
      for (uint8_t i = 0; i < N_DETECT; ++i) above_count[i] = 0;
      hist_n = 0;
      flashLog.printf("#SIDE_START,%lu,%lu,heading_deg=%.2f\n", trial_num, robot.getMillis(),
        degrees(headingCounts(robot) * MM_PER_COUNT / B_EFF_MM));
      if (!command(robot, DRIVE_PWM, DRIVE_PWM, "SIDE_DRIVE")) { fail(robot, "SIDE_COMMAND_FAILED"); return; }
      phase = SIDE_DRIVE; phase_start = robot.getMillis(); robot.setLED(0, 255, 0, 35);
    }
  } else if (sampled == SIDE_DRIVE) {
    unsigned long ts = robot.getMillis();
    float v = speedNow(((long)robot.getLeftEncoderCount() + (long)robot.getRightEncoderCount()) / 2, ts);
    int hit = checkLine(robot.surface.reading, ts);
    if (hit >= 0 || ts - phase_start >= SIDE_TIMEOUT_MS) {
      if (!command(robot, 0, 0, hit >= 0 ? "SIDE_STOP" : "SIDE_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      side_on_mm = segPos(robot);
      side_found = hit >= 0;
      float d_on = D_ON0_MM + LAG_MS * v;
      side_target_mm = side_on_mm - (d_on + box_l_mm / 2.0f - BUMPER_FROM_CENTRE_MM);
      flashLog.printf("#SIDE_ON,%lu,%lu,%s,side_on_mm=%.1f,speed_mm_per_ms=%.4f,d_on_mm=%.1f,width_used_mm=%.1f,side_target_mm=%.1f\n",
        trial_num, ts, side_found ? "FOUND" : "TIMEOUT", side_on_mm, v, d_on, box_l_mm, side_target_mm);
      phase = SETTLE4; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
    } else if (!steer(robot, DRIVE_PWM)) { return; }
  } else if (sampled == SETTLE4) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      float pos0 = segPos(robot);
      if (!side_found || pos0 <= side_target_mm) {
        flashLog.printf("#SIDE_REV_SKIPPED,%lu,pos_mm=%.1f,side_target_mm=%.1f\n", trial_num, pos0, side_target_mm);
        phase = SETTLE5; phase_start = robot.getMillis();
      } else {
        rev_lead_mm = REV_COAST_MM;
        if (rev_lead_mm > LEAD_FRAC * (pos0 - side_target_mm)) rev_lead_mm = LEAD_FRAC * (pos0 - side_target_mm);
        if (!command(robot, -DRIVE_PWM, -DRIVE_PWM, "SIDE_REV")) { fail(robot, "SIDE_REV_COMMAND_FAILED"); return; }
        phase = SIDE_REV; phase_start = robot.getMillis(); robot.setLED(255, 0, 255, 35);
      }
    }
  } else if (sampled == SIDE_REV) {
    float pos = segPos(robot);
    bool reached = pos <= side_target_mm + rev_lead_mm;
    bool tout = robot.getMillis() - phase_start >= REVERSE_TIMEOUT_MS;
    if (reached || tout) {
      if (!command(robot, 0, 0, reached ? "SIDE_PARK_STOP" : "SIDE_REV_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#SIDE_STOP,%lu,%lu,%s,pos_mm=%.1f,lead_mm=%.1f\n", trial_num, robot.getMillis(),
        reached ? "REACHED" : "TIMEOUT", pos, rev_lead_mm);
      if (!reached) timed_out = true;
      phase = SETTLE5; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
    } else if (!steer(robot, -DRIVE_PWM)) { return; }
  } else if (sampled == SETTLE5) {
    if (robot.getMillis() - phase_start >= SETTLE_MS) {
      flashLog.printf("#SIDE_DONE,%lu,%lu,pos_mm=%.1f,heading_deg=%.2f\n", trial_num, robot.getMillis(), segPos(robot),
        degrees(headingCounts(robot) * MM_PER_COUNT / B_EFF_MM));
      lead_frac_now = LEAD_FRAC;
      startTurn(robot, 0);
      phase = TURN2; phase_start = robot.getMillis(); robot.setLED(255, 255, 255, 35);
    }
  } else if (sampled == TURN2) {
    turnStep(robot, STOPPING);
  } else if (sampled == STOPPING && robot.getMillis() - phase_start >= AFTER_STOP_MS) {
    if (!command(robot, 0, 0, "FINAL_STOP")) { fail(robot, "FINAL_STOP_COMMAND_FAILED"); return; }
    phase = FINISHED; robot.setLED(0, 0, 0, 0);
    flashLog.printf("#TRIAL_END,%lu,%s\n", trial_num, timed_out ? "TIMEOUT" : "COMPLETE");
  }
}

// Heading hold: no #CMD line per tick (the requested PWM is in every CSV row).
bool Controller_c::steer(Robot_c &robot, int base) {
  long e = ((long)robot.getRightEncoderCount() - drive_right) - ((long)robot.getLeftEncoderCount() - drive_left);
  float u = STEER_KP * (float)e;
  if (u > STEER_MAX_PWM) u = STEER_MAX_PWM;
  if (u < -STEER_MAX_PWM) u = -STEER_MAX_PWM;
  int ui = (int)lroundf(u);
  if (!robot.setMotorPWM(base + ui, base - ui)) { fail(robot, "STEER_COMMAND_FAILED"); return false; }
  return true;
}

void Controller_c::startTurn(Robot_c &robot, float target_counts) {
  turn_target_counts = target_counts;
  turn_total_counts = fabsf(target_counts - headingCounts(robot));
  turn_l0 = (long)robot.getLeftEncoderCount(); turn_r0 = (long)robot.getRightEncoderCount();
}

// In-place turn to turn_target_counts (encoder heading, counts of R - L since the trial start); |dL| = |dR| kept.
bool Controller_c::turnStep(Robot_c &robot, Phase next) {
  unsigned long now = robot.getMillis();
  float err = turn_target_counts - headingCounts(robot);
  float lead = radians(TURN_LEAD_DEG) * B_EFF_MM / MM_PER_COUNT;
  if (lead > lead_frac_now * turn_total_counts) lead = lead_frac_now * turn_total_counts;
  bool tout = now - phase_start >= TURN_TIMEOUT_MS;
  if (fabsf(err) <= lead || tout) {
    if (!command(robot, 0, 0, "TURN_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return false; }
    flashLog.printf("#TURN_STOP,%lu,%lu,target_deg=%.1f,err_deg=%.1f,%s\n", trial_num, now,
      degrees(turn_target_counts * MM_PER_COUNT / B_EFF_MM), degrees(err * MM_PER_COUNT / B_EFF_MM), tout ? "TIMEOUT" : "REACHED");
    if (tout) timed_out = true;
    phase = next; phase_start = now; robot.setLED(0, 0, 255, 35);
    return true;
  }
  int s = err > 0 ? 1 : -1;   // +1 = counter-clockwise (left wheel back, right wheel forward)
  long al = labs((long)robot.getLeftEncoderCount() - turn_l0), ar = labs((long)robot.getRightEncoderCount() - turn_r0);
  float ub = TURN_BAL_KP * (float)(ar - al);
  if (ub > TURN_BAL_MAX_PWM) ub = TURN_BAL_MAX_PWM;
  if (ub < -TURN_BAL_MAX_PWM) ub = -TURN_BAL_MAX_PWM;
  int u = (int)lroundf(ub);
  if (!robot.setMotorPWM(-s * (TURN_PWM + u), s * (TURN_PWM - u))) { fail(robot, "TURN_COMMAND_FAILED"); return false; }
  return true;
}

// Forward speed (mm/ms) over the last 5 samples of the current motion.
float Controller_c::speedNow(long pc, unsigned long t) {
  for (uint8_t i = 5; i > 0; --i) { pos_hist[i] = pos_hist[i - 1]; time_hist[i] = time_hist[i - 1]; }
  pos_hist[0] = pc; time_hist[0] = t; if (hist_n < 6) ++hist_n;
  uint8_t k = hist_n - 1;
  if (k == 0 || time_hist[0] <= time_hist[k]) return 0;
  return (float)(pos_hist[0] - pos_hist[k]) * MM_PER_COUNT / (float)(time_hist[0] - time_hist[k]);
}

// Rows in SETTLE phases and STOPPING: every 4th sample only (flash buffer); all other phases every sample.
bool Controller_c::logThisRow() {
  bool slow = phase == A_SETTLE || phase == A_SETTLE2 || phase == A_SETTLE3 || phase == SETTLE || phase == SETTLE2 ||
              phase == SETTLE3 || phase == SETTLE4 || phase == SETTLE5 || phase == STOPPING;
  return !slow || (sample_num % 4) == 0;
}

// After ALIGN: re-base the heading reference so that 0 = the aligned heading (box normal), then run MapPark2.
void Controller_c::startMapPark2(Robot_c &robot) {
  init_r += lroundf(align_counts);
  holdHeading(0);
  for (uint8_t i = 0; i < N_DETECT; ++i) above_count[i] = 0;
  side_found = false; hist_n = 0;
  flashLog.printf("#MAPPARK2_START,%lu,%lu,heading_vs_normal_deg=%.2f\n", trial_num, robot.getMillis(),
    degrees(headingCounts(robot) * MM_PER_COUNT / B_EFF_MM));
  if (!command(robot, DRIVE_PWM, DRIVE_PWM, "DRIVE")) { fail(robot, "DRIVE_COMMAND_FAILED"); return; }
  phase = DRIVING; phase_start = robot.getMillis(); robot.setLED(0, 255, 0, 35);
}
