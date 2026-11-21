#include "Controller.h"

void Controller_c::printConfig(const char *tag) {
  flashLog.printf("#%s,%lu,LineStop_park_from_anywhere_v3_serialpose,mode=%s,start_pose=%d,b_eff_mm=%.1f,turn_pwm=%d,turn_lead_deg=%.1f,nav_pwm=%d,nav_lead_mm=%.1f,steer_kp=%.3f,steer_max_pwm=%d,team=%s,mode=%s,update_ms=%lu,baseline_ms=%lu,drive_timeout_ms=%lu,after_stop_ms=%lu,drive_pwm=%d,confirm_samples=%u,slow_pwm=%d,target_past_line_mm=%.1f,coast_lead_mm=%.1f,slow_timeout_ms=%lu",
    tag, trial_num, MODE == MODE_SPIN ? "SPIN" : "GOTO", START_POSE, B_EFF_MM, TURN_PWM, TURN_LEAD_DEG, NAV_PWM, NAV_LEAD_MM,
    STEER_KP, STEER_MAX_PWM, team, CALIBRATE_MODE ? "CALIBRATE" : "TRIAL", UPDATE_INTERVAL_MS, BASELINE_MS,
    DRIVE_TIMEOUT_MS, AFTER_STOP_MS, drivePwm(), CONFIRM_SAMPLES, SLOW_PWM, targetPastLine(),
    COAST_LEAD_MM, SLOW_TIMEOUT_MS);
  for (uint8_t i = 0; i < N_DETECT; ++i)
    flashLog.printf(",thr_dn%u=%u", DETECT_CHANNEL[i] + 1, LINE_THRESHOLD[i]);
  flashLog.println();
}

const char *Controller_c::phaseName() {
  switch (phase) {
    case BASELINE: return "BASELINE";
    case SPIN: return "SPIN";
    case TURNA: return "TURNA";
    case SETTLEA: return "SETTLEA";
    case NAV: return "NAV";
    case SETTLEB: return "SETTLEB";
    case TURNB: return "TURNB";
    case SETTLEC: return "SETTLEC";
    case DRIVING: return "DRIVING";
    case SLOWING: return "SLOWING";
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
  if (phase == FINISHED || phase == WAITING) return;
  Phase sampled = phase;
  if (!sample(robot)) return;
  if (sampled != BASELINE) odoUpdate(robot);
  now = robot.getMillis();
  if (sampled == BASELINE) {
    if (now - phase_start < BASELINE_MS) return;
    // Start pose and target box from /pose.txt: map x, y (cm), alpha (deg CCW from +y), box (cm).
    float pv[4] = {4.0f, 4.75f, 0.0f, 14.0f};
    bool have = flashLog.readPose(pv);
    float sx = -pv[0] * 10.0f, sy = pv[1] * 10.0f;
    start_th = radians(90.0f + pv[2]);
    start_sx = sx; start_sy = sy;
    int box_mm = (int)lroundf(pv[3] * 10.0f);
    float rot = 0;
    if (box_mm <= 110) { box_inner = 95;  box_cx = -651.2f; box_cy = 737.1f; rot = 30.7f; }
    else if (box_mm <= 160) { box_inner = 140; box_cx = -640.0f; box_cy = 156.0f; rot = 0.0f; }
    else { box_inner = 180; box_cx = -200.0f; box_cy = 438.0f; rot = 23.4f; }
    // Entry edge: the box side whose inward direction is closest to the start -> box-centre direction.
    float toward = degrees(atan2f(box_cy - sy, box_cx - sx)), best = 1e9f;
    for (int k = 0; k < 4; ++k) {
      float cand = rot + 90.0f * k;
      float diff = fabsf(degrees(atan2f(sinf(radians(cand - toward)), cosf(radians(cand - toward)))));
      if (diff < best) { best = diff; box_entry_deg = cand; }
    }
    flashLog.printf("#START_POSE,%lu,%s,x_cm=%.2f,y_cm=%.2f,alpha_deg=%.1f,box_inner_mm=%.0f,entry_deg=%.1f\n",
      trial_num, have ? "FROM_POSE_TXT" : "DEFAULT", pv[0], pv[1], pv[2], box_inner, box_entry_deg);
    odoReset(robot, sx, sy, start_th);
    logPose("START");
    turn_l0 = odo_l; turn_r0 = odo_r;
    if (MODE == MODE_SPIN) {
      turn_target = start_th + 2.0f * PI;
      phase = SPIN; phase_start = now; robot.setLED(0, 255, 255, 35);
    } else {
      // Pre-approach point: bumper START_BUMPER_BEFORE_TAPE_MM before the entry tape, centred.
      box_th = radians(box_entry_deg);
      float back = box_inner / 2.0f + TAPE_WIDTH_MM + START_BUMPER_BEFORE_TAPE_MM + CAR_LENGTH_MM / 2.0f;
      float px = box_cx - back * cosf(box_th), py = box_cy - back * sinf(box_th);
      pre_x = px; pre_y = py;
      nav_heading = atan2f(py - sy, px - sx);
      nav_dist = sqrtf((px - sx) * (px - sx) + (py - sy) * (py - sy));
      nav_heading = start_th + atan2f(sinf(nav_heading - start_th), cosf(nav_heading - start_th));
      turn_target = nav_heading;
      flashLog.printf("#PLAN,%lu,pre_x=%.1f,pre_y=%.1f,nav_heading_deg=%.1f,nav_dist_mm=%.1f,box_deg=%.1f\n",
        trial_num, px, py, degrees(nav_heading), nav_dist, box_entry_deg);
      phase = TURNA; phase_start = now; robot.setLED(0, 255, 255, 35);
    }
    return;
  }
  if (sampled == SPIN) {
    turnStep(robot, STOPPING);
    if (phase == STOPPING)
      flashLog.printf("#SPIN_STOP,%lu,%lu,enc_turn_deg=%.1f\n", trial_num, now, degrees(pose_th - start_th));
    return;
  }
  if (sampled == TURNA) { turnStep(robot, SETTLEA); return; }
  if (sampled == SETTLEA) {
    if (now - phase_start < SETTLE_MS) return;
    logPose("AFTER_TURNA");
    target_heading = nav_heading;
    if (!command(robot, NAV_PWM, NAV_PWM, "NAV")) { fail(robot, "NAV_COMMAND_FAILED"); return; }
    phase = NAV; phase_start = now; robot.setLED(255, 255, 255, 35);
    return;
  }
  if (sampled == NAV) {
    // Progress along the planned line from the planned start point.
    float sx = start_sx, sy = start_sy;
    float proj = (pose_x - sx) * cosf(nav_heading) + (pose_y - sy) * sinf(nav_heading);
    bool nav_timeout = now - phase_start >= NAV_TIMEOUT_MS;
    if (proj >= nav_dist - NAV_LEAD_MM || nav_timeout) {
      if (!command(robot, 0, 0, "NAV_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#NAV_STOP,%lu,%lu,proj_mm=%.1f,%s\n", trial_num, now, proj, nav_timeout ? "TIMEOUT" : "REACHED");
      phase = SETTLEB; phase_start = now; robot.setLED(0, 0, 255, 35);
    } else {
      float rem = sqrtf((pre_x - pose_x) * (pre_x - pose_x) + (pre_y - pose_y) * (pre_y - pose_y));
      if (rem > NAV_FREEZE_MM) {
        float want = atan2f(pre_y - pose_y, pre_x - pose_x);
        target_heading = pose_th + atan2f(sinf(want - pose_th), cosf(want - pose_th));
      }
      if (!steer(robot, NAV_PWM)) { return; }
    }
    return;
  }
  if (sampled == SETTLEB) {
    if (now - phase_start < SETTLE_MS) return;
    logPose("AFTER_NAV");
    turn_l0 = odo_l; turn_r0 = odo_r;
    turn_target = pose_th + atan2f(sinf(box_th - pose_th), cosf(box_th - pose_th));
    phase = TURNB; phase_start = now; robot.setLED(0, 255, 255, 35);
    return;
  }
  if (sampled == TURNB) { turnStep(robot, SETTLEC); return; }
  if (sampled == SETTLEC) {
    if (now - phase_start < SETTLE_MS) return;
    logPose("AFTER_TURNB");
    target_heading = pose_th + atan2f(sinf(box_th - pose_th), cosf(box_th - pose_th));
    for (uint8_t i = 0; i < N_DETECT; ++i) above_count[i] = 0;
    if (!command(robot, drivePwm(), drivePwm(), "DRIVE")) { fail(robot, "DRIVE_COMMAND_FAILED"); return; }
    phase = DRIVING; phase_start = robot.getMillis(); robot.setLED(0, 255, 0, 35);
    return;
  }
  if (sampled == DRIVING) {
    unsigned long ts = robot.getMillis();
    int hit = checkLine(robot.surface.reading, ts);
    if (hit >= 0) {
      line_left = (long)robot.getLeftEncoderCount(); line_right = (long)robot.getRightEncoderCount();
      if (!command(robot, SLOW_PWM, SLOW_PWM, "LINE_SLOW")) { fail(robot, "SLOW_COMMAND_FAILED"); return; }
      // Counts are from the row just printed, i.e. at the confirming sample.
      flashLog.printf("#LINE_DETECTED,%lu,%lu,DN%u,%ld,%ld,first_cross_sample=%lu,first_cross_ts=%lu,confirm_sample=%lu\n",
        trial_num, ts, DETECT_CHANNEL[hit] + 1,
        (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount(),
        first_cross_sample[hit], first_cross_ts[hit], sample_num - 1);
      // LED: yellow while slowing, blue while coasting.
      phase = SLOWING; phase_start = robot.getMillis(); robot.setLED(255, 255, 0, 35);
    } else if (ts - phase_start >= DRIVE_TIMEOUT_MS) {
      if (!command(robot, 0, 0, "TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#LINE_TIMEOUT,%lu,%lu,%ld,%ld\n", trial_num, ts,
        (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount());
      timed_out = true;
      phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(255, 80, 0, 35);
    } else { guideApproach(); if (!steer(robot, DRIVE_PWM)) { return; } }
  } else if (sampled == SLOWING) {
    // Counts from the row just printed.
    long dl = (long)robot.getLeftEncoderCount() - line_left;
    long dr = (long)robot.getRightEncoderCount() - line_right;
    float travelled_mm = 0.5f * (float)(dl + dr) * MM_PER_COUNT;
    bool reached = travelled_mm >= targetPastLine() - COAST_LEAD_MM;
    bool slow_timeout = robot.getMillis() - phase_start >= SLOW_TIMEOUT_MS;
    if (reached || slow_timeout) {
      if (!command(robot, 0, 0, reached ? "PARK_STOP" : "SLOW_TIMEOUT_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
      flashLog.printf("#PARK_STOP,%lu,%lu,%s,%ld,%ld,travelled_mm=%.1f\n", trial_num, robot.getMillis(),
        reached ? "REACHED" : "SLOW_TIMEOUT", dl, dr, travelled_mm);
      if (!reached) timed_out = true;
      phase = STOPPING; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
    } else {
      // after the tape: hold the box direction only, so the car ends square in the box
      target_heading = pose_th + atan2f(sinf(box_th - pose_th), cosf(box_th - pose_th));
      if (!steer(robot, SLOW_PWM)) { return; }
    }
  } else if (sampled == STOPPING && robot.getMillis() - phase_start >= AFTER_STOP_MS) {
    if (!command(robot, 0, 0, "FINAL_STOP")) { fail(robot, "FINAL_STOP_COMMAND_FAILED"); return; }
    phase = FINISHED; robot.setLED(0, 0, 0, 0);
    logPose("REST");
    flashLog.printf("#TRIAL_END,%lu,%s\n", trial_num, timed_out ? "TIMEOUT" : "COMPLETE");
  }
}

// Approach: steer back to the box centre line (cross-track from odometry, left of the line > 0).
void Controller_c::guideApproach() {
  float cross = -(pose_x - box_cx) * sinf(box_th) + (pose_y - box_cy) * cosf(box_th);
  float want = box_th - atan2f(cross, LOOKAHEAD_MM);
  target_heading = pose_th + atan2f(sinf(want - pose_th), cosf(want - pose_th));
}

void Controller_c::odoReset(Robot_c &robot, float x, float y, float th) {
  pose_x = x; pose_y = y; pose_th = th;
  odo_l = (long)robot.getLeftEncoderCount(); odo_r = (long)robot.getRightEncoderCount();
}

void Controller_c::odoUpdate(Robot_c &robot) {
  long l = (long)robot.getLeftEncoderCount(), r = (long)robot.getRightEncoderCount();
  float dl = (float)(l - odo_l) * MM_PER_COUNT, dr = (float)(r - odo_r) * MM_PER_COUNT;
  odo_l = l; odo_r = r;
  float dth = (dr - dl) / B_EFF_MM, ds = 0.5f * (dl + dr);
  pose_x += ds * cosf(pose_th + 0.5f * dth);
  pose_y += ds * sinf(pose_th + 0.5f * dth);
  pose_th += dth;
}

void Controller_c::logPose(const char *label) {
  flashLog.printf("#POSE,%lu,%s,%lu,%.1f,%.1f,%.2f\n", trial_num, label, (unsigned long)millis(),
    pose_x, pose_y, degrees(pose_th));
}

// In-place turn toward turn_target; |dL| and |dR| since the turn start are kept equal.
void Controller_c::turnStep(Robot_c &robot, Phase next) {
  unsigned long now = robot.getMillis();
  float err = turn_target - pose_th;
  if (turn_total == 0) turn_total = fabsf(err);
  float lead = radians(TURN_LEAD_DEG);
  if (lead > TURN_LEAD_FRAC * turn_total) lead = TURN_LEAD_FRAC * turn_total;
  if (fabsf(err) <= lead || now - phase_start >= TURN_TIMEOUT_MS) {
    if (!command(robot, 0, 0, "TURN_STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
    flashLog.printf("#TURN_STOP,%lu,%lu,err_deg=%.1f,%s\n", trial_num, now, degrees(err),
      now - phase_start >= TURN_TIMEOUT_MS ? "TIMEOUT" : "REACHED");
    phase = next; phase_start = now; turn_total = 0;
    if (next == STOPPING) robot.setLED(0, 0, 255, 35);
    return;
  }
  int s = err > 0 ? 1 : -1;   // +1 = counter-clockwise (left wheel back, right wheel forward)
  long al = labs(odo_l - turn_l0), ar = labs(odo_r - turn_r0);
  float ub = TURN_BAL_KP * (float)(ar - al);
  if (ub > TURN_BAL_MAX_PWM) ub = TURN_BAL_MAX_PWM;
  if (ub < -TURN_BAL_MAX_PWM) ub = -TURN_BAL_MAX_PWM;
  int u = (int)lroundf(ub);
  if (!robot.setMotorPWM(-s * (TURN_PWM + u), s * (TURN_PWM - u))) fail(robot, "TURN_COMMAND_FAILED");
}

// Heading hold: no #CMD line per tick (the requested PWM is in every CSV row).
bool Controller_c::steer(Robot_c &robot, int base) {
  // Heading hold on encoder odometry: u = HEADING_KP * (theta - target).
  float u = STEER_KP * B_EFF_MM / MM_PER_COUNT * (pose_th - target_heading);
  if (u > STEER_MAX_PWM) u = STEER_MAX_PWM;
  if (u < -STEER_MAX_PWM) u = -STEER_MAX_PWM;
  int ui = (int)lroundf(u);
  if (!robot.setMotorPWM(base + ui, base - ui)) { fail(robot, "STEER_COMMAND_FAILED"); return false; }
  return true;
}
