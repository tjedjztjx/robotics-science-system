#include "Controller.h"

void Controller_c::printConfig(const char *tag) {
  if (TEST_MODE == MODE_STEP) {
    Serial.printf("#%s,%lu,StepResponse_v1,team=%s,mode=STEP,update_ms=%lu,u0=%d,u1=%d,t_initial_ms=%lu,t_final_ms=%lu,t_after_stop_ms=%lu,phases=INITIAL_HOLD|FINAL_HOLD|STOPPED\n",
      tag, trial_num, team, UPDATE_INTERVAL_MS, U0, U1, T_INITIAL_MS, T_FINAL_MS, T_AFTER_STOP_MS);
  } else {
    Serial.printf("#%s,%lu,StepResponse_v1,team=%s,mode=SWEEP,update_ms=%lu,rest_ms=%lu,run_ms=%lu,t_after_stop_ms=%lu,phases=REST|RUN|STOPPED,levels=",
      tag, trial_num, team, UPDATE_INTERVAL_MS, SWEEP_REST_MS, SWEEP_RUN_MS, T_AFTER_STOP_MS);
    for (uint8_t i = 0; i < N_LEVELS; ++i) Serial.printf(i ? "|%d" : "%d", SWEEP_LEVELS[i]);
    Serial.println();
  }
}

const char *Controller_c::phaseName() {
  switch (phase) {
    case INITIAL_HOLD: return "INITIAL_HOLD";
    case FINAL_HOLD: return "FINAL_HOLD";
    case REST: return "REST";
    case RUN: return "RUN";
    case STOPPED: return "STOPPED";
    default: return "OTHER";
  }
}

unsigned long Controller_c::plannedDurationMs() {
  if (TEST_MODE == MODE_STEP) return T_INITIAL_MS + T_FINAL_MS + T_AFTER_STOP_MS;
  return N_LEVELS * (SWEEP_REST_MS + SWEEP_RUN_MS) + T_AFTER_STOP_MS;
}

void Controller_c::begin(Robot_c &robot, const char *team_name) {
  team = team_name;
  Serial.println("trial_num,sample_num,timestamp_ms,phase,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count");
  printConfig("CONFIG");
  if (!command(robot, 0, "BOOT_STOP")) { fail(robot, "BOOT_STOP_NOT_ACKNOWLEDGED"); return; }
  Serial.println("#READY,wheels_clear_then_press_button_once");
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

// Both wheels always receive the same forward command.
bool Controller_c::command(Robot_c &robot, int pwm, const char *label) {
  unsigned long before = robot.getMillis();
  bool ok = robot.setMotorPWM(pwm, pwm);
  unsigned long after = robot.getMillis();
  if (ok) u_requested = pwm;
  // Command request/acknowledgement times are not physical actuation times.
  Serial.printf("#CMD,%lu,%s,%lu,%lu,%d,%d,%u\n", trial_num, label, before, after, pwm, pwm, ok ? 1U : 0U);
  return ok;
}

void Controller_c::fail(Robot_c &robot, const char *reason) {
  robot.setMotorPWM(0, 0);
  u_requested = 0;
  phase = FAULT;
  robot.setLED(255, 0, 0, 50);
  Serial.printf("#FAULT,%lu,%s\n", trial_num, reason);
  Serial.printf("#TRIAL_END,%lu,FAULT\n", trial_num);
}

void Controller_c::abortTrial(Robot_c &robot, const char *reason) {
  if (!command(robot, 0, "ABORT")) { fail(robot, "ABORT_COMMAND_FAILED"); return; }
  phase = FINISHED; robot.setLED(255, 80, 0, 35);
  Serial.printf("#ABORT,%lu,%s\n", trial_num, reason);
  Serial.printf("#TRIAL_END,%lu,ABORTED\n", trial_num);
}

// Command generation: phase transitions and motor commands only, no CSV rows.
// Returns false when the trial ended (or faulted) in this update.
bool Controller_c::advance(Robot_c &robot, unsigned long now) {
  unsigned long elapsed = now - phase_start;
  if (phase == INITIAL_HOLD && elapsed >= T_INITIAL_MS) {
    unsigned long t_step = robot.getMillis();
    if (!command(robot, U1, "STEP")) { fail(robot, "STEP_COMMAND_FAILED"); return false; }
    Serial.printf("#STEP_EVENT,%lu,%lu,%d,%d\n", trial_num, t_step, U0, U1);
    phase = FINAL_HOLD; phase_start = t_step;
  } else if (phase == FINAL_HOLD && elapsed >= T_FINAL_MS) {
    if (!command(robot, 0, "STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return false; }
    phase = STOPPED; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
  } else if (phase == REST && elapsed >= SWEEP_REST_MS) {
    unsigned long t_start = robot.getMillis();
    if (!command(robot, SWEEP_LEVELS[level_index], "RUN")) { fail(robot, "RUN_COMMAND_FAILED"); return false; }
    Serial.printf("#LEVEL,%lu,%u,%d,%lu\n", trial_num, level_index, SWEEP_LEVELS[level_index], t_start);
    phase = RUN; phase_start = t_start; robot.setLED(0, 255, 0, 35);
  } else if (phase == RUN && elapsed >= SWEEP_RUN_MS) {
    ++level_index;
    bool more = level_index < N_LEVELS;
    if (!command(robot, 0, more ? "REST" : "STOP")) { fail(robot, "REST_COMMAND_FAILED"); return false; }
    phase = more ? REST : STOPPED; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
  } else if (phase == STOPPED && elapsed >= T_AFTER_STOP_MS) {
    if (!command(robot, 0, "FINAL_STOP")) { fail(robot, "FINAL_STOP_COMMAND_FAILED"); return false; }
    phase = FINISHED; robot.setLED(0, 0, 0, 0);
    Serial.printf("#TRIAL_END,%lu,COMPLETE\n", trial_num);
    return false;
  }
  return true;
}

// Reporting: one CSV row per successful encoder snapshot.
void Controller_c::sample(Robot_c &robot) {
  unsigned long read_start = robot.getMillis();
  if (!robot.getEncoders()) { fail(robot, "ENCODER_READ_FAILED"); return; }
  unsigned long read_end = robot.getMillis();
  // Only successful reads become rows; timestamp approximates read completion.
  if (read_end - read_start > 2) Serial.printf("#SLOW_READ,%lu,%lu,%lu\n", trial_num, read_start, read_end);
  Serial.printf("%lu,%lu,%lu,%s,%d,%d,%ld,%ld\n", trial_num, sample_num++, read_end, phaseName(),
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount());
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {
  (void)server; // Logs Serial CSV, not Digital Twin telemetry.
  unsigned long now = robot.getMillis();
  if (!update_timer.isReady(now)) return;
  update_timer.resetTimer(now);
  if (phase == FAULT) { robot.setMotorPWM(0, 0); return; }
  bool pressed = buttonEdge(now);
  if (phase == WAITING || phase == FINISHED) {
    if (!pressed) {
      if (now - ready_ts >= 1000) { ready_ts = now; Serial.println("#READY,wheels_clear_then_press_button_once"); }
      return;
    }
    ++trial_num; sample_num = 0; level_index = 0;
    Serial.printf("#TRIAL_BEGIN,%lu,%lu\n", trial_num, now);
    // Repeat the configuration per trial: the boot-time line is often missed
    // when the capture program connects after the board has started.
    printConfig("TRIAL_CONFIG");
    if (TEST_MODE == MODE_STEP) {
      if (!command(robot, U0, "INITIAL")) { fail(robot, "INITIAL_COMMAND_FAILED"); return; }
      phase = INITIAL_HOLD; robot.setLED(0, 255, 0, 35);
    } else {
      if (!command(robot, 0, "REST")) { fail(robot, "REST_COMMAND_FAILED"); return; }
      phase = REST; robot.setLED(0, 0, 255, 35);
    }
    trial_start = phase_start = robot.getMillis();
  } else if (pressed) {
    abortTrial(robot, "BUTTON");
    return;
  } else if (now - trial_start > plannedDurationMs() + TIMEOUT_MARGIN_MS) {
    abortTrial(robot, "TIMEOUT");
    return;
  } else if (!advance(robot, robot.getMillis())) {
    return;
  }
  sample(robot);
}
