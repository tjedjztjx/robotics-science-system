#include "Controller.h"

void Controller_c::printConfig(const char *tag) {
  Serial.printf("#%s,%lu,StopTrials_v1,team=%s,update_ms=%lu,baseline_ms=%lu,drive_ms=%lu,after_stop_ms=%lu,left_pwm=%d,right_pwm=%d\n", tag, trial_num, team, UPDATE_INTERVAL_MS, BASELINE_MS, DRIVE_MS, AFTER_STOP_MS, TEST_LEFT_PWM, TEST_RIGHT_PWM);
}

void Controller_c::begin(Robot_c &robot, const char *team_name) {
  team = team_name;
  Serial.println("trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count");
  printConfig("CONFIG");
  if (!command(robot, 0, 0, "BOOT_STOP")) { fail(robot, "BOOT_STOP_NOT_ACKNOWLEDGED"); return; }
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

bool Controller_c::command(Robot_c &robot, int left, int right, const char *label) {
  unsigned long before = robot.getMillis();
  bool ok = robot.setMotorPWM(left, right);
  unsigned long after = robot.getMillis();
  // Command request/acknowledgement times are not physical actuation times.
  Serial.printf("#CMD,%lu,%s,%lu,%lu,%d,%d,%u\n", trial_num, label, before, after, left, right, ok ? 1U : 0U);
  return ok;
}

void Controller_c::fail(Robot_c &robot, const char *reason) {
  robot.setMotorPWM(0, 0);
  phase = FAULT;
  robot.setLED(255, 0, 0, 50);
  Serial.printf("#FAULT,%lu,%s\n", trial_num, reason);
  Serial.printf("#TRIAL_END,%lu,FAULT\n", trial_num);
}

void Controller_c::sample(Robot_c &robot) {
  unsigned long read_start = robot.getMillis();
  if (!robot.getEncoders()) { fail(robot, "ENCODER_READ_FAILED"); return; }
  unsigned long read_end = robot.getMillis();
  // Only successful reads become rows; timestamp approximates read completion.
  if (read_end - read_start > 2) Serial.printf("#SLOW_READ,%lu,%lu,%lu\n", trial_num, read_start, read_end);
  Serial.printf("%lu,%lu,%lu,%d,%d,%ld,%ld\n", trial_num, sample_num++, read_end,
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount());
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {
  (void)server; // First experiment logs Serial CSV, not Digital Twin telemetry.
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
    ++trial_num; sample_num = 0;
    Serial.printf("#TRIAL_BEGIN,%lu,%lu\n", trial_num, now);
    // Repeat the configuration per trial: the boot-time line is often missed
    // when the capture program connects after the board has started.
    printConfig("TRIAL_CONFIG");
    if (!command(robot, 0, 0, "BASELINE")) { fail(robot, "BASELINE_COMMAND_FAILED"); return; }
    phase = BASELINE; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
  } else if (pressed) {
    if (!command(robot, 0, 0, "BUTTON_ABORT")) { fail(robot, "ABORT_COMMAND_FAILED"); return; }
    phase = FINISHED; robot.setLED(255, 80, 0, 35);
    Serial.printf("#TRIAL_END,%lu,ABORTED\n", trial_num);
    return;
  }
  now = robot.getMillis();
  if (phase == BASELINE && now - phase_start >= BASELINE_MS) {
    if (!command(robot, TEST_LEFT_PWM, TEST_RIGHT_PWM, "DRIVE")) { fail(robot, "DRIVE_COMMAND_FAILED"); return; }
    phase = DRIVING; phase_start = robot.getMillis(); robot.setLED(0, 255, 0, 35);
  } else if (phase == DRIVING && now - phase_start >= DRIVE_MS) {
    if (!command(robot, 0, 0, "STOP")) { fail(robot, "STOP_COMMAND_FAILED"); return; }
    phase = AFTER_STOP; phase_start = robot.getMillis(); robot.setLED(0, 0, 255, 35);
  }
  if (phase == BASELINE || phase == DRIVING || phase == AFTER_STOP) sample(robot);
  if (phase == AFTER_STOP && robot.getMillis() - phase_start >= AFTER_STOP_MS) {
    if (!command(robot, 0, 0, "FINAL_STOP")) { fail(robot, "FINAL_STOP_COMMAND_FAILED"); return; }
    phase = FINISHED; robot.setLED(0, 0, 0, 0);
    Serial.printf("#TRIAL_END,%lu,COMPLETE\n", trial_num);
  }
}

