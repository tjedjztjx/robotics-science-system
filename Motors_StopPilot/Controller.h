#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"

// Wheels-clear pilot: 1 s rest, 3 s drive, 2 s recording after zero PWM.
// PWM 45 is from the preceding observed line-following test, not a speed.
class Controller_c {
 public:
  static const unsigned long UPDATE_INTERVAL_MS = 10;
  static const unsigned long BASELINE_MS = 1000;
  static const unsigned long DRIVE_MS = 3000;
  static const unsigned long AFTER_STOP_MS = 2000;
  static const int TEST_LEFT_PWM = 45;
  static const int TEST_RIGHT_PWM = 45;
  void begin(Robot_c &robot);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, BASELINE, DRIVING, AFTER_STOP, FINISHED, FAULT };
  Phase phase = WAITING;
  TaskTimer_c update_timer{UPDATE_INTERVAL_MS};
  unsigned long phase_start = 0, trial_num = 0, sample_num = 0;
  unsigned long ready_ts = 0, button_change_ts = 0;
  bool raw_pressed = false, stable_pressed = false;
  bool buttonEdge(unsigned long now);
  bool command(Robot_c &robot, int left, int right, const char *label);
  void fail(Robot_c &robot, const char *reason);
  void sample(Robot_c &robot);
};
#endif
