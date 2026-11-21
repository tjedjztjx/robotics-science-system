#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"

// Wheels-clear motor tests (motors Exercises 03/04/07). One button press runs
// one trial; a press during a trial aborts it with zero PWM.
//
// MODE_STEP:  hold U0 for T_INITIAL_MS, step to U1 for T_FINAL_MS, then zero
//             PWM and keep logging T_AFTER_STOP_MS. Edit U0/U1 per batch
//             (80 -> 160 to fit, 160 -> 80 held out). Keep |PWM| <= 200.
// MODE_SWEEP: for each SWEEP_LEVELS entry, from rest: SWEEP_REST_MS at 0 then
//             SWEEP_RUN_MS at the level (deadband and saturation).
class Controller_c {
 public:
  static const int MODE_STEP = 0;
  static const int MODE_SWEEP = 1;
  static const int TEST_MODE = MODE_STEP;

  static const unsigned long UPDATE_INTERVAL_MS = 10;
  static const int U0 = 160;
  static const int U1 = 80;
  static const unsigned long T_INITIAL_MS = 2000;
  static const unsigned long T_FINAL_MS = 2000;
  static const unsigned long T_AFTER_STOP_MS = 1500;

  static const unsigned long SWEEP_REST_MS = 1000;
  static const unsigned long SWEEP_RUN_MS = 1500;
  static const uint8_t N_LEVELS = 20;
  static constexpr int SWEEP_LEVELS[N_LEVELS] = {0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60,
                                                 80, 100, 120, 140, 160, 180, 200};

  // Safety timeout: a trial longer than its planned duration plus this margin
  // is stopped with zero PWM and ends ABORTED (TIMEOUT).
  static const unsigned long TIMEOUT_MARGIN_MS = 2000;

  void begin(Robot_c &robot, const char *team_name);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, INITIAL_HOLD, FINAL_HOLD, REST, RUN, STOPPED, FINISHED, FAULT };
  Phase phase = WAITING;
  TaskTimer_c update_timer{UPDATE_INTERVAL_MS};
  const char *team = "";
  unsigned long phase_start = 0, trial_start = 0, trial_num = 0, sample_num = 0;
  unsigned long ready_ts = 0, button_change_ts = 0;
  bool raw_pressed = false, stable_pressed = false;
  uint8_t level_index = 0;
  int u_requested = 0;
  bool buttonEdge(unsigned long now);
  bool command(Robot_c &robot, int pwm, const char *label);
  void fail(Robot_c &robot, const char *reason);
  void abortTrial(Robot_c &robot, const char *reason);
  bool advance(Robot_c &robot, unsigned long now);
  void sample(Robot_c &robot);
  void printConfig(const char *tag);
  unsigned long plannedDurationMs();
  const char *phaseName();
};
#endif
