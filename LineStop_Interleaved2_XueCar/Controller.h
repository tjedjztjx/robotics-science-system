#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"

// Line-stop trials on the floor, PWM interleaved by DRIVE_SEQUENCE: 1 s rest, drive straight until
// the front sensors see the line (or a DRIVE_TIMEOUT_MS safety stop), then
// zero PWM and 2 s recording while the robot coasts. One button press per
// trial; a press during a trial aborts it with zero PWM.
//
// CALIBRATE_MODE = true: motors stay off and DN1..DN5 are printed every
// 100 ms as "#CAL,..." lines (white paper / black tape readings).
class Controller_c {
 public:
  static const bool CALIBRATE_MODE = false;
  static const unsigned long UPDATE_INTERVAL_MS = 10;
  static const unsigned long CALIBRATE_PRINT_MS = 100;
  static const unsigned long BASELINE_MS = 1000;
  static const unsigned long DRIVE_TIMEOUT_MS = 4000;
  static const unsigned long AFTER_STOP_MS = 2000;
  // One PWM per button press, in this fixed order, so slow changes in the robot
  // are spread across all four speeds. Keep every value at or below 200.
  static const uint8_t N_SEQUENCE = 20;
  // 2026-11-11: copy of LineStop_Interleaved with 100 -> 110 and 140 -> 130
  // in the same order. 110 and 130 were never driven before; the twin's
  // predictions for them are locked in analysis/locked_predictions_v3.md.
  // 80 and 160 repeat the 11-05 conditions as same-session controls.
  static constexpr int DRIVE_SEQUENCE[N_SEQUENCE] = {
    80, 130, 110, 160,
    160, 110, 130, 80,
    110, 80, 160, 130,
    130, 160, 80, 110,
    110, 160, 80, 130};
  // PWM for the current trial; 0 before the first press and after the last trial.
  int drivePwm() const {
    return (trial_num >= 1 && trial_num <= N_SEQUENCE) ? DRIVE_SEQUENCE[trial_num - 1] : 0;
  }
  static const uint8_t CONFIRM_SAMPLES = 2;
  // Detection channels DN2, DN3, DN4 (reading index 1..3). A reading >= its
  // threshold counts as black. TODO (fill tomorrow from Xue's calibration):
  // set each value between that channel's white and black readings. 0 means
  // "not set": trials are refused until all three are filled in.
  static const uint8_t N_DETECT = 3;
  static constexpr uint8_t DETECT_CHANNEL[N_DETECT] = {1, 2, 3};
  // 2026-11-12: THIS COPY IS FOR XUE'S CAR (LineStop_Interleaved2_XueCar).
  // Only change from LineStop_Interleaved2: Xue's thresholds, taken from
  // LineStop_XueCar/Controller.h. The locked predictions in
  // LineStop_Interleaved2/analysis/locked_predictions_v3.md do NOT apply to
  // this car: exploratory run (repeat of her T, 80, 160 plus new 110/130).
  static constexpr uint16_t LINE_THRESHOLD[N_DETECT] = {1981, 1418, 2054};
  void begin(Robot_c &robot, const char *team_name);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, BASELINE, DRIVING, STOPPING, FINISHED, FAULT };
  Phase phase = WAITING;
  TaskTimer_c update_timer{UPDATE_INTERVAL_MS};
  const char *team = "";
  unsigned long phase_start = 0, trial_num = 0, sample_num = 0;
  unsigned long ready_ts = 0, button_change_ts = 0, cal_ts = 0;
  bool raw_pressed = false, stable_pressed = false, timed_out = false;
  // Consecutive above-threshold samples per channel, and where each run began.
  uint8_t above_count[N_DETECT] = {0, 0, 0};
  unsigned long first_cross_sample[N_DETECT] = {0, 0, 0};
  unsigned long first_cross_ts[N_DETECT] = {0, 0, 0};
  bool thresholdsSet();
  bool buttonEdge(unsigned long now);
  bool command(Robot_c &robot, int left, int right, const char *label);
  void fail(Robot_c &robot, const char *reason);
  bool sample(Robot_c &robot);
  int checkLine(const uint16_t *dn, unsigned long ts);
  void calibrate(Robot_c &robot, unsigned long now);
  void printConfig(const char *tag);
  const char *phaseName();
};
#endif
