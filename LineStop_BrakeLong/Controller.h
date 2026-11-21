#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"

// LineStop_BrakeLong, from LineStop_Brake (2026-11-12, copy of LineStop_Interleaved2): fixed DRIVE_PWM, 1 s rest, drive
// straight until the front sensors see the line (or a DRIVE_TIMEOUT_MS safety stop). On the line:
// BRAKE_PWM on both wheels for this trial's BRAKE_MS (phase BRAKING), then zero PWM and 2 s
// recording while the robot coasts (STOPPING). BRAKE_MS = 0 behaves exactly like Interleaved2. One button press per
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
  static const int DRIVE_PWM = 120;   // same for every trial
  static const int BRAKE_PWM = -120;  // both wheels, reverse
  static const unsigned long MAX_BRAKE_MS = 250;  // safety cap, enforced in brakeMs()
  // LineStop_BrakeLong (2026-11-12, copy of LineStop_Brake): the 30-90 ms pulses gave almost no
  // extra deceleration, so this mini test uses longer pulses to find when reverse PWM takes effect.
  // One BRAKE_MS per button press, fixed order, 3 each.
  static const uint8_t N_SEQUENCE = 9;
  static constexpr unsigned long BRAKE_SEQUENCE[N_SEQUENCE] = {
    0, 150, 250,
    250, 0, 150,
    150, 250, 0};
  // PWM for the current trial; 0 before the first press and after the last trial.
  int drivePwm() const {
    return (trial_num >= 1 && trial_num <= N_SEQUENCE) ? DRIVE_PWM : 0;
  }
  unsigned long brakeMs() const {
    if (trial_num < 1 || trial_num > N_SEQUENCE) return 0;
    unsigned long b = BRAKE_SEQUENCE[trial_num - 1];
    return b > MAX_BRAKE_MS ? MAX_BRAKE_MS : b;
  }
  static const uint8_t CONFIRM_SAMPLES = 2;
  // Detection channels DN2, DN3, DN4 (reading index 1..3). A reading >= its
  // threshold counts as black. TODO (fill tomorrow from Xue's calibration):
  // set each value between that channel's white and black readings. 0 means
  // "not set": trials are refused until all three are filled in.
  static const uint8_t N_DETECT = 3;
  static constexpr uint8_t DETECT_CHANNEL[N_DETECT] = {1, 2, 3};
  static constexpr uint16_t LINE_THRESHOLD[N_DETECT] = {1750, 1408, 1893};
  void begin(Robot_c &robot, const char *team_name);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, BASELINE, DRIVING, BRAKING, STOPPING, FINISHED, FAULT };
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
