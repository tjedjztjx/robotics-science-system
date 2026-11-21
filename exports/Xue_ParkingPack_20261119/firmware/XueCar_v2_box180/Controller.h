#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "FlashLog.h"

// *** Xue car copy, 2026-11-17 (from J's LineStop_ParkClosedLoop_Untethered). Only changes: LINE_THRESHOLD
// *** = Xue's {1981, 1418, 2054}; T_TRIGGER_FROM_SEAM_MM = 207.0 (Xue's hand T on 11-12, i.e. the
// *** trigger is 12.0 mm past the tape's near edge). Team name "HutongRacers" unchanged.

// LineStop_ParkAfterLine (2026-11-12, copy of LineStop_Interleaved2, J's car): 1 s rest, drive at
// DRIVE_PWM until the front sensors confirm the entry line (or DRIVE_TIMEOUT_MS). At the line the
// encoder position is stored and the PWM drops to SLOW_PWM (phase SLOWING). When the wheels have
// travelled TARGET_PAST_LINE_MM - COAST_LEAD_MM past the line (mean of both encoders), zero PWM and
// 2 s recording while the robot coasts (STOPPING). Open-loop "stop early by the predicted coast".
// One button press per trial; a press during a trial aborts it with zero PWM.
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
  static const uint8_t N_SEQUENCE = 20;   // presses accepted before #REFUSED,SEQUENCE_DONE
  static const int DRIVE_PWM = 120;       // approach speed
  static const int SLOW_PWM = 60;         // after the line; must stay above the left deadband (~45)
  // Box geometry (2026-11-12, J): the existing tape is the box's entry edge. Distances along the
  // track from the paper seam, mm. Car centre at box centre <=> bumper front at
  // TAPE_NEAR + TAPE_WIDTH + BOX_INNER_LENGTH / 2 + CAR_LENGTH / 2.
  static constexpr float TAPE_NEAR_FROM_SEAM_MM = 195.0f;
  static constexpr float TAPE_WIDTH_MM = 25.0f;  // box tape, J 2026-11-13 (old single line was 23)
  static constexpr float BOX_INNER_LENGTH_MM = 180.0f;  // 2026-11-19 Xue v2 box180 copy; set in advance, do not edit
  static constexpr float CAR_LENGTH_MM = 95.0f;
  static constexpr float T_TRIGGER_FROM_SEAM_MM = 207.0f;  // hand T, XUE'S car, 2026-11-12 (195 mm tape edge -> trigger offset 12.0 mm)
  // Target: travel from the line trigger to rest (= 60.2 + BOX_INNER/2: 107.7 / 130.2 / 150.2 mm for 95 / 140 / 180).
  static constexpr float TARGET_PAST_LINE_MM = TAPE_NEAR_FROM_SEAM_MM + TAPE_WIDTH_MM +
      BOX_INNER_LENGTH_MM / 2.0f + CAR_LENGTH_MM / 2.0f - T_TRIGGER_FROM_SEAM_MM;
  // Coast after zero PWM at SLOW_PWM: 20261105_speed_sweep_pwm060 (J's car, 3 trials) mean coast from
  // the first STOPPING row 19.1 mm, plus ~13 ms command-to-row at ~650 counts/s (~2.4 mm) = 21.5 mm.
  // Refit from the first batch, then keep fixed for the test batch.
  // Xue v2 (2026-11-19): 21.5 + 9.9 mm = mean hand error a (+0.99 cm) of Xue's 14 cm closed-loop block
  // (11-17, session s004, 5 trials). Fitted on 14 cm only; 9.5 and 18 cm boxes are held-out checks.
  static constexpr float COAST_LEAD_MM = 31.4f;
  // Closed-loop heading hold (2026-11-17, Ning's closed-loop point): during DRIVING and SLOWING
  // each 10 ms tick sets left = base + u, right = base - u with
  // u = clamp(STEER_KP * ((R - R0) - (L - L0)), +-STEER_MAX_PWM), counts since DRIVE started.
  // Holding the encoder difference at zero holds the start heading (wheel slip aside).
  static constexpr float STEER_KP = 0.2f;   // PWM per count of left-right difference
  static const int STEER_MAX_PWM = 20;
  static const unsigned long SLOW_TIMEOUT_MS = 3000;  // safety: zero PWM if the target is not reached
  static constexpr float MM_PER_COUNT = 2.0f * 3.14159265f * 16.0f / 358.3f;  // OdometryModel_c defaults
  int drivePwm() const {
    return (trial_num >= 1 && trial_num <= N_SEQUENCE) ? DRIVE_PWM : 0;
  }
  static const uint8_t CONFIRM_SAMPLES = 2;
  // Detection channels DN2, DN3, DN4 (reading index 1..3). A reading >= its
  // threshold counts as black. TODO (fill tomorrow from Xue's calibration):
  // set each value between that channel's white and black readings. 0 means
  // "not set": trials are refused until all three are filled in.
  static const uint8_t N_DETECT = 3;
  static constexpr uint8_t DETECT_CHANNEL[N_DETECT] = {1, 2, 3};
  // 2026-11-17: XUE'S CAR thresholds (from LineStop_XueCar, 11-05).
  static constexpr uint16_t LINE_THRESHOLD[N_DETECT] = {1981, 1418, 2054};
  void begin(Robot_c &robot, const char *team_name);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, BASELINE, DRIVING, SLOWING, STOPPING, FINISHED, FAULT };
  long line_left = 0, line_right = 0;  // encoder counts at the confirming sample
  long drive_left = 0, drive_right = 0;  // encoder counts when DRIVE starts (heading reference)
  bool steer(Robot_c &robot, int base);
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
