#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "FlashLog.h"

// LineStop_ParkFromAnywhere (2026-11-17, from LineStop_ParkClosedLoop_Untethered_v2, J's car). Ning's
// supervision goal: start from an arbitrary pose and park in a box. MODE_SPIN: one +360 deg in-place turn
// per button press (calibrates the effective wheel separation B_EFF_MM and the turn lead). MODE_GOTO:
// from START pose, turn to face the pre-approach point (20 cm before the 14 cm box's entry tape, centred),
// drive there (heading hold on encoder odometry), turn to face the box, then the v2 line-triggered
// approach (heading held to the box direction). Field frame: X = -x_map, Y = y_map (mm), heading CCW from +X.
// Earlier header follows.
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
  static constexpr float BOX_INNER_LENGTH_MM = 140.0f;  // inner size: 95, 140 or 180 mm
  static constexpr float CAR_LENGTH_MM = 95.0f;
  static constexpr float T_TRIGGER_FROM_SEAM_MM = 207.3f;  // hand T, J's car, 2026-11-12
  // Target: travel from the line trigger to rest (= 60.2 + BOX_INNER/2: 107.7 / 130.2 / 150.2 mm for 95 / 140 / 180).
  static constexpr float TARGET_PAST_LINE_MM = TAPE_NEAR_FROM_SEAM_MM + TAPE_WIDTH_MM +
      BOX_INNER_LENGTH_MM / 2.0f + CAR_LENGTH_MM / 2.0f - T_TRIGGER_FROM_SEAM_MM;
  // Coast after zero PWM at SLOW_PWM: 20261105_speed_sweep_pwm060 (J's car, 3 trials) mean coast from
  // the first STOPPING row 19.1 mm, plus ~13 ms command-to-row at ~650 counts/s (~2.4 mm) = 21.5 mm.
  // Refit from the first batch, then keep fixed for the test batch.
  // v2 (2026-11-17): +13.5 mm = mean tape error a of the 14 cm closed-loop block (s011, J's car).
  // Fitted on 14 cm only; 9.5 and 18 cm boxes are held-out checks. Do not tune further on them.
  static constexpr float COAST_LEAD_MM = 35.0f;
  // Closed-loop heading hold (2026-11-17, Ning's closed-loop point): during DRIVING and SLOWING
  // each 10 ms tick sets left = base + u, right = base - u with
  // u = clamp(STEER_KP * ((R - R0) - (L - L0)), +-STEER_MAX_PWM), counts since DRIVE started.
  // Holding the encoder difference at zero holds the start heading (wheel slip aside).
  static constexpr float STEER_KP = 0.2f;   // PWM per count of left-right difference
  static const int STEER_MAX_PWM = 20;
  static const unsigned long SLOW_TIMEOUT_MS = 3000;
  // ---- ParkFromAnywhere ----
  static const int MODE_SPIN = 0, MODE_GOTO = 1;
  static const int MODE = MODE_GOTO;            // set per build (folder name says which)
  static const int START_POSE = 1;              // 1 or 2 (see START_* below)
  // Start poses (field frame, mm / deg). Pose 1: map (4, 4.75) cm, heading +y.
  // Pose 2: map (70, 45) cm, heading +x_map (towards the left edge in J's photo).
  static constexpr float START1_X = -40.0f, START1_Y = 47.5f, START1_DEG = 90.0f;
  static constexpr float START2_X = -700.0f, START2_Y = 450.0f, START2_DEG = 180.0f;
  // Target box: 14 cm box, centre map (64, 15.6) cm, axis-aligned; entered from its +X side moving -X.
  static constexpr float BOX_CX = -640.0f, BOX_CY = 156.0f, BOX_ENTRY_DEG = 180.0f;
  static constexpr float START_BUMPER_BEFORE_TAPE_MM = 200.0f;
  // Spin calibration 2026-11-17 (LineStop_ParkFromAnywhere_Untethered_spin/measurements/20261117_jcar_spin,
  // s031 trials 2-6, spin_calibration.csv): encoder turn with B 90 = 366.9..370.6 deg, hand-measured
  // turn 393.3..394.7 deg -> B_eff 84.34 mm (SD 0.26); coast after the stop 24.5 deg (B 90) = 26.1 deg.
  static constexpr float B_EFF_MM = 84.3f;      // effective wheel separation (spin calibration)
  static const int TURN_PWM = 60;               // above both breakaways (45 / 40)
  static constexpr float TURN_LEAD_DEG = 26.1f; // coast after a full-speed turn (spin calibration)
  // Short turns never reach full turning speed, so the lead is capped at TURN_LEAD_FRAC of the turn.
  static constexpr float TURN_LEAD_FRAC = 0.6f;
  static constexpr float TURN_BAL_KP = 0.2f;    // PWM per count of |dR| - |dL| during a turn
  static const int TURN_BAL_MAX_PWM = 15;
  static const int NAV_PWM = 80;
  static constexpr float NAV_LEAD_MM = 40.0f;   // floor coast at PWM 80 ~37 mm (11-12)
  static const unsigned long SETTLE_MS = 500;
  // Guidance (v2 of this sketch, 2026-11-17): NAV steers toward the pre-approach point (target heading
  // recomputed every tick, frozen in the last NAV_FREEZE_MM); the approach steers back to the box
  // centre line: target = box direction - atan2(cross-track offset, LOOKAHEAD_MM), offset from odometry;
  // after the tape (SLOWING) the box direction only.
  static constexpr float NAV_FREEZE_MM = 60.0f;
  static constexpr float LOOKAHEAD_MM = 150.0f;
  static const unsigned long TURN_TIMEOUT_MS = 6000, NAV_TIMEOUT_MS = 6000;
  // Heading hold: u = HEADING_KP * (theta - target) PWM, clamp STEER_MAX_PWM; equals the v2 rule
  // u = STEER_KP * count difference when B_EFF_MM = 90 (64 PWM/rad).
  // HEADING_KP = STEER_KP * B_EFF_MM / MM_PER_COUNT, computed in steer().  // safety: zero PWM if the target is not reached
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
  static constexpr uint16_t LINE_THRESHOLD[N_DETECT] = {1750, 1408, 1893};
  void begin(Robot_c &robot, const char *team_name);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, BASELINE, SPIN, TURNA, SETTLEA, NAV, SETTLEB, TURNB, SETTLEC,
               DRIVING, SLOWING, STOPPING, FINISHED, FAULT };
  // Encoder odometry (field frame).
  float pose_x = 0, pose_y = 0, pose_th = 0;
  long odo_l = 0, odo_r = 0;
  float turn_total = 0;
  // serialpose build: start pose and box come from /pose.txt (FlashLog readPose), map cm.
  float box_inner = 140, box_cx = -640, box_cy = 156, box_entry_deg = 180, pose_alpha = 0;
  float start_sx = -40, start_sy = 47.5;
  float targetPastLine() const {
    return TAPE_NEAR_FROM_SEAM_MM + TAPE_WIDTH_MM + box_inner / 2.0f + CAR_LENGTH_MM / 2.0f - T_TRIGGER_FROM_SEAM_MM;
  }
  float turn_target = 0, nav_heading = 0, nav_dist = 0, box_th = 0, start_th = 0;
  long turn_l0 = 0, turn_r0 = 0;
  float target_heading = 0;
  float pre_x = 0, pre_y = 0;
  void guideApproach();
  void odoReset(Robot_c &robot, float x, float y, float th);
  void odoUpdate(Robot_c &robot);
  void logPose(const char *label);
  void turnStep(Robot_c &robot, Phase next);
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
