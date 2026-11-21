#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "FlashLog.h"

// LineStop_MapPark3b_Untethered (2026-11-21 ~16:35 UTC, J's car). Changes vs MapPark3, all from block C (s080/s082):
// - ALIGN by in-place turn removed (ALIGN_MAX_PASSES 0): block C showed small in-place turns coast ~20-25 deg after
//   zero PWM (residual +-14-21 deg after 3 passes in 10/10 runs). Instead the heading reference is re-based to the
//   measured edge angle and the closed-loop heading hold steers the car square during the approach (block C: heading
//   hold already brought +-15-19 deg to 0-1.3 deg by ALONG_DONE).
// - BACK_MM 80 -> 140: more room to steer square and reach steady speed before the entry tape.
// - Safety: A_DRIVE stops after A_MAX_MM 450 mm without an edge (block C run 4 drove off the table).
// - #ENTRY_ON also logs the heading error vs the edge normal (deg) at the moment the tape is confirmed.
//
// LineStop_MapPark3_Untethered (2026-11-21, J's car): ARBITRARY START = minimal mapping steps 1 + 2-4 in one trial.
// New ALIGN prefix, then exactly LineStop_MapPark2_Untethered (measure L, centre along, turn +90, centre sideways,
// turn back). Start: anywhere 15-35 cm in front of a box, pointing roughly at the middle of an entry edge,
// heading within +-30 deg of square (no measuring of the start pose).
// ALIGN: A_DRIVE at PWM 60 with heading hold; record wheel travel s_i at the FIRST black sample of each DN1..DN5
// (EDGE_THRESHOLD, single sample, as LineStop_EdgeAngle_Untethered 11-17: error <= 1.2 deg at 0/15/30 deg).
// Stop when all five have hit or EDGE_PAST_MM after the first hit. angle = atan2(s5 - s1, 66 mm)
// (> 0: DN1 = left side hit first = car turned clockwise of the edge normal -> turn counter-clockwise by angle).
// A_SETTLE -> A_BACK: reverse (heading hold) to BACK_MM before the mid hit point ((s1+s5)/2) -> A_SETTLE2 ->
// A_TURN in place to heading = angle (same turn code as MapPark2; lead capped at ALIGN_LEAD_FRAC x turn) ->
// A_SETTLE3: if |heading error| > ALIGN_TOL_DEG turn again (at most ALIGN_MAX_PASSES turns in total).
// Then the heading reference is RE-BASED to the aligned heading (= box normal) and the MapPark2 sequence starts
// (DRIVING ... TURN2). If not all of DN1/DN5 hit (angle > ~40 deg or missed the edge): #ALIGN_FAIL, stop.
// Flash: rows in SETTLE phases and STOPPING are written every 4th sample only (trial ~19 s would overflow 128 KB).
//
// LineStop_MapPark2_Untethered (2026-11-19 evening, for 11-21): minimal mapping step 4 = centre in BOTH directions.
// Steps 1-3 as LineStop_MapPark_Untethered (measure L, reverse to the along-track centre), except: the heading hold
// keeps the START heading throughout (references never reset), and the reverse lead is a constant REV_COAST_MM 22.0
// (11-19 s067-s069: reverse coast 20.5-23.3 mm, mean 22.0, nearly independent of speed), capped at 0.6 x distance.
// Then: SETTLE2 -> TURN1 in place to +90 deg (CCW, encoder heading, B_EFF 84.3, lead 26.1 deg as 11-17 goto) ->
// SETTLE3 -> SIDE_DRIVE at PWM 60 holding +90 deg until DN2-DN4 confirm the side tape (SIDE_ON) -> SETTLE4 ->
// SIDE_REV back to bumper = side inner edge - W/2 + 47.5, with W = the measured L (boxes are square) and the bumper
// past the edge at SIDE_ON = D_ON0 + LAG_MS x speed -> SETTLE5 -> TURN2 back to 0 deg -> STOPPING.
// No side tape within SIDE_TIMEOUT_MS: stop, skip the lateral step, turn back (logged).
//
// (Parent:) LineStop_MapPark_Untethered (2026-11-19 ~18:05 UTC): minimal mapping step 3 = measure, then park.
// Same as LineStop_BoxSize_Untethered up to FAR_ON (zero PWM there). Then SETTLE (SETTLE_MS at rest), then
// REVERSING at -DRIVE_PWM with the same heading hold, until the mean encoder position measured from ENTRY_OFF is
// <= target + lead, with target = L/2 + 47.5 - D_OFF_MM, L = inner_raw + K_MM, and lead = REV_COAST_MM scaled by
// (current reverse speed / forward speed in the box). Then zero PWM and 2 s logging (STOPPING).
// Constants fitted on the 11-19 box-size runs (s062-s064, J's car): K_MM -0.24 (14 cm box), D_OFF_MM 11.4
// (bumper past the inner near edge at ENTRY_OFF, 14 cm runs 1-4 with measured start), REV_COAST_MM 25.5
// (forward coast after zero PWM at PWM 60, all 15 runs; reverse assumed the same).
//
// (Parent:) LineStop_BoxSize_Untethered (2026-11-19, copy of LineStop_ParkClosedLoop_Untethered_v2, J's car):
// minimal mapping, step 2 = measure the box's inner length with the robot's own sensors.
// 1 s rest, drive straight at DRIVE_PWM (60, constant, heading hold as v2). ENTRY_ON = any of DN2-DN4
// black for CONFIRM_SAMPLES; ENTRY_OFF = all three white for CONFIRM_SAMPLES; FAR_ON = any black again
// for CONFIRM_SAMPLES -> zero PWM, 2 s logging. #BOX_SIZE line: inner_raw_mm = encoder (mean of wheels)
// FAR_ON - ENTRY_OFF; tape_raw_mm = ENTRY_OFF - ENTRY_ON. Both edges are detected at the same speed with
// the same confirmation, so the detection delay cancels to first order. Parking settings below unused.
//
// (Parent description:) LineStop_ParkAfterLine (2026-11-12, copy of LineStop_Interleaved2, J's car): 1 s rest, drive at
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
  static const int DRIVE_PWM = 60;        // BoxSize: constant speed through the box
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
  static constexpr uint16_t LINE_THRESHOLD[N_DETECT] = {1750, 1408, 1893};
  void begin(Robot_c &robot, const char *team_name);
  void update(Robot_c &robot, RobotWifiAP_c &server);
 private:
  enum Phase { WAITING, BASELINE, A_DRIVE, A_SETTLE, A_BACK, A_SETTLE2, A_TURN, A_SETTLE3, DRIVING, ON_ENTRY, INSIDE, SETTLE, REVERSING, SETTLE2, TURN1, SETTLE3, SIDE_DRIVE,
               SETTLE4, SIDE_REV, SETTLE5, TURN2, SLOWING, STOPPING, FINISHED, FAULT };
  static const unsigned long INSIDE_TIMEOUT_MS = 4000;
  static const unsigned long SETTLE_MS = 1000;
  static const unsigned long REVERSE_TIMEOUT_MS = 3000;
  static constexpr float K_MM = -0.24f, D_OFF_MM = 11.4f, REV_COAST_MM = 22.0f, BUMPER_FROM_CENTRE_MM = 47.5f;
  static constexpr float LEAD_FRAC = 0.6f;
  // Turning (11-17 spin calibration, LineStop_ParkFromAnywhere_Untethered_spin s031): B_EFF 84.3 mm, coast 26.1 deg.
  static constexpr float B_EFF_MM = 84.3f, TURN_LEAD_DEG = 26.1f;
  static const int TURN_PWM = 60;
  static constexpr float TURN_BAL_KP = 0.2f;
  static const int TURN_BAL_MAX_PWM = 15;
  static const unsigned long TURN_TIMEOUT_MS = 4000, SIDE_TIMEOUT_MS = 2500;
  // Bumper past a tape edge at the confirming sample (white -> black), from the 11-19 box-size runs (14 cm, measured
  // start): 14.5 mm at 0.20 mm/ms; split as 11.5 mm + 15 ms x speed (15 ms = mean delay of a 2-sample confirmation;
  // 11.5 close to the 11-12 hand T of 12.3 mm).
  static constexpr float D_ON0_MM = 11.5f, LAG_MS = 15.0f;
  long init_l = 0, init_r = 0, turn_l0 = 0, turn_r0 = 0, seg_l = 0, seg_r = 0;
  float turn_target_counts = 0, turn_total_counts = 0, side_target_mm = 0, side_on_mm = 0, rev_lead_mm = 0;
  bool side_found = false;
  // ALIGN (MapPark3)
  static constexpr uint16_t EDGE_THRESHOLD[5] = {1850, 1750, 1408, 1893, 1750};  // as LineStop_EdgeAngle (J's car)
  static constexpr float DN15_SPACING_MM = 66.0f, EDGE_PAST_MM = 55.0f, BACK_MM = 140.0f, A_MAX_MM = 450.0f;
  static constexpr float ALIGN_TOL_DEG = 3.0f, ALIGN_LEAD_FRAC = 0.5f;
  static const uint8_t ALIGN_MAX_PASSES = 0;  // 3b: no in-place align turn
  float edge_s[5] = {-1, -1, -1, -1, -1}, first_s = -1, align_deg = 0, align_counts = 0, back_target_mm = 0;
  uint8_t align_pass = 0;
  float lead_frac_now = 0.6f;
  bool logThisRow();
  void startMapPark2(Robot_c &robot);
  float headingCounts(Robot_c &robot) { return (float)(((long)robot.getRightEncoderCount() - init_r) - ((long)robot.getLeftEncoderCount() - init_l)); }
  float segPos(Robot_c &robot) { return 0.5f * (float)(((long)robot.getLeftEncoderCount() - seg_l) + ((long)robot.getRightEncoderCount() - seg_r)) * MM_PER_COUNT; }
  void holdHeading(float target_counts) { drive_left = init_l; drive_right = init_r + (long)lroundf(target_counts); }
  void startTurn(Robot_c &robot, float target_counts);
  bool turnStep(Robot_c &robot, Phase next);
  float speedNow(long pc, unsigned long t);
  float box_l_mm = 0, target_mm = 0, fwd_speed = 0;
  long pos_hist[6] = {0, 0, 0, 0, 0, 0};
  unsigned long time_hist[6] = {0, 0, 0, 0, 0, 0};
  uint8_t hist_n = 0;
  long entry_on_l = 0, entry_on_r = 0, entry_off_l = 0, entry_off_r = 0;
  uint8_t white_count = 0;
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
