/**
 * @brief Paired motor-response model for the simulated robot.
 * @details Structured as in Phase 2 Exercises 11 and 12 (Updating the Digital
 * Twin): applyModelSpeedForPWM(...) gives the settled (target) speed for the
 * stored PWM, and the response over time moves each wheel toward it. The
 * measured parameters are set in setup() (DigitalTwin_LineStop.pde); a motor
 * left unconfigured keeps the supplied linear, instantaneous response.
 */
class MotorsModel_c {
  // Deliberately simple starting assumption for student-led refinement.
  final float maximumWheelSpeedMmPerMs = 0.25;
  MotorModel_c left = new MotorModel_c();
  MotorModel_c right = new MotorModel_c();

  /** @brief Stores requested left and right PWM values after limiting them. */
  void setPWM(float leftPwm, float rightPwm) {
    left.setPWM(leftPwm);
    right.setPWM(rightPwm);
  }

  /** @brief Updates both wheel speeds for the next dtMs of model time. */
  void update(int dtMs) {
    left.update(maximumWheelSpeedMmPerMs, dtMs);
    right.update(maximumWheelSpeedMmPerMs, dtMs);
  }

  /** @brief Clears motor state before a new run. */
  void resetMotion() {
    left.resetMotion();
    right.resetMotion();
  }
}

/** @brief Response model for one motor. */
class MotorModel_c {
  float pwm = 0;
  /** @brief Mean wheel speed over the latest step, in mm/ms. RobotSimulation
   * multiplies it by the step, so wheel travel does not depend on step size. */
  float speedMmPerMs = 0;

  // Settled speed (Exercise 11). false keeps the supplied linear mapping.
  boolean useMeasuredResponse = false;
  float noMotionUpToPWM = 0;   // deadband boundary in PWM
  float gainCpsPerPWM = 0;     // moving-region slope, counts/s per PWM
  float interceptCps = 0;      // moving-region line at PWM 0, counts/s
  float saturationCps = 0;     // speed limit, counts/s
  // Optional measured speed table (added 2026-11-11). When speedTablePWM has
  // two or more entries, a PWM inside its range gets the speed linearly
  // interpolated between the two nearest measured points instead of the
  // straight line above. Outside the range the line above is used.
  float[] speedTablePWM = new float[0];   // ascending PWM values
  float[] speedTableCps = new float[0];   // measured settled speed, counts/s
  /** @brief Nominal 2 pi 16 mm / 358.3 counts (not measured on this robot). */
  float mmPerEncoderCount = TWO_PI * 16.0 / 358.3;

  // Response over time (Exercise 12, extended). After each PWM change the
  // wheel moves from its speed at that moment toward the new target. Stopping
  // (target 0) and other changes have separate parameters.
  final int INSTANT = 0, LAG = 1, DELAY_SLEW = 2;
  int responseModel = INSTANT;
  float stopTimeConstantMs = 0, changeTimeConstantMs = 0;  // LAG
  float stopDelayMs = 0, stopRateCps2 = 0;                 // DELAY_SLEW
  float changeDelayMs = 0, changeRateCps2 = 0;             // DELAY_SLEW

  /** @brief Speed when the last PWM change arrived, target and current
   * speed (counts/s), and model time since that change (ms). */
  float fromCps = 0, targetCps = 0, currentCps = 0;
  float msSinceChange = 0;

  /** @brief Limits and stores a requested PWM value in [-200, +200].
   * A changed value restarts the response from the wheel's current speed. */
  void setPWM(float value) {
    value = constrain(value, -200, 200);
    if (value == pwm) return;
    pwm = value;
    fromCps = currentCps;
    msSinceChange = 0;
  }

  /** @return The supplied linear mapping, in mm/ms. */
  float suppliedSpeedForPWM(float command, float maximumSpeed) {
    return map(command, -200, 200, -maximumSpeed, maximumSpeed);
  }

  /**
   * @return Deadband, straight line and saturation, in mm/ms. Forward PWM
   * only: no reverse sweep was measured, so a negative command (which is
   * <= noMotionUpToPWM) gives zero speed rather than a mirrored guess.
   */
  float linearSpeedForPWM(float command, float maximumSpeed) {
    if (command <= noMotionUpToPWM) {
      return 0;
    }
    float speedCps = constrain(gainCpsPerPWM * command + interceptCps, 0, saturationCps);
    return speedCps * mmPerEncoderCount / 1000.0;
  }

  /** @return Speed from the measured table, in mm/ms, or -1 when the
   * command is outside the table (or no table is set). */
  float tableSpeedForPWM(float command) {
    int n = speedTablePWM.length;
    if (n < 2 || command < speedTablePWM[0] || command > speedTablePWM[n - 1]) return -1;
    for (int i = 0; i < n - 1; i++) {
      if (command <= speedTablePWM[i + 1]) {
        float f = (command - speedTablePWM[i]) / (speedTablePWM[i + 1] - speedTablePWM[i]);
        float cps = speedTableCps[i] + f * (speedTableCps[i + 1] - speedTableCps[i]);
        return cps * mmPerEncoderCount / 1000.0;
      }
    }
    return -1;
  }

  /** @return Settled wheel speed for a PWM command, in mm/ms. */
  float applyModelSpeedForPWM(float command, float maximumSpeed) {
    if (!useMeasuredResponse) return suppliedSpeedForPWM(command, maximumSpeed);
    float fromTable = tableSpeedForPWM(command);
    if (fromTable >= 0) return fromTable;
    return linearSpeedForPWM(command, maximumSpeed);
  }

  /** @return Wheel speed (counts/s) t ms after the last PWM change. */
  float speedAfterChange(float t) {
    boolean stopping = targetCps == 0;
    if (responseModel == LAG) {
      float tau = stopping ? stopTimeConstantMs : changeTimeConstantMs;
      if (tau <= 0) return targetCps;
      return targetCps + (fromCps - targetCps) * exp(-t / tau);
    }
    if (responseModel == DELAY_SLEW) {
      float delayMs = stopping ? stopDelayMs : changeDelayMs;
      float rate = stopping ? stopRateCps2 : changeRateCps2;
      if (t <= delayMs) return fromCps;
      float change = rate * (t - delayMs) / 1000.0;
      if (abs(targetCps - fromCps) <= change) return targetCps;
      return fromCps + (targetCps > fromCps ? change : -change);
    }
    return targetCps;
  }

  /**
   * @brief Sets speedMmPerMs to the mean speed over the next dtMs.
   * @param maximumSpeed Supplied model's maximum wheel speed in mm/ms.
   * @param dtMs Physics step in ms.
   */
  void update(float maximumSpeed, int dtMs) {
    targetCps = applyModelSpeedForPWM(pwm, maximumSpeed) * 1000.0 / mmPerEncoderCount;
    float sumCps = 0;
    for (int i = 0; i < dtMs; i++) sumCps += speedAfterChange(msSinceChange + i + 0.5);
    msSinceChange += dtMs;
    currentCps = speedAfterChange(msSinceChange);
    speedMmPerMs = sumCps / dtMs * mmPerEncoderCount / 1000.0;
  }

  /** @brief Clears PWM and speed, e.g. when the robot is placed for a new run. */
  void resetMotion() {
    pwm = 0;
    speedMmPerMs = 0;
    fromCps = 0;
    targetCps = 0;
    currentCps = 0;
    msSinceChange = 0;
  }
}
