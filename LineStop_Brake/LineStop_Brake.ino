#include <Wire.h>

#include "RobotWifiAP.h"

/** @brief WiFi access-point and TCP server used for optional telemetry. */
RobotWifiAP_c server("kit116", "kit116", 80);

#include "Robot.h"
#include "RobotIMU.h"
#include "Controller.h"

// Team name agreed with Xue Yuhan. It selects the middleware configuration,
// so it must match exactly (case included) and must not change mid-dataset.
const char TEAM_NAME[] = "HutongRacers";

/** @brief Hardware-facing interface to the Pololu robot. */
Robot_c robot;
/** @brief Direct interface to the 3Pi+ accelerometer, gyro, and magnetometer. */
RobotIMU_c imu;
/** @brief Line-stop trial controller (or sensor calibration, see Controller.h). */
Controller_c controller;

bool team_ok = false;

/** @brief Initialises serial, WiFi, the team name, IMU, and the trial controller. */
void setup() {

  Serial.begin(115200);
  server.begin();

  team_ok = robot.initialise(TEAM_NAME);
  if (!team_ok) {
    // Without the team name the middleware is inactive: refuse to run trials.
    robot.setMotorPWM(0, 0);
    robot.setLED(255, 0, 0, 50);
    return;
  }
  controller.begin(robot, TEAM_NAME);

  // Robot_c starts the shared I2C bus before RobotIMU_c uses it. IMU readings
  // come directly from the sensor ICs and do not pass through the middleware.
  if (!imu.initialise() ) {
    Serial.println("Warning: LSM6DS33 IMU was not detected.");
    robot.setLED( 90, 50, 0, 100 ); // orange warning
  }

}


/** @brief Maintains telemetry transport and runs the controller repeatedly. */
void loop() {
  server.update();
  if (team_ok) {
    controller.update(robot, server);
  } else {
    static unsigned long last_fault_ts = 0;
    if (millis() - last_fault_ts >= 1000) {
      last_fault_ts = millis();
      robot.setMotorPWM(0, 0);
      Serial.printf("#FAULT,0,TEAMNAME_NOT_ACKNOWLEDGED,%s\n", TEAM_NAME);
    }
  }
}
