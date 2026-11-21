// Reflectance edge profile: how DN2, DN3 and DN4 change as the robot is placed
// at known distances from the tape edge. The motors never run: PWM is set to 0
// at start-up and is never changed.
//
// Written with AI assistance for Xue Yuhan's individual experiment (2026-11-05).
// Xue must be able to explain every line before using it in her report.
//
// One button press records one position:
//   LED blue  = recording (RECORD_MS, do not touch the robot)
//   LED off   = finished, move the robot to the next position
//
// Serial output, 115200 baud:
//   #REC_BEGIN,record_num,timestamp_ms
//   record_num,sample_num,timestamp_ms,dn1,dn2,dn3,dn4,dn5
//   #REC_END,record_num,sample_count,failed_reads
#include <Wire.h>
#include "Robot.h"

const char TEAM_NAME[] = "HutongRacers";
const unsigned long RECORD_MS = 3000;     // length of one position's recording
const unsigned long SAMPLE_MS = 20;       // time between sensor reads
const unsigned long DEBOUNCE_MS = 40;
const int BUTTON_PIN = 3;                 // active low

Robot_c robot;
bool team_ok = false;
bool recording = false;
bool raw_pressed = false, stable_pressed = false;
unsigned long button_change_ts = 0, record_start = 0, last_sample = 0, last_ready = 0;
unsigned long record_num = 0, sample_num = 0, failed_reads = 0;

// Returns true once for each debounced press.
bool buttonPressed(unsigned long now) {
  bool pressed = digitalRead(BUTTON_PIN) == LOW;
  if (pressed != raw_pressed) { raw_pressed = pressed; button_change_ts = now; }
  if (now - button_change_ts >= DEBOUNCE_MS && stable_pressed != raw_pressed) {
    stable_pressed = raw_pressed;
    return stable_pressed;
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  team_ok = robot.initialise(TEAM_NAME);
  if (!team_ok) {
    robot.setLED(255, 0, 0, 50);   // red: middleware did not accept the team name
    return;
  }
  robot.setMotorPWM(0, 0);
  Serial.println("record_num,sample_num,timestamp_ms,dn1,dn2,dn3,dn4,dn5");
  Serial.printf("#CONFIG,Reflectance_EdgeProfile_v1,team=%s,record_ms=%lu,sample_ms=%lu\n",
                TEAM_NAME, RECORD_MS, SAMPLE_MS);
}

void loop() {
  unsigned long now = millis();
  if (!team_ok) {
    if (now - last_ready >= 1000) { last_ready = now; Serial.println("#FAULT,TEAMNAME_NOT_ACKNOWLEDGED"); }
    return;
  }
  bool pressed = buttonPressed(now);

  if (!recording) {
    if (pressed) {
      ++record_num;
      sample_num = 0;
      failed_reads = 0;
      recording = true;
      record_start = now;
      last_sample = now - SAMPLE_MS;
      robot.setLED(0, 0, 255, 35);
      Serial.printf("#REC_BEGIN,%lu,%lu\n", record_num, now);
    } else if (now - last_ready >= 1000) {
      last_ready = now;
      Serial.printf("#READY,%lu\n", record_num);
    }
    return;
  }

  if (now - record_start >= RECORD_MS) {
    recording = false;
    robot.setLED(0, 0, 0, 0);
    Serial.printf("#REC_END,%lu,%lu,%lu\n", record_num, sample_num, failed_reads);
    return;
  }
  if (now - last_sample >= SAMPLE_MS) {
    last_sample = now;
    if (robot.getSurfaceSensors()) {
      const uint16_t *dn = robot.surface.reading;
      Serial.printf("%lu,%lu,%lu,%u,%u,%u,%u,%u\n", record_num, sample_num, now,
                    dn[0], dn[1], dn[2], dn[3], dn[4]);
      ++sample_num;
    } else {
      ++failed_reads;
    }
  }
}
