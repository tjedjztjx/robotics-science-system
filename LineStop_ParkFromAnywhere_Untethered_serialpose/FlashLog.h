#ifndef FLASHLOG_H
#define FLASHLOG_H
#include <Arduino.h>

// On-robot log (2026-11-17) so trials can run without the USB cable.
// Everything the controller prints still goes to Serial unchanged. In addition:
// - the boot lines (CSV header, #CONFIG, first #READY) are saved as /sNNN_t00.log;
// - each trial, from "#TRIAL_BEGIN" to "#TRIAL_END", is buffered in RAM and written to
//   /sNNN_tTT.log only after "#TRIAL_END" (robot already stopped), so flash writes never
//   disturb the 10 ms control loop.
// NNN is a boot (session) counter kept in /session.txt, so files are never overwritten.
// Files persist across power-off and are never erased automatically.
// Serial commands (115200): 'D' dump all files, 'L' list files with sizes.
// Erase: hold the button while switching on and keep holding for 5 s (LED white then green).
class FlashLog_c {
 public:
  static const size_t TRIAL_BUFFER_BYTES = 128 * 1024;  // first try; smaller fallbacks in begin()
  static const size_t MIN_FREE_BYTES = 200 * 1024;  // refuse new trials below this
  bool begin();
  void printf(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
  void println(const char *s);
  void println();
  void poll();              // handle 'D' / 'L' / 'P ...' from Serial; call from loop()
  // Serial "P x_cm y_cm alpha_deg box_cm" saves /pose.txt (start pose in map cm, alpha = degrees
  // counter-clockwise from +y seen from above, target box inner size). readPose() returns it.
  bool readPose(float out[4]);
  bool ok() const { return mounted; }
  bool hasRoom();           // false when the flash is nearly full
  bool eraseAll();          // explicit erase only
  unsigned long session() const { return session_id; }
 private:
  bool mounted = false, recording = false, boot_saved = false, truncated = false;
  unsigned long session_id = 0, trial_id = 0;
  char *buf = nullptr;
  size_t used = 0, buf_size = 0;
  void emit(const char *s);
  void append(const char *s, size_t n);
  void startChunk(unsigned long trial);
  void saveChunk();
  void dump(bool contents);
};

extern FlashLog_c flashLog;
#endif
