#include "FlashLog.h"
#include <FS.h>
#include <LittleFS.h>
#include <stdarg.h>

FlashLog_c flashLog;

bool FlashLog_c::begin() {
  // formatOnFail = true only formats a partition that has no file system yet.
  mounted = LittleFS.begin(true);
  if (!mounted) { Serial.println("#FLASH,MOUNT_FAILED"); return false; }
  File f = LittleFS.open("/session.txt", "r");
  if (f) { session_id = f.readString().toInt(); f.close(); }
  ++session_id;
  f = LittleFS.open("/session.txt", "w");
  if (f) { f.print(session_id); f.close(); }
  // Largest RAM buffer the heap allows (WiFi/I2C take some); a trial is about 40 KB.
  const size_t sizes[] = {TRIAL_BUFFER_BYTES, 96 * 1024, 72 * 1024, 56 * 1024};
  for (size_t s : sizes) { buf = (char *)malloc(s); if (buf) { buf_size = s; break; } }
  if (!buf) { Serial.println("#FLASH,NO_RAM_BUFFER"); mounted = false; return false; }
  Serial.printf("#FLASH,session=%lu,used=%u,total=%u,buffer=%u,largest_free_block=%u\n", session_id,
                (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes(), (unsigned)buf_size,
                (unsigned)ESP.getMaxAllocHeap());
  startChunk(0);  // boot lines -> /sNNN_t00.log
  return true;
}

bool FlashLog_c::hasRoom() {
  if (!mounted) return false;
  return LittleFS.totalBytes() - LittleFS.usedBytes() >= MIN_FREE_BYTES;
}

void FlashLog_c::startChunk(unsigned long trial) {
  trial_id = trial; used = 0; truncated = false; recording = true;
}

void FlashLog_c::append(const char *s, size_t n) {
  if (!recording || !buf) return;
  if (used + n > buf_size - 64) { truncated = true; return; }
  memcpy(buf + used, s, n); used += n;
}

void FlashLog_c::saveChunk() {
  recording = false;
  if (!mounted) return;
  if (truncated) {
    const char *t = "#FLASH,LOG_TRUNCATED\n";
    memcpy(buf + used, t, strlen(t)); used += strlen(t);
  }
  char name[32];
  snprintf(name, sizeof(name), "/s%03lu_t%02lu.log", session_id, trial_id);
  File f = LittleFS.open(name, "w");
  size_t written = f ? f.write((const uint8_t *)buf, used) : 0;
  if (f) f.close();
  Serial.printf("#FLASH_SAVED,%s,%u,%s\n", name, (unsigned)written, written == used ? "OK" : "WRITE_FAILED");
}

void FlashLog_c::emit(const char *s) {
  size_t n = strlen(s);
  Serial.print(s);
  if (!mounted) return;
  if (strncmp(s, "#TRIAL_BEGIN,", 13) == 0) {
    if (recording && !boot_saved) { saveChunk(); boot_saved = true; }
    startChunk(strtoul(s + 13, nullptr, 10));
    append(s, n);
    return;
  }
  append(s, n);
  if (strncmp(s, "#TRIAL_END,", 11) == 0) saveChunk();
  else if (!boot_saved && strncmp(s, "#READY", 6) == 0) { saveChunk(); boot_saved = true; }
}

void FlashLog_c::printf(const char *fmt, ...) {
  char tmp[384];
  va_list ap; va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  emit(tmp);
}

void FlashLog_c::println(const char *s) {
  char tmp[384];
  snprintf(tmp, sizeof(tmp), "%s\n", s);
  emit(tmp);
}

void FlashLog_c::println() { emit("\n"); }

void FlashLog_c::dump(bool contents) {
  if (!mounted) { Serial.println("#DUMP_ERROR,NOT_MOUNTED"); return; }
  Serial.printf("#DUMP_BEGIN,used=%u,total=%u\n", (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String name = f.name();
    if (!name.endsWith(".log")) { f.close(); continue; }
    Serial.printf("#FILE_BEGIN,%s,%u\n", name.c_str(), (unsigned)f.size());
    if (contents) {
      uint8_t chunk[256];
      while (f.available()) {
        size_t n = f.read(chunk, sizeof(chunk));
        Serial.write(chunk, n);
      }
      Serial.printf("#FILE_END,%s\n", name.c_str());
    }
    f.close();
  }
  Serial.println("#DUMP_END");
}

void FlashLog_c::poll() {
  while (Serial.available()) {
    int c = Serial.read();
    if (recording && boot_saved) continue;  // ignore commands during a trial
    if (c == 'D') dump(true);
    else if (c == 'L') dump(false);
    else if (c == 'P' && mounted) {
      String line = Serial.readStringUntil('\n');
      line.trim();
      float v[4];
      if (sscanf(line.c_str(), "%f %f %f %f", &v[0], &v[1], &v[2], &v[3]) == 4) {
        File f = LittleFS.open("/pose.txt", "w");
        if (f) { f.print(line); f.close(); }
        Serial.printf("#POSE_SAVED,x_cm=%.2f,y_cm=%.2f,alpha_deg=%.1f,box_cm=%.1f\n", v[0], v[1], v[2], v[3]);
      } else {
        Serial.println("#POSE_REJECTED,use: P x_cm y_cm alpha_deg box_cm");
      }
    }
  }
}

bool FlashLog_c::readPose(float out[4]) {
  if (!mounted) return false;
  File f = LittleFS.open("/pose.txt", "r");
  if (!f) return false;
  String line = f.readString(); f.close();
  return sscanf(line.c_str(), "%f %f %f %f", &out[0], &out[1], &out[2], &out[3]) == 4;
}

bool FlashLog_c::eraseAll() {
  if (!mounted) return false;
  File root = LittleFS.open("/");
  String names[256]; int n = 0;
  for (File f = root.openNextFile(); f && n < 256; f = root.openNextFile()) {
    String name = f.name();
    if (name.endsWith(".log")) names[n++] = name;
    f.close();
  }
  bool ok = true;
  for (int i = 0; i < n; ++i) ok &= LittleFS.remove("/" + names[i]);
  Serial.printf("#FLASH_ERASED,%d,%s\n", n, ok ? "OK" : "PARTIAL");
  return ok;
}
