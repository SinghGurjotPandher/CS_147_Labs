#pragma once
#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <time.h>
#include <stdarg.h>
#include <vector>

// -----------------------------------------------------------------------------
// Power-loss-tolerant CSV logging to the ESP32's internal flash (LittleFS).
//
//   /sBBBBB_PP.csv  periodic samples for boot BBBBB, part PP (rotates at 64 KB)
//   /eBBBBB.csv     discrete events for boot BBBBB
//
// Every row is committed (file closed) before the next one, so a power cut loses
// at most the row being written. Existing logs are never overwritten or deleted
// except by the explicit "LOG CLEAR YES" command.
// -----------------------------------------------------------------------------

namespace CoolerLog {

constexpr size_t   SAMPLE_FILE_MAX_BYTES = 64 * 1024;
constexpr size_t   RESERVE_BYTES         = 48 * 1024;  // stop logging samples below this
constexpr size_t   EVENT_RESERVE_BYTES   = 12 * 1024;  // events may use part of the reserve
constexpr uint8_t  SPACE_CHECK_EVERY     = 16;
constexpr time_t   MIN_VALID_EPOCH       = 1700000000;
constexpr const char* NVS_NS = "cooler-log";

constexpr const char* SAMPLE_HEADER =
    "boot,uptime_s,epoch,temp_c,press_hpa,lid_open,lid_angle_deg,accel_g,alert,"
    "temp_low_c,temp_high_c,wifi,rssi,mqtt,pub_ok,pub_fail,reconnects,"
    "free_heap,min_heap,bmp_err,mpu_err\n";
constexpr const char* EVENT_HEADER = "boot,uptime_s,epoch,event,temp_c,lid_angle_deg,detail\n";

struct Sample {
  float temp_c, press_hpa;
  bool lid_open;
  float lid_angle_deg, accel_g;
  const char* alert;
  float temp_low_c, temp_high_c;
  bool wifi;
  int rssi;
  bool mqtt;
  uint32_t pub_ok, pub_fail, reconnects, bmp_err, mpu_err;
};

inline bool     g_ready = false;
inline bool     g_full = false;
inline uint32_t g_boot = 0;
inline uint8_t  g_part = 0;
inline uint8_t  g_sinceSpaceCheck = SPACE_CHECK_EVERY;
inline uint32_t g_samples = 0, g_events = 0, g_writeErrors = 0;

inline uint32_t uptimeS() { return (uint32_t)(esp_timer_get_time() / 1000000ULL); }

inline uint32_t epochNow() {
  time_t t = time(nullptr);
  return t >= MIN_VALID_EPOCH ? (uint32_t)t : 0;
}

inline const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external_pin";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "interrupt_watchdog";
    case ESP_RST_TASK_WDT:  return "task_watchdog";
    case ESP_RST_WDT:       return "other_watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

inline uint8_t usedPercent() {
  if (!g_ready || LittleFS.totalBytes() == 0) return 0;
  return (uint8_t)((uint64_t)LittleFS.usedBytes() * 100 / LittleFS.totalBytes());
}

inline size_t freeBytes() {
  size_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  return used >= total ? 0 : total - used;
}

inline bool appendRow(const char* path, const char* header, const char* row) {
  File f = LittleFS.open(path, FILE_APPEND);
  if (!f) { g_writeErrors++; return false; }
  bool ok = true;
  if (f.size() == 0) ok = f.print(header) == strlen(header);
  ok = ok && f.print(row) == strlen(row);
  f.close();
  if (!ok) g_writeErrors++;
  return ok;
}

inline void fmtFloat(char* out, size_t n, float v, uint8_t decimals) {
  if (isnan(v) || isinf(v)) out[0] = '\0';
  else snprintf(out, n, "%.*f", decimals, v);
}

__attribute__((format(printf, 4, 5)))
inline void event(const char* type, float tempC, float angleDeg, const char* fmt, ...) {
  if (!g_ready) return;
  if (freeBytes() < EVENT_RESERVE_BYTES) { g_full = true; return; }

  char detail[120];
  va_list args;
  va_start(args, fmt);
  vsnprintf(detail, sizeof detail, fmt, args);
  va_end(args);
  for (char* p = detail; *p; ++p) {
    if (*p == ',' || *p == '\n' || *p == '\r') *p = ';';  // keep the CSV unambiguous
  }

  char t[12], a[12], row[220], path[20];
  fmtFloat(t, sizeof t, tempC, 2);
  fmtFloat(a, sizeof a, angleDeg, 1);
  snprintf(row, sizeof row, "%lu,%lu,%lu,%s,%s,%s,%s\n", (unsigned long)g_boot,
           (unsigned long)uptimeS(), (unsigned long)epochNow(), type, t, a, detail);
  snprintf(path, sizeof path, "/e%05lu.csv", (unsigned long)g_boot);
  if (appendRow(path, EVENT_HEADER, row)) g_events++;
}

inline void sample(const Sample& s) {
  if (!g_ready || g_full) return;
  if (++g_sinceSpaceCheck >= SPACE_CHECK_EVERY) {
    g_sinceSpaceCheck = 0;
    if (freeBytes() < RESERVE_BYTES) {
      event("LOG_FULL", s.temp_c, s.lid_angle_deg, "samples_written=%lu", (unsigned long)g_samples);
      g_full = true;
      return;
    }
  }

  char t[12], p[12], ang[12], acc[12], lo[12], hi[12], row[240], path[24];
  fmtFloat(t, sizeof t, s.temp_c, 2);
  fmtFloat(p, sizeof p, s.press_hpa, 2);
  fmtFloat(ang, sizeof ang, s.lid_angle_deg, 1);
  fmtFloat(acc, sizeof acc, s.accel_g, 3);
  fmtFloat(lo, sizeof lo, s.temp_low_c, 1);
  fmtFloat(hi, sizeof hi, s.temp_high_c, 1);
  char rssi[8] = "";
  if (s.wifi) snprintf(rssi, sizeof rssi, "%d", s.rssi);

  snprintf(row, sizeof row, "%lu,%lu,%lu,%s,%s,%d,%s,%s,%s,%s,%s,%d,%s,%d,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
           (unsigned long)g_boot, (unsigned long)uptimeS(), (unsigned long)epochNow(), t, p,
           s.lid_open ? 1 : 0, ang, acc, s.alert, lo, hi, s.wifi ? 1 : 0, rssi, s.mqtt ? 1 : 0,
           (unsigned long)s.pub_ok, (unsigned long)s.pub_fail, (unsigned long)s.reconnects,
           (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
           (unsigned long)s.bmp_err, (unsigned long)s.mpu_err);

  snprintf(path, sizeof path, "/s%05lu_%02u.csv", (unsigned long)g_boot, g_part);
  if (!appendRow(path, SAMPLE_HEADER, row)) return;
  g_samples++;

  File f = LittleFS.open(path, FILE_READ);
  if (f) {
    if (f.size() >= SAMPLE_FILE_MAX_BYTES && g_part < 99) g_part++;
    f.close();
  }
}

// Mounts the log filesystem. It is formatted only the very first time; if a
// previously used filesystem fails to mount it is left intact for recovery.
inline bool begin() {
  Preferences p;
  p.begin(NVS_NS, false);
  bool formattedBefore = p.getBool("fmt", false);
  g_ready = LittleFS.begin(false);
  if (!g_ready && !formattedBefore) {
    Serial.println("LOG: first use, formatting log storage...");
    g_ready = LittleFS.begin(true);
  }
  if (g_ready) {
    if (!formattedBefore) p.putBool("fmt", true);
    g_boot = p.getUInt("boot", 0) + 1;
    p.putUInt("boot", g_boot);
    Serial.printf("LOG: ready, boot #%lu, %u%% of storage used\n", (unsigned long)g_boot, usedPercent());
  } else {
    Serial.println("LOG: ERROR, storage failed to mount. Existing data was NOT erased.");
  }
  p.end();
  return g_ready;
}

inline std::vector<String> fileNames() {
  std::vector<String> names;
  File root = LittleFS.open("/");
  if (!root) return names;
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String n = f.name();
    if (!n.startsWith("/")) n = "/" + n;
    names.push_back(n);
    f.close();
  }
  root.close();
  return names;
}

inline void printStatus() {
  if (!g_ready) { Serial.println("LOG: not available"); return; }
  Serial.printf("LOG: boot #%lu, %u files, %u / %u KB used (%u%%)%s\n", (unsigned long)g_boot,
                (unsigned)fileNames().size(), (unsigned)(LittleFS.usedBytes() / 1024),
                (unsigned)(LittleFS.totalBytes() / 1024), usedPercent(), g_full ? " FULL" : "");
  Serial.printf("LOG: this boot wrote %lu samples, %lu events, %lu write errors\n",
                (unsigned long)g_samples, (unsigned long)g_events, (unsigned long)g_writeErrors);
}

inline void printList() {
  for (const String& n : fileNames()) {
    File f = LittleFS.open(n, FILE_READ);
    if (!f) continue;
    Serial.printf("%s %u\n", n.c_str(), (unsigned)f.size());
    f.close();
  }
}

inline uint32_t crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1)));
  }
  return ~crc;
}

// Framed transfer read by tools/pull_logs.py; each file carries a CRC-32.
inline void dumpAll() {
  if (!g_ready) { Serial.println("@@DUMP_ERROR not_ready"); return; }
  std::vector<String> names = fileNames();
  Serial.printf("\n@@DUMP_BEGIN %u\n", (unsigned)names.size());
  static uint8_t buf[512];
  for (const String& n : names) {
    File f = LittleFS.open(n, FILE_READ);
    if (!f) continue;
    Serial.printf("@@FILE %s %u\n", n.c_str(), (unsigned)f.size());
    uint32_t crc = 0;
    while (f.available()) {
      size_t got = f.read(buf, sizeof buf);
      if (got == 0) break;
      crc = crc32Update(crc, buf, got);
      Serial.write(buf, got);
      esp_task_wdt_reset();
    }
    f.close();
    Serial.printf("\n@@END %s %08lX\n", n.c_str(), (unsigned long)crc);
  }
  Serial.println("@@DUMP_END");
  Serial.flush();
}

inline void clearAll() {
  if (!g_ready) return;
  for (const String& n : fileNames()) LittleFS.remove(n);
  g_part = 0;
  g_full = false;
  g_samples = g_events = g_writeErrors = 0;
  g_sinceSpaceCheck = SPACE_CHECK_EVERY;
  Serial.println("LOG: all log files erased");
}

}  // namespace CoolerLog
