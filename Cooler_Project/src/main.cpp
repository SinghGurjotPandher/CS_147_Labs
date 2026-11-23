#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <SparkFun_ATECCX08a_Arduino_Library.h>
#include <math.h>
#include "iot_common.h"
#include "iot_display.h"
#include "iot_provision.h"
#include "iot_ca_certs.h"
#include "cooler_log.h"

// ============================================================================================
// CS 147 Project: Cooler Temperature Change Identifier
// Team 10: Lee, Caden; Wu, Daniel Wenxi; Pandher, Gurjot Singh
//
// Vertical Slice: BMP280 (Temp) + MPU-6050 (Motion / Lid Open) -> ESP32 -> MQTT broker (TLS) -> Node-RED
// Topics:
//   iot/T10/telemetry  (JSON telemetry: temp_c, motion_g, lid_open, etc.)
//   iot/T10/status     ("online" / "offline" Last Will)
// ============================================================================================

#define TEAM_ID "T10"

constexpr uint16_t MQTT_PORT          = 8883;
constexpr uint16_t MQTT_KEEPALIVE_S   = 15;
constexpr uint32_t WIFI_RETRY_MS      = 20000;
constexpr uint32_t BACKOFF_START_MS   = 1000;
constexpr uint32_t BACKOFF_MAX_MS     = 30000;

// Sampling rates:
constexpr uint32_t PERIOD_NORMAL_MS   = 15000;  // Standard cooler monitoring (every 15 s)
constexpr uint32_t PERIOD_FAST_MS     = 5000;   // Fast monitoring when lid is open (every 5 s)

// Lid detection (tilt angle vs. the closed-lid baseline captured at startup / button press)
constexpr float LID_OPEN_DEG = 25.0f; //threshold of difference past baseline
constexpr float LID_CLOSED_DEG = 10.0f; //acceptable zone for being closed
constexpr uint32_t LID_OPEN_DEBOUNCE_MS = 300;   //Open debounce is shorter since generally open time <<<< closed time
constexpr uint32_t LID_CLOSED_DEBOUNCE_MS = 2000;
constexpr float LID_EMA_ALPHA = 0.3f; // smoothing per 100 ms sample (higher = faster)
constexpr uint8_t CALIB_SAMPLES = 20; // averaged readings for the baseline (~0.5 s)
constexpr uint32_t BUTTON_DEBOUNCE_MS  = 50;

// Threshold
constexpr float DEFAULT_TEMP_LOW_C = 0.0f;
constexpr float DEFAULT_TEMP_HIGH_C = 4.4f;
constexpr float THRESH_HYSTERESIS_C = 0.5f; //deadzone around the threshold so it doesnt go back and forth
constexpr float THRESH_WARN_MARGIN_C = 1.0f; //turn on yellow LED, could link to warnings via text
constexpr float THRESH_MIN_GAP_C = 1.0f; //minimum diff
constexpr float THRESH_ABS_MIN_C = -40.0f;
constexpr float THRESH_ABS_MAX_C = 85.0f;
constexpr uint32_t TEMP_CHECK_MS = 2000;
constexpr uint32_t ALERT_REMINDER_MS = 60000; // Re-beep every minute while still in alert

// Unattended run / logging
constexpr uint32_t LOG_PERIOD_MS       = 30000;   // normal log interval
constexpr uint32_t LOG_FAST_PERIOD_MS  = 5000;    // log interval just after the lid opens
constexpr uint32_t LOG_FAST_WINDOW_MS  = 300000;  // fast logging lasts at most 5 min per opening
constexpr uint32_t WATCHDOG_TIMEOUT_S  = 120;     // reboot if loop() hangs this long
constexpr uint32_t TLS_HANDSHAKE_TIMEOUT_S = 10;
constexpr uint32_t NO_CREDS_WAIT_MS    = 20000;   // then continue offline instead of waiting for a PC
constexpr uint32_t SENSOR_RETRY_MS     = 30000;
constexpr uint8_t  SENSOR_FAIL_LIMIT   = 5;       // consecutive bad reads before a sensor is "lost"
constexpr float    MPU_MIN_VALID_G     = 0.2f;    // an asleep/reset MPU-6050 reads all zeros

// ---------------- MPU-6050 Registers & Calibration ----------------
constexpr uint8_t MPU_PWR_MGMT_1   = 0x6B;
constexpr uint8_t MPU_WHO_AM_I     = 0x75;
constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;
constexpr float   ACCEL_LSB_PER_G  = 16384.0f;  // +/- 2g range

struct AccelG {
  float x;
  float y;
  float z;
  float mag;
};

// ---------------- Globals ----------------
struct Credentials {
  String wifiSsid;
  String wifiPass;
  String mqttHost;
  String mqttUser;
  String mqttPass;
};
Credentials creds;
Preferences prefs;
constexpr const char* NVS_NAMESPACE = "cooler-t10";

WiFiClientSecure net;
PubSubClient mqtt(net);

const String TOPIC_TELEMETRY = String("iot/") + TEAM_ID + "/telemetry";
const String TOPIC_SIG       = String("iot/") + TEAM_ID + "/telemetry/sig";
const String TOPIC_STATUS    = String("iot/") + TEAM_ID + "/status";
const String TOPIC_CONFIG    = String("iot/") + TEAM_ID + "/config";
const String TOPIC_ALERT     = String("iot/") + TEAM_ID + "/alert";
String clientId;

Adafruit_BMP280 bmp(&Wire);
bool bmpOk = false;
bool mpuOk = false;

ATECCX08A atecc;
bool eccSigning = false;       // true only if the chip is locked (provisioned) and we read the key
uint8_t devicePubKey[64];      // X||Y of the slot 0 key
uint32_t sigOk = 0, sigFail = 0;

uint32_t backoffMs   = BACKOFF_START_MS;
uint32_t lastMqttTry = 0;
uint32_t seqNo       = 0;
uint32_t pubOk = 0, pubFail = 0, reconnects = 0;

// Lid & Motion State
bool lidOpen = false;
AccelG lastAccel = {0, 0, 1.0f, 1.0f};
AccelG lidBaseline = {0, 0, 1.0f, 1.0f};  // gravity direction with the lid closed
AccelG lidSmoothed = {0, 0, 1.0f, 1.0f};  // EMA-filtered current reading
bool   lidCalibrated = false;
float  lidAngleDeg = 0.0f;                // smoothed angle away from the baseline
uint32_t lidCandidateSinceMs = 0;         // when the reading first crossed the opposite threshold
uint32_t lidOpenedAtMs = 0;               // when the current opening began
float    lidOpenTempC = NAN;              // temperature when the current opening began
uint32_t lidOpenCount = 0;

// Temperature & Threshold State
enum class TempAlert : uint8_t { OK, TOO_COLD, TOO_WARM };
float tempLowC  = DEFAULT_TEMP_LOW_C;
float tempHighC = DEFAULT_TEMP_HIGH_C;
float lastTempC = NAN;
TempAlert tempAlert = TempAlert::OK;
uint32_t alertSeq = 0;
uint32_t lastAlertBeepMs = 0;

// Sensor health and network availability (for the unattended run)
bool networkEnabled = false;
uint32_t bmpErrors = 0, mpuErrors = 0;
uint8_t  bmpConsecFails = 0, mpuConsecFails = 0;
bool     bmpLost = false, mpuLost = false;

bool publishTelemetry();             // forward declarations (defined further down)
void publishAlertState();
void publishThresholdConfig();

void toHex(const uint8_t* data, size_t len, char* out) {
  static const char* digits = "0123456789abcdef";
  for (size_t i = 0; i < len; i++) {
    out[2 * i]     = digits[data[i] >> 4];
    out[2 * i + 1] = digits[data[i] & 0x0F];
  }
  out[2 * len] = '\0';
}

// ============================================================================================
// MPU-6050 Register Functions (Wire only)
// ============================================================================================

bool mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuReadRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t bytes = Wire.requestFrom((uint8_t)IoTPins::MPU6050_ADDR, len);
  if (bytes < len) return false;
  for (uint8_t i = 0; i < len; ++i) {
    buf[i] = Wire.read();
  }
  return true;
}

bool initMPU6050() {
  // Wake up MPU-6050 by clearing SLEEP bit in PWR_MGMT_1
  if (!mpuWriteReg(MPU_PWR_MGMT_1, 0x00)) return false;
  delay(10);

  // Check WHO_AM_I register (expected 0x68)
  uint8_t whoami = 0;
  if (!mpuReadRegs(MPU_WHO_AM_I, &whoami, 1) || whoami != 0x68) {
    Serial.print("MPU-6050 WHO_AM_I check failed, read: 0x");
    Serial.println(whoami, HEX);
    return false;
  }
  Serial.println("MPU-6050 OK at 0x68");
  return true;
}

bool readAccel(AccelG& a) {
  uint8_t raw[6];
  if (!mpuReadRegs(MPU_ACCEL_XOUT_H, raw, 6)) return false;

  int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

  a.x = ax / ACCEL_LSB_PER_G;
  a.y = ay / ACCEL_LSB_PER_G;
  a.z = az / ACCEL_LSB_PER_G;
  a.mag = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
  return true;
}

// Angle (degrees) between two acceleration vectors
float angleBetweenDeg(const AccelG& a, const AccelG& b) {
  float denom = a.mag * b.mag;
  if (denom < 1e-6f) return 0.0f;
  float c = (a.x * b.x + a.y * b.y + a.z * b.z) / denom;
  c = constrain(c, -1.0f, 1.0f);
  return acosf(c) * 180.0f / PI;
}

// Records an opening/closing in the log, with duration and temperature change
void noteLidChange(const char* source) {
  if (lidOpen) {
    lidOpenedAtMs = millis();
    lidOpenTempC = lastTempC;
    lidOpenCount++;
    CoolerLog::event("LID_OPEN", lastTempC, lidAngleDeg, "count=%lu source=%s",
                     (unsigned long)lidOpenCount, source);
  } else {
    float rise = lastTempC - lidOpenTempC;
    CoolerLog::event("LID_CLOSE", lastTempC, lidAngleDeg, "open_s=%.1f temp_change_c=%.2f source=%s",
                     (millis() - lidOpenedAtMs) / 1000.0f, isnan(rise) ? 0.0f : rise, source);
  }
}

void noteMpuFailure() {
  mpuErrors++;
  if (mpuConsecFails < 255) mpuConsecFails++;
  if (mpuConsecFails >= SENSOR_FAIL_LIMIT && !mpuLost) {
    mpuLost = true;
    Serial.println("MPU-6050 lost");
    CoolerLog::event("SENSOR_LOST", lastTempC, lidAngleDeg, "sensor=mpu6050 errors=%lu", (unsigned long)mpuErrors);
  }
}

void noteMpuOk() {
  mpuConsecFails = 0;
  if (mpuLost) {
    mpuLost = false;
    Serial.println("MPU-6050 recovered");
    CoolerLog::event("SENSOR_OK", lastTempC, lidAngleDeg, "sensor=mpu6050 errors=%lu", (unsigned long)mpuErrors);
  }
}

// Average a short burst of readings and store it as the closed base
// Called once in setup() and again whenever BUTTON_1 (32) is pressed
bool calibrateLid() {
  if (!mpuOk) return false;
  AccelG sum = {0, 0, 0, 0};
  uint8_t got = 0;
  for (uint8_t i = 0; i < CALIB_SAMPLES; ++i) {
    AccelG a;
    if (readAccel(a)) { sum.x += a.x; sum.y += a.y; sum.z += a.z; got++; }
    delay(25);
  }
  if (got < CALIB_SAMPLES / 2) {
    Serial.println("Lid calibration FAILED (MPU-6050 read errors)");
    CoolerLog::event("CALIBRATE_FAIL", lastTempC, NAN, "good_reads=%u", got);
    return false;
  }
  AccelG candidate = {sum.x / got, sum.y / got, sum.z / got, 0};
  candidate.mag = sqrtf(candidate.x * candidate.x + candidate.y * candidate.y + candidate.z * candidate.z);
  if (candidate.mag < MPU_MIN_VALID_G) {
    Serial.println("Lid calibration FAILED (MPU-6050 reads near zero)");
    CoolerLog::event("CALIBRATE_FAIL", lastTempC, NAN, "mag_g=%.3f", candidate.mag);
    return false;
  }
  const bool wasOpen = lidOpen;
  lidBaseline = candidate;
  lidSmoothed = lidBaseline;
  lastAccel = lidBaseline;
  lidAngleDeg = 0.0f;
  lidOpen = false;
  lidCandidateSinceMs = 0;
  lidCalibrated = true;
  Serial.printf("Lid baseline set: x=%.3f y=%.3f z=%.3f g (lid should be CLOSED)\n",
                lidBaseline.x, lidBaseline.y, lidBaseline.z);
  if (wasOpen) noteLidChange("recalibrated");
  CoolerLog::event("CALIBRATE", lastTempC, 0.0f, "x=%.3f y=%.3f z=%.3f",
                   lidBaseline.x, lidBaseline.y, lidBaseline.z);
  return true;
}

// Compare the smoothed tilt to the baseline
bool updateLidState(bool& stateChanged) {
  stateChanged = false;
  if (!mpuOk || !lidCalibrated) return lidOpen;

  AccelG curr;
  if (!readAccel(curr) || curr.mag < MPU_MIN_VALID_G) {
    noteMpuFailure();  // don't let a dead sensor read as "lid closed"
    return lidOpen;
  }
  noteMpuOk();
  lastAccel = curr;

  lidSmoothed.x += LID_EMA_ALPHA * (curr.x - lidSmoothed.x);
  lidSmoothed.y += LID_EMA_ALPHA * (curr.y - lidSmoothed.y);
  lidSmoothed.z += LID_EMA_ALPHA * (curr.z - lidSmoothed.z);
  lidSmoothed.mag = sqrtf(lidSmoothed.x * lidSmoothed.x + lidSmoothed.y * lidSmoothed.y +
                          lidSmoothed.z * lidSmoothed.z);
  lidAngleDeg = angleBetweenDeg(lidSmoothed, lidBaseline);

  // Is the reading on the "other side" of the hysteresis band from the current state?
  bool wantsFlip = lidOpen ? (lidAngleDeg < LID_CLOSED_DEG) : (lidAngleDeg > LID_OPEN_DEG);
  if (!wantsFlip) { lidCandidateSinceMs = 0; return lidOpen; }

  uint32_t now = millis();
  if (lidCandidateSinceMs == 0) lidCandidateSinceMs = now ? now : 1;
  uint32_t needMs = lidOpen ? LID_CLOSED_DEBOUNCE_MS : LID_OPEN_DEBOUNCE_MS;
  if (now - lidCandidateSinceMs < needMs) return lidOpen;

  lidOpen = !lidOpen;
  lidCandidateSinceMs = 0;
  stateChanged = true;
  if (lidOpen) {
    Serial.printf(">>> LID OPEN (%.1f deg from baseline) <<<\n", lidAngleDeg);
    tone(IoTPins::BUZZER, 1800, 150);
  } else {
    Serial.printf(">>> LID CLOSED (%.1f deg from baseline) <<<\n", lidAngleDeg);
  }
  noteLidChange("sensor");
  return lidOpen;
}

// BUTTON_1 (GPIO 32, INPUT_PULLUP, pressed = LOW): re-capture the closed-lid baseline
bool pollCalibrateButton() {
  static bool stable = HIGH, lastRaw = HIGH;
  static uint32_t changedAt = 0;
  bool raw = digitalRead(IoTPins::BUTTON_1);
  if (raw != lastRaw) { lastRaw = raw; changedAt = millis(); }
  if (raw != stable && millis() - changedAt >= BUTTON_DEBOUNCE_MS) {
    stable = raw;
    if (stable == LOW) return true;  // pressed
  }
  return false;
}

// ============================================================================================
// Credentials & NVS (Preferences)
// ============================================================================================

bool loadCredentials() {
  prefs.begin(NVS_NAMESPACE, true);
  creds.wifiSsid = prefs.getString("wifi_ssid", "");
  creds.wifiPass = prefs.getString("wifi_pass", "");
  creds.mqttHost = prefs.getString("mqtt_host", "");
  creds.mqttUser = prefs.getString("mqtt_user", "");
  creds.mqttPass = prefs.getString("mqtt_pass", "");
  prefs.end();

  return creds.wifiSsid.length() > 0 && creds.mqttHost.length() > 0 && creds.mqttUser.length() > 0;
}

void saveCredentials() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putString("wifi_ssid", creds.wifiSsid);
  prefs.putString("wifi_pass", creds.wifiPass);
  prefs.putString("mqtt_host", creds.mqttHost);
  prefs.putString("mqtt_user", creds.mqttUser);
  prefs.putString("mqtt_pass", creds.mqttPass);
  prefs.end();
}

void forgetCredentials() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.clear();
  prefs.end();
  creds = Credentials();
  Serial.println("Credentials erased from NVS.");
}

void printCredentials() {
  Serial.print("  Wi-Fi SSID    : "); Serial.println(creds.wifiSsid);
  Serial.print("  Wi-Fi password: "); Serial.println(iotMasked(creds.wifiPass));
  Serial.print("  MQTT host     : "); Serial.println(creds.mqttHost);
  Serial.print("  MQTT username : "); Serial.println(creds.mqttUser);
  Serial.print("  MQTT password : "); Serial.println(iotMasked(creds.mqttPass));
}

void runProvisioning() {
  Serial.println();
  Serial.println("=== Cooler Project Provisioning ===");
  Serial.println("Credentials are saved in NVS flash.");
  do {
    creds.wifiSsid = iotAsk("Wi-Fi SSID:");
  } while (creds.wifiSsid.length() == 0);
  creds.wifiPass = iotAsk("Wi-Fi password (empty if open):");
  do {
    creds.mqttHost = iotCleanHost(iotAsk("MQTT host (broker URL):"));
  } while (creds.mqttHost.length() == 0);
  do {
    creds.mqttUser = iotAsk("MQTT username:");
  } while (creds.mqttUser.length() == 0);
  creds.mqttPass = iotAsk("MQTT password:");

  saveCredentials();
  Serial.println("Saved to NVS:");
  printCredentials();
}

// ============================================================================================
// Device key
// ============================================================================================

void initSecureElement() {
  if (!atecc.begin(IoTPins::ATECC608A_ADDR, Wire, Serial)) {
    Serial.println("ATECC608A not found at 0x60 (check the Qwiic cable). Continuing without signing.");
    return;
  }

  if (!atecc.readConfigZone(false)) {   // READ only
    Serial.println("ATECC608A: could not read the config zone. Continuing without signing.");
    return;
  }

  char snHex[2 * SERIAL_NUMBER_SIZE + 1];
  toHex(atecc.serialNumber, SERIAL_NUMBER_SIZE, snHex);
  Serial.print("ATECC608A serial: "); Serial.println(snHex);
  Serial.print("  config locked  : "); Serial.println(atecc.configLockStatus  ? "yes" : "no");
  Serial.print("  data/OTP locked: "); Serial.println(atecc.dataOTPLockStatus ? "yes" : "no");
  Serial.print("  slot 0 locked  : "); Serial.println(atecc.slot0LockStatus   ? "yes" : "no");

  if (!atecc.configLockStatus || !atecc.dataOTPLockStatus) {
    Serial.println("ATECC608A NOT PROVISIONED — ask a TA (do not lock it yourself)");
    return;
  }

  if (!atecc.generatePublicKey(0, false)) {
    Serial.println("ATECC608A: could not read the slot 0 public key. Continuing without signing.");
    return;
  }
  memcpy(devicePubKey, atecc.publicKey64Bytes, sizeof devicePubKey);
  char pkHex[129];
  toHex(devicePubKey, sizeof devicePubKey, pkHex);
  Serial.println("Device public key (P-256, X||Y, slot 0):"); Serial.println(pkHex);
  eccSigning = true;
}

// Sign the exact payload bytes. sigHex needs 129 chars. Returns false on any error.
bool signPayload(const char* payload, char* sigHex) {
  uint8_t digest[32] = {0};
  const mbedtls_md_info_t* sha256 = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (sha256 == nullptr ||
      mbedtls_md(sha256, (const uint8_t*)payload, strlen(payload), digest) != 0) {
    return false;
  }

  if (!atecc.createSignature(digest, 0)) return false;
  toHex(atecc.signature, 64, sigHex);
  return true;
}

// ============================================================================================
// Temperature Thresholds & Alerts
// ============================================================================================

const char* tempAlertText(TempAlert a) {
  switch (a) {
    case TempAlert::TOO_COLD: return "too_cold";
    case TempAlert::TOO_WARM: return "too_warm";
    default:                  return "ok";
  }
}

void loadThresholds() {
  prefs.begin(NVS_NAMESPACE, true);
  tempLowC  = prefs.getFloat("t_low",  DEFAULT_TEMP_LOW_C);
  tempHighC = prefs.getFloat("t_high", DEFAULT_TEMP_HIGH_C);
  prefs.end();
  Serial.printf("Thresholds: low %.1f C, high %.1f C\n", tempLowC, tempHighC);
}

void saveThresholds() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putFloat("t_low",  tempLowC);
  prefs.putFloat("t_high", tempHighC);
  prefs.end();
}

// Super basic JSON to get high and low temp range
bool jsonGetFloat(const String& json, const char* key, float& out) {
  String pattern = String("\"") + key + "\"";
  int k = json.indexOf(pattern);
  if (k < 0) return false;
  int colon = json.indexOf(':', k + pattern.length());
  if (colon < 0) return false;
  const char* start = json.c_str() + colon + 1;
  char* end = nullptr;
  float v = strtof(start, &end);
  if (end == start || isnan(v) || isinf(v)) return false;
  out = v;
  return true;
}

// LED as a quick way to see temp diff and check physical vs dashboard
void updateAlertLeds() {
  if (isnan(lastTempC)) return;
  bool red = (tempAlert != TempAlert::OK);
  bool yellow = !red && (lastTempC > tempHighC - THRESH_WARN_MARGIN_C ||
                         lastTempC < tempLowC  + THRESH_WARN_MARGIN_C);
  digitalWrite(IoTPins::LED_1, red ? HIGH : LOW);
  digitalWrite(IoTPins::LED_2, yellow ? HIGH : LOW);
  digitalWrite(IoTPins::LED_3, (!red && !yellow) ? HIGH : LOW);
}

uint32_t secondBeepAtMs = 0; 

void beepAlert(TempAlert a) {
  // Warm: two high beeps. Cold: one long low beep.
  if (a == TempAlert::TOO_WARM) {
    tone(IoTPins::BUZZER, 2500, 120);
    secondBeepAtMs = millis() + 180;
    if (secondBeepAtMs == 0) secondBeepAtMs = 1;
  } else if (a == TempAlert::TOO_COLD) {
    tone(IoTPins::BUZZER, 900, 400);
  }
}

// Alert fires ASAP and we turn it off after it gets back into the range incl. deadzone
TempAlert classifyTemp(float t, TempAlert current) {
  if (t > tempHighC) return TempAlert::TOO_WARM;
  if (t < tempLowC)  return TempAlert::TOO_COLD;
  if (current == TempAlert::TOO_WARM && t > tempHighC - THRESH_HYSTERESIS_C) return TempAlert::TOO_WARM;
  if (current == TempAlert::TOO_COLD && t < tempLowC  + THRESH_HYSTERESIS_C) return TempAlert::TOO_COLD;
  return TempAlert::OK;
}

bool isValidTemp(float t) { return !isnan(t) && t >= THRESH_ABS_MIN_C && t <= THRESH_ABS_MAX_C; }

// Called from loop() every TEMP_CHECK_MS (and right after thresholds change)
void checkTemperature() {
  if (!bmpOk) return;
  float t = bmp.readTemperature();
  if (!isValidTemp(t)) {
    bmpErrors++;
    if (bmpConsecFails < 255) bmpConsecFails++;
    if (bmpConsecFails >= SENSOR_FAIL_LIMIT && !bmpLost) {
      bmpLost = true;
      lastTempC = NAN;  // never report a stale temperature as current
      Serial.println("BMP280 lost");
      CoolerLog::event("SENSOR_LOST", NAN, lidAngleDeg, "sensor=bmp280 errors=%lu", (unsigned long)bmpErrors);
    }
    return;
  }
  bmpConsecFails = 0;
  if (bmpLost) {
    bmpLost = false;
    Serial.println("BMP280 recovered");
    CoolerLog::event("SENSOR_OK", t, lidAngleDeg, "sensor=bmp280 errors=%lu", (unsigned long)bmpErrors);
  }
  lastTempC = t;

  TempAlert next = classifyTemp(t, tempAlert);
  if (next != tempAlert) {
    TempAlert prev = tempAlert;
    tempAlert = next;
    Serial.printf(">>> TEMP ALERT: %s -> %s (%.2f C, range %.1f..%.1f C) <<<\n",
                  tempAlertText(prev), tempAlertText(next), t, tempLowC, tempHighC);
    CoolerLog::event("TEMP_ALERT", t, lidAngleDeg, "from=%s to=%s low=%.1f high=%.1f",
                     tempAlertText(prev), tempAlertText(next), tempLowC, tempHighC);
    if (next != TempAlert::OK) {
      beepAlert(next);
      lastAlertBeepMs = millis();
    }
    publishAlertState();
    if (mqtt.connected()) { if (publishTelemetry()) pubOk++; else pubFail++; }
  } else if (tempAlert != TempAlert::OK && millis() - lastAlertBeepMs >= ALERT_REMINDER_MS) {
    beepAlert(tempAlert);
    lastAlertBeepMs = millis();
  }

  updateAlertLeds();
}

// Validate and apply new thresholds (from MQTT or the Serial console).
bool applyThresholds(float low, float high, const char* source) {
  if (low < THRESH_ABS_MIN_C || high > THRESH_ABS_MAX_C || high - low < THRESH_MIN_GAP_C) {
    Serial.printf("Thresholds from %s rejected: low %.2f, high %.2f "
                  "(need %.0f..%.0f C and high - low >= %.1f)\n",
                  source, low, high, THRESH_ABS_MIN_C, THRESH_ABS_MAX_C, THRESH_MIN_GAP_C);
    return false;
  }
  bool changed = fabsf(low - tempLowC) > 0.001f || fabsf(high - tempHighC) > 0.001f;
  tempLowC = low;
  tempHighC = high;
  if (changed) {
    saveThresholds();
    Serial.printf("Thresholds updated from %s: low %.1f C, high %.1f C\n", source, low, high);
    CoolerLog::event("THRESHOLDS", lastTempC, lidAngleDeg, "low=%.1f high=%.1f source=%s", low, high, source);
    checkTemperature();
  }
  return true;
}

void handleConfigMessage(const String& body) {
  float low = tempLowC, high = tempHighC;
  bool gotLow  = jsonGetFloat(body, "temp_low_c", low);
  bool gotHigh = jsonGetFloat(body, "temp_high_c", high);
  if (!gotLow && !gotHigh) {
    Serial.print("Config ignored (no temp_low_c / temp_high_c): ");
    Serial.println(body);
    return;
  }
  applyThresholds(low, high, "dashboard");
}

void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  String body;
  body.reserve(len);
  for (unsigned int i = 0; i < len; ++i) body += (char)payload[i];
  if (TOPIC_CONFIG == topic) handleConfigMessage(body);
}

// Retained
void publishAlertState() {
  if (!mqtt.connected()) return;
  char tempStr[16] = "null";
  if (!isnan(lastTempC)) snprintf(tempStr, sizeof tempStr, "%.2f", lastTempC);
  char buf[192];
  snprintf(buf, sizeof buf,
           "{\"seq\":%lu,\"state\":\"%s\",\"temp_c\":%s,\"temp_low_c\":%.1f,"
           "\"temp_high_c\":%.1f,\"uptime_s\":%lu}",
           (unsigned long)++alertSeq, tempAlertText(tempAlert), tempStr,
           tempLowC, tempHighC, (unsigned long)(millis() / 1000));
  Serial.print("PUB "); Serial.println(TOPIC_ALERT);
  Serial.println(buf);
  mqtt.publish(TOPIC_ALERT.c_str(), buf, true);
}

// Retain stuff
void publishThresholdConfig() {
  if (!mqtt.connected()) return;
  char buf[64];
  snprintf(buf, sizeof buf, "{\"temp_low_c\":%.1f,\"temp_high_c\":%.1f}", tempLowC, tempHighC);
  mqtt.publish(TOPIC_CONFIG.c_str(), buf, true);
}

// ============================================================================================
// MQTT over TLS
// ============================================================================================

void configureMqtt() {
  // Disables TLS certificate validation (no root CA is embedded yet; see setCACert)
  net.setCACert(BROKER_CA_PEM);
  net.setHandshakeTimeout(TLS_HANDSHAKE_TIMEOUT_S);
  mqtt.setServer(creds.mqttHost.c_str(), MQTT_PORT);
  mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
  mqtt.setSocketTimeout(5);
  mqtt.setBufferSize(512);
  mqtt.setCallback(onMqttMessage);
}

const char* mqttStateText(int s) {
  switch (s) {
    case MQTT_CONNECTION_TIMEOUT:      return "-4 CONNECTION_TIMEOUT";
    case MQTT_CONNECTION_LOST:         return "-3 CONNECTION_LOST";
    case MQTT_CONNECT_FAILED:          return "-2 CONNECT_FAILED";
    case MQTT_DISCONNECTED:            return "-1 DISCONNECTED";
    case MQTT_CONNECTED:               return "0 CONNECTED";
    case MQTT_CONNECT_BAD_PROTOCOL:    return "1 BAD_PROTOCOL";
    case MQTT_CONNECT_BAD_CLIENT_ID:   return "2 BAD_CLIENT_ID";
    case MQTT_CONNECT_UNAVAILABLE:     return "3 UNAVAILABLE";
    case MQTT_CONNECT_BAD_CREDENTIALS: return "4 BAD_CREDENTIALS";
    case MQTT_CONNECT_UNAUTHORIZED:    return "5 UNAUTHORIZED";
    default:                           return "unknown";
  }
}

bool mqttConnect() {
  Serial.print("MQTT: connecting to ");
  Serial.print(creds.mqttHost);
  Serial.print(":");
  Serial.print(MQTT_PORT);
  Serial.print(" as ");
  Serial.println(clientId);

  // Connect with Last Will message to TOPIC_STATUS
  if (!mqtt.connect(clientId.c_str(), creds.mqttUser.c_str(), creds.mqttPass.c_str(),
                    TOPIC_STATUS.c_str(), 1, true, "offline")) {
    return false;
  }

  // Publish "online" status (retained)
  mqtt.publish(TOPIC_STATUS.c_str(), "online", true);
  Serial.println("MQTT: connected, published \"online\" (retained)");

  // Listen for threshold changes. The broker immediately delivers the retained config,
  // so thresholds set on the dashboard while the device was offline still arrive.
  mqtt.subscribe(TOPIC_CONFIG.c_str(), 1);
  // Re-send the current alert state in case it changed while we were offline.
  publishAlertState();
  return true;
}

void maintainWiFi() {
  static uint32_t lastBegin = 0;
  static bool started = false, wasUp = false;
  const bool up = (WiFi.status() == WL_CONNECTED);
  if (up && !wasUp) {
    Serial.print("Wi-Fi: connected, IP "); Serial.println(WiFi.localIP());
    CoolerLog::event("WIFI_UP", lastTempC, lidAngleDeg, "rssi=%d", (int)WiFi.RSSI());
  }
  if (!up && wasUp) {
    Serial.println("Wi-Fi: connection lost");
    CoolerLog::event("WIFI_DOWN", lastTempC, lidAngleDeg, "status=%d", (int)WiFi.status());
  }
  wasUp = up;
  if (!up && (!started || millis() - lastBegin >= WIFI_RETRY_MS)) {
    started = true;
    lastBegin = millis();
    Serial.print("Wi-Fi: connecting to ");
    Serial.println(creds.wifiSsid);
    WiFi.begin(creds.wifiSsid.c_str(), creds.wifiPass.c_str());
  }
}

void maintainMqtt() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;

  uint32_t now = millis();
  if (now - lastMqttTry < backoffMs) return;

  lastMqttTry = now;
  if (mqttConnect()) {
    backoffMs = BACKOFF_START_MS;
    reconnects++;
  } else {
    Serial.print("MQTT Connect Error: ");
    Serial.println(mqttStateText(mqtt.state()));
    uint32_t nextBackoff = backoffMs * 2;
    if (nextBackoff > BACKOFF_MAX_MS) nextBackoff = BACKOFF_MAX_MS;
    backoffMs = nextBackoff + (millis() % 500);
  }
}

// Publish telemetry JSON to the MQTT broker
bool publishTelemetry() {
  if (!mqtt.connected()) return false;

  char tempStr[16] = "null", pressStr[16] = "null";

  if (bmpOk) {
    // Temperature comes from checkTemperature() (which also drives the LEDs / alerts),
    // so the dashboard and the alert logic always agree on the same reading.
    if (isnan(lastTempC) && !bmpLost) {
      float t = bmp.readTemperature();
      if (isValidTemp(t)) lastTempC = t;
    }
    float pressVal = bmp.readPressure() / 100.0f;
    if (!isnan(lastTempC)) snprintf(tempStr, sizeof tempStr, "%.2f", lastTempC);
    if (!bmpLost && !isnan(pressVal)) snprintf(pressStr, sizeof pressStr, "%.2f", pressVal);
  }

  char buf[320];
  snprintf(buf, sizeof buf,
           "{\"seq\":%lu,\"temp_c\":%s,\"press_hpa\":%s,\"motion_g\":%.2f,"
           "\"lid_open\":%s,\"lid_angle_deg\":%.1f,\"temp_low_c\":%.1f,\"temp_high_c\":%.1f,\"alert\":\"%s\","
           "\"rssi\":%d,\"uptime_s\":%lu}",
           (unsigned long)++seqNo,
           tempStr,
           pressStr,
           lastAccel.mag,
           lidOpen ? "true" : "false",
           lidAngleDeg,
           tempLowC,
           tempHighC,
           tempAlertText(tempAlert),
           (int)WiFi.RSSI(),
           (unsigned long)(millis() / 1000));

  Serial.print("PUB ");
  Serial.println(TOPIC_TELEMETRY);
  Serial.println(buf);

  bool ok = mqtt.publish(TOPIC_TELEMETRY.c_str(), buf, false);

  // Signature
  if (ok && eccSigning) {
    char sigHex[129];
    if (signPayload(buf, sigHex)) {
      char sigMsg[200];
      snprintf(sigMsg, sizeof sigMsg, "{\"seq\":%lu,\"alg\":\"ES256\",\"sig\":\"%s\"}",
               (unsigned long)seqNo, sigHex);
      mqtt.publish(TOPIC_SIG.c_str(), sigMsg, false);
      Serial.print("SIG ");
      Serial.println(sigHex);
      sigOk++;
    } else {
      Serial.println("SIG FAILED (ATECC608A did not sign)");
      sigFail++;
    }
  }
  return ok;
}

// ============================================================================================
// Console & Commands
// ============================================================================================

void printHelp() {
  Serial.println("Commands: HELP | STATUS | PUB | OPEN (simulate lid) | CALIBRATE (lid closed) | "
                 "THRESH <low> <high> | PROVISION | FORGET");
  Serial.println("Logging: LOG STATUS | LOG LIST | LOG DUMP | LOG CLEAR YES (erases all logs)");
  Serial.println("Button on GPIO 32: re-capture the closed-lid baseline");
}

void printStatus() {
  Serial.print("Team "); Serial.print(TEAM_ID); Serial.print("  Client ID "); Serial.println(clientId);
  printCredentials();
  Serial.print("  Wi-Fi: "); Serial.println(WiFi.status() == WL_CONNECTED ? "connected" : "down");
  Serial.print("  MQTT : "); Serial.println(mqttStateText(mqtt.state()));
  Serial.print("  BMP280: "); Serial.println(bmpOk ? "OK" : "NOT FOUND");
  Serial.print("  MPU6050: "); Serial.println(mpuOk ? "OK" : "NOT FOUND");
  Serial.print("  Lid State: "); Serial.print(lidOpen ? "OPEN" : "CLOSED");
  Serial.printf("  (%.1f deg from baseline%s)\n", lidAngleDeg, lidCalibrated ? "" : ", NOT calibrated");
  Serial.printf("  Temp: %.2f C  Thresholds: %.1f .. %.1f C  Alert: %s\n",
                lastTempC, tempLowC, tempHighC, tempAlertText(tempAlert));
  Serial.print("  Published ok/failed: "); Serial.print(pubOk); Serial.print("/"); Serial.println(pubFail);
}

void goOfflineCleanly() {
  if (mqtt.connected()) {
    mqtt.publish(TOPIC_STATUS.c_str(), "offline", true);
    mqtt.disconnect();
  }
}

void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;
  if (line == "HELP")   { printHelp(); return; }
  if (line == "STATUS") { printStatus(); return; }
  if (line == "PUB") {
    if (!mqtt.connected()) { Serial.println("ERR not connected to broker"); return; }
    if (publishTelemetry()) pubOk++; else pubFail++;
    return;
  }
  if (line == "OPEN") {
    // Closes again on its own after LID_CLOSED_DEBOUNCE_MS if the real lid is still shut
    const bool alreadyOpen = lidOpen;
    lidOpen = true;
    lidCandidateSinceMs = 0;
    tone(IoTPins::BUZZER, 1800, 150);
    Serial.println("Simulated Lid OPEN event");
    if (!alreadyOpen) noteLidChange("simulated");
    if (publishTelemetry()) pubOk++; else pubFail++;
    return;
  }
  if (line == "CALIBRATE") {
    if (calibrateLid()) {
      tone(IoTPins::BUZZER, 2200, 80);
      if (mqtt.connected()) { if (publishTelemetry()) pubOk++; else pubFail++; }
    }
    return;
  }
  if (line.startsWith("THRESH")) {
    // e.g. "THRESH 0 4.4"  -> low 0 C, high 4.4 C. Handy for testing without the dashboard.
    float low, high;
    if (sscanf(line.c_str() + 6, "%f %f", &low, &high) != 2) {
      Serial.println("Usage: THRESH <low_c> <high_c>   e.g. THRESH 0 4.4");
      return;
    }
    if (applyThresholds(low, high, "serial")) publishThresholdConfig();
    return;
  }
  if (line == "LOG STATUS") { CoolerLog::printStatus(); return; }
  if (line == "LOG LIST")   { CoolerLog::printList(); return; }
  if (line == "LOG DUMP")   { CoolerLog::dumpAll(); return; }
  if (line == "LOG CLEAR YES") { CoolerLog::clearAll(); return; }
  if (line == "LOG CLEAR")  { Serial.println("This erases all logs. Type: LOG CLEAR YES"); return; }
  if (line == "FORGET") { goOfflineCleanly(); forgetCredentials(); Serial.println("Rebooting..."); ESP.restart(); return; }
  if (line == "PROVISION") { esp_task_wdt_delete(NULL); goOfflineCleanly(); runProvisioning(); Serial.println("Rebooting..."); ESP.restart(); return; }
  Serial.println("ERR unknown command. Type HELP");
}

void pollConsole() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleCommand(buf); buf = ""; continue; }
    if (buf.length() < 60) buf += c;
  }
}

// ============================================================================================
// Unattended-run helpers
// ============================================================================================

// Re-initialize a lost sensor (loose wire, condensation, power glitch) without rebooting
void maintainSensors() {
  static uint32_t lastTry = 0;
  if (!iotEvery(SENSOR_RETRY_MS, lastTry)) return;
  if (!bmpOk || bmpLost) {
    if (bmp.begin(IoTPins::BMP280_ADDR)) bmpOk = true;
  }
  if (!mpuOk || mpuLost) {
    if (initMPU6050()) mpuOk = true;
  }
}

void logLinkChanges() {
  static bool mqttWasUp = false, timeLogged = false;
  const bool up = mqtt.connected();
  if (up != mqttWasUp) {
    mqttWasUp = up;
    CoolerLog::event(up ? "MQTT_UP" : "MQTT_DOWN", lastTempC, lidAngleDeg, "state=%d", mqtt.state());
  }
  if (!timeLogged && CoolerLog::epochNow() != 0) {
    timeLogged = true;
    CoolerLog::event("TIME_SYNC", lastTempC, lidAngleDeg, "epoch=%lu", (unsigned long)CoolerLog::epochNow());
  }
}

void logSample() {
  CoolerLog::Sample s;
  s.temp_c = bmpLost ? NAN : lastTempC;
  s.press_hpa = (bmpOk && !bmpLost) ? bmp.readPressure() / 100.0f : NAN;
  s.lid_open = lidOpen;
  s.lid_angle_deg = lidCalibrated ? lidAngleDeg : NAN;
  s.accel_g = (mpuOk && !mpuLost) ? lastAccel.mag : NAN;
  s.alert = tempAlertText(tempAlert);
  s.temp_low_c = tempLowC;
  s.temp_high_c = tempHighC;
  s.wifi = WiFi.status() == WL_CONNECTED;
  s.rssi = s.wifi ? WiFi.RSSI() : 0;
  s.mqtt = mqtt.connected();
  s.pub_ok = pubOk;
  s.pub_fail = pubFail;
  s.reconnects = reconnects;
  s.bmp_err = bmpErrors;
  s.mpu_err = mpuErrors;
  CoolerLog::sample(s);
}

// ============================================================================================
// Setup & Loop
// ============================================================================================

void setup() {
  iotStartSerial("Cooler Project: Vertical Slice");
  iotInitI2C();
  iotInitSPI();
  iotInitDisplay();

  CoolerLog::begin();
  CoolerLog::event("BOOT", NAN, NAN, "reset=%s build=%s_%s", CoolerLog::resetReasonText(), __DATE__, __TIME__);

  // Status LED pins & Buzzer
  pinMode(IoTPins::LED_1, OUTPUT);
  pinMode(IoTPins::LED_2, OUTPUT);
  pinMode(IoTPins::LED_3, OUTPUT);
  pinMode(IoTPins::BUZZER, OUTPUT);
  pinMode(IoTPins::BUTTON_1, INPUT_PULLUP);  // lid baseline reset button (to GND)

  // Scan I2C to verify sensors
  iotI2CScan();

  // Initialize BMP280
  bmpOk = bmp.begin(IoTPins::BMP280_ADDR);
  Serial.println(bmpOk ? "BMP280 OK at 0x76" : "BMP280 not found");

  // Initialize MPU-6050
  mpuOk = initMPU6050();
  Serial.println(mpuOk ? "MPU-6050 Accelerometer initialized" : "MPU-6050 not found");
  CoolerLog::event("SENSORS", NAN, NAN, "bmp280=%d mpu6050=%d", bmpOk, mpuOk);
  if (mpuOk) {
    iotDisplayLines("Cooler " TEAM_ID, "Calibrating lid...", "keep lid CLOSED");
    calibrateLid();
  }

  initSecureElement();

  uint64_t chip = ESP.getEfuseMac();
  char idbuf[32];
  snprintf(idbuf, sizeof idbuf, "cooler-%s-%08lX", TEAM_ID, (unsigned long)(chip & 0xFFFFFFFF));
  clientId = idbuf;

  // 3-second window to enter PROVISION or FORGET
  Serial.println("Type PROVISION or FORGET within 3 s...");
  iotDisplayLines("Cooler " TEAM_ID, "PROVISION/FORGET?", "(3 s, Serial)");
  String cmd = iotReadLine(3000);
  cmd.toUpperCase();
  if (cmd == "FORGET") forgetCredentials();

  bool haveCreds = loadCredentials();
  if (!haveCreds && cmd != "PROVISION") {
    // Never wait forever for a PC: without credentials, keep sensing and logging offline
    Serial.println("No credentials in NVS. Type PROVISION within 20 s, or logging continues offline.");
    iotDisplayLines("Cooler " TEAM_ID, "No Wi-Fi saved", "Logging offline");
    cmd = iotReadLine(NO_CREDS_WAIT_MS);
    cmd.toUpperCase();
  }
  if (cmd == "PROVISION") {
    iotDisplayLines("Cooler " TEAM_ID, "Provisioning:", "use Serial Monitor");
    runProvisioning();
    haveCreds = true;
  } else if (haveCreds) {
    Serial.println("Loaded credentials from NVS:");
    printCredentials();
  }
  networkEnabled = haveCreds;
  if (!networkEnabled) CoolerLog::event("OFFLINE_MODE", NAN, NAN, "reason=no_credentials");

  loadThresholds();
  checkTemperature();  // first reading + LEDs before the network is up

  WiFi.mode(WIFI_STA);
  // Modem sleep off: steadier MQTT, and the constant draw helps stop power banks auto-shutting off
  WiFi.setSleep(false);
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");  // log timestamps are UTC
  configureMqtt();
  printHelp();

  // Reboot automatically if loop() ever hangs
  esp_task_wdt_init(WATCHDOG_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);
}

void loop() {
  esp_task_wdt_reset();
  pollConsole();
  if (networkEnabled) {
    maintainWiFi();
    maintainMqtt();
    mqtt.loop();
  }
  logLinkChanges();
  maintainSensors();

  // Second beep of the "too warm" pattern
  if (secondBeepAtMs && (int32_t)(millis() - secondBeepAtMs) >= 0) {
    secondBeepAtMs = 0;
    tone(IoTPins::BUZZER, 2500, 120);
  }

  // GPIO 32 button: re-capture the closed-lid baseline
  if (pollCalibrateButton() && mpuOk) {
    iotDisplayLines("Cooler " TEAM_ID, "Calibrating lid...", "keep lid CLOSED");
    if (calibrateLid()) {
      tone(IoTPins::BUZZER, 2200, 80);
      if (mqtt.connected()) { if (publishTelemetry()) pubOk++; else pubFail++; }
    }
  }

  // Poll MPU-6050 accelerometer for lid tilt every 100 ms
  static uint32_t lastMotionPoll = 0;
  if (iotEvery(100, lastMotionPoll)) {
    bool stateChanged = false;
    updateLidState(stateChanged);
    // If lid just opened or closed, immediately transmit telemetry
    if (stateChanged && mqtt.connected()) {
      if (publishTelemetry()) pubOk++; else pubFail++;
    }
  }

  // Check temperature against the dashboard thresholds (fires alerts on crossing)
  static uint32_t lastTempCheck = 0;
  if (iotEvery(TEMP_CHECK_MS, lastTempCheck)) {
    checkTemperature();
  }

  // Periodic telemetry publishing (fast when lid is open, normal when closed)
  static uint32_t lastPub = 0;
  uint32_t publishInterval = lidOpen ? PERIOD_FAST_MS : PERIOD_NORMAL_MS;
  if (iotEvery(publishInterval, lastPub)) {
    if (mqtt.connected()) {
      if (publishTelemetry()) pubOk++; else pubFail++;
    }
  }

  // Write a log row (faster for the first few minutes after the lid opens)
  static uint32_t lastLog = 0;
  const bool logFast = lidOpen && millis() - lidOpenedAtMs < LOG_FAST_WINDOW_MS;
  if (iotEvery(logFast ? LOG_FAST_PERIOD_MS : LOG_PERIOD_MS, lastLog)) {
    logSample();
  }

  // Refresh OLED Display every 500 ms
  static uint32_t lastDraw = 0;
  if (iotEvery(500, lastDraw)) {
    const bool w = (WiFi.status() == WL_CONNECTED);
    // Line 1 confirms logging at a glance when no PC is attached
    static uint8_t logPct = 0;
    static uint32_t lastPctCheck = 0;
    if (iotEvery(30000, lastPctCheck) || logPct == 0) logPct = CoolerLog::usedPercent();
    String line1 = String("Cooler ") + TEAM_ID + " ";
    if (!CoolerLog::g_ready)     line1 += "LOG ERROR!";
    else if (CoolerLog::g_full)  line1 += "LOG FULL!";
    else                         line1 += "LOG " + String(logPct) + "%";
    String line2;
    if (!bmpOk || isnan(lastTempC)) {
      line2 = "Temp: N/A";
    } else if (tempAlert == TempAlert::TOO_WARM) {
      line2 = "T:" + String(lastTempC, 1) + "C TOO WARM!";
    } else if (tempAlert == TempAlert::TOO_COLD) {
      line2 = "T:" + String(lastTempC, 1) + "C TOO COLD!";
    } else {
      line2 = "T:" + String(lastTempC, 1) + "C [" + String(tempLowC, 1) + "," + String(tempHighC, 1) + "]";
    }
    String line3;
    if (!mpuOk)              line3 = "Lid: no sensor";
    else if (!lidCalibrated) line3 = "Lid: press D32 cal";
    else line3 = String(lidOpen ? "Lid: OPEN " : "Lid: CLOSED ") + String(lidAngleDeg, 0) + "deg";
    String line4 = !networkEnabled ? String("Offline logging")
                 : mqtt.connected() ? ("MQTT: OK | " + String(pubOk) + " msgs")
                                    : (w ? "MQTT: retrying" : "WiFi: down");
    iotDisplayLines(line1, line2, line3, line4);
  }
}
