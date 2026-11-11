#pragma once
#include <Arduino.h>

// -----------------------------------------------------------------------------
// Serial helpers for provisioning.
// -----------------------------------------------------------------------------

inline String iotReadLine(uint32_t timeoutMs = 0, size_t maxLen = 96) {
  String line;
  const uint32_t start = millis();
  while (timeoutMs == 0 || millis() - start < timeoutMs) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r') continue;
      if (c == '\n') { line.trim(); return line; }
      if (line.length() < maxLen) line += c;
    }
    delay(5);
  }
  return String();
}

inline String iotAsk(const char* prompt) {
  Serial.print(prompt);
  Serial.print(" ");
  String v = iotReadLine(0);
  Serial.println();
  return v;
}

inline String iotMasked(const String& secret) {
  if (secret.length() == 0) return String("(empty)");
  return String("********  (") + String((unsigned)secret.length()) + " characters)";
}

inline String iotCleanHost(String h) {
  h.trim();
  if (h.startsWith("mqtts://")) h = h.substring(8);
  if (h.startsWith("ssl://"))   h = h.substring(6);
  int colon = h.indexOf(':');
  if (colon >= 0) h = h.substring(0, colon);
  int slash = h.indexOf('/');
  if (slash >= 0) h = h.substring(0, slash);
  return h;
}
