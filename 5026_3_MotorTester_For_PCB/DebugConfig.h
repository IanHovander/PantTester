#ifndef DEBUG_CONFIG_H
#define DEBUG_CONFIG_H

#include <Arduino.h>

// ============================================================================
// Master debug switch for the whole sketch. Every .cpp/.h/.ino includes this.
// ============================================================================
#define DEBUG_MODE 1   // 1 = debug build: serial console logging + WiFi access point, web dashboard and wireless (OTA) uploads. 0 = release build: no console output at all, and the radio is never turned on (no WiFi, no web page, no OTA -- that code isn't even compiled in).

// Console logging. Use these instead of Serial.* so DEBUG_MODE 0 silences them.
#if DEBUG_MODE
  #define DBG_BEGIN(baud)  Serial.begin(baud)
  #define DBG_PRINTF(...)  Serial.printf(__VA_ARGS__)
  #define DBG_PRINT(...)   Serial.print(__VA_ARGS__)
  #define DBG_PRINTLN(...) Serial.println(__VA_ARGS__)
#else
  #define DBG_BEGIN(baud)  do {} while (0)
  #define DBG_PRINTF(...)  do {} while (0)
  #define DBG_PRINT(...)   do {} while (0)
  #define DBG_PRINTLN(...) do {} while (0)
#endif

#endif
