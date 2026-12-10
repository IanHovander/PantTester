#ifndef DEBUG_CONFIG_H
#define DEBUG_CONFIG_H

#include <Arduino.h>

// ============================================================================
// Master debug switch for the whole sketch. Every .cpp/.h/.ino includes this.
// ============================================================================
#define DEBUG_MODE 1   // 1 = debug build: serial console logging + WiFi access point, web dashboard and wireless (OTA) uploads. 0 = release build: no console output at all, and the radio is never turned on (no WiFi, no web page, no OTA -- that code isn't even compiled in).

// ============================================================================
// Motor output bus. Must match how the board's 0-ohm jumpers are fitted:
//   0 = PWM board: R10, R11, R16, R18 fitted (IO21 -> M1, IO20 -> M2,
//       IO7 -> M3; R11 ties CANL to GND so the green wire is the PWM ground).
//   1 = CAN board: R12, R13, R15, R17 fitted; R10, R11, R16, R18 removed.
//       IO21 = TWAI TX and IO20 = TWAI RX into the SN65HVD230 (U6). All three
//       motor ports share one CAN bus; the 120R terminator R14 sits at U6.
// ============================================================================
#define MOTOR_BUS_CAN 1

// Wi-Fi access point, web dashboard and OTA uploads. Off in the CAN build
// (decided 12-09: frees flash for the Tuner; the USB console stays), so it
// needs DEBUG_MODE and the PWM board.
#define WIFI_WEB (DEBUG_MODE && !MOTOR_BUS_CAN)

// Console logging. Use these instead of Serial.* so DEBUG_MODE 0 silences them.
// g_dbgSerialMute is set while the CAN console (slcan) owns the USB serial
// port, so log text can't corrupt the frame stream a PC tool is parsing.
extern volatile bool g_dbgSerialMute;

#if DEBUG_MODE
  #define DBG_BEGIN(baud)  Serial.begin(baud)
  #define DBG_PRINTF(...)  do { if (!g_dbgSerialMute) Serial.printf(__VA_ARGS__); } while (0)
  #define DBG_PRINT(...)   do { if (!g_dbgSerialMute) Serial.print(__VA_ARGS__); } while (0)
  #define DBG_PRINTLN(...) do { if (!g_dbgSerialMute) Serial.println(__VA_ARGS__); } while (0)
#else
  #define DBG_BEGIN(baud)  do {} while (0)
  #define DBG_PRINTF(...)  do {} while (0)
  #define DBG_PRINT(...)   do {} while (0)
  #define DBG_PRINTLN(...) do {} while (0)
#endif

#endif
