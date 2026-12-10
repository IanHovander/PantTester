#ifndef UI_STATE_H
#define UI_STATE_H

#include <Arduino.h>

enum UiMotor : uint8_t { M1 = 0, M2 = 1, M3 = 2 };
static constexpr size_t MOTOR_COUNT = 3;

enum Focus : uint8_t {
  FOCUS_MOTOR_TOP = 0,     // percent/direction screen for selected motor
  FOCUS_MOTOR_BOTTOM = 1,  // Coast/Brake/OFF selector for selected motor
  FOCUS_RUN = 2            // Run header selected (momentary while held)
};

enum MotorMode : uint8_t {
  MODE_COAST = 0,
  MODE_BRAKE = 1,
  MODE_OFF   = 2
};

struct UiState {
  // ============================
  // FACTORY DEFAULTS (first boot)
  // ============================

  // Start on M2
  UiMotor motor = M2;

  // Start on top screen
  Focus focus = FOCUS_MOTOR_TOP;

  // Battery display (not persisted)
  int batteryVolts = 0;

  // Store 100% CCW for all motors (even if motor is OFF)
  double percents[MOTOR_COUNT]   = {100.0, 100.0, 100.0}; // 0..100
  int    directions[MOTOR_COUNT] = {   -1,    -1,    -1};  // +1 CW, -1 CCW

  // M1 OFF, M2 COAST, M3 OFF
  MotorMode modes[MOTOR_COUNT]   = {MODE_OFF, MODE_COAST, MODE_OFF};

  // UI flags (not persisted)
  bool liveAdjust  = false;  // only true while editing percent on TOP menu
  bool motorActive = false;  // true only while Run is being held

  // --- Live diagnostics surfaced by the web monitor (not persisted) ---
  int rawX        = 0;   // joystick VRX raw ADC (0..4095)
  int rawY        = 0;   // joystick VRY raw ADC (0..4095, already inverted)
  int buttonState = 1;   // 0 = pressed, non-zero = released
  int batteryRaw  = 0;   // battery raw ADC (0..4095)
  int oledAddr    = 0;   // OLED I2C address found at boot (0 = not found)

  // --- Tuner (CAN builds): long-press opens it for the selected motor ---
  bool tunerOpen = false;   // Tuner screens shown instead of the main screen
  bool tunerRun  = false;   // Tuner is driving its motor (Run held)
};

#endif
