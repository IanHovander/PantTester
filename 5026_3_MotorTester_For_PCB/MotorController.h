#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <Arduino.h>
#include "uiState.h"

class MotorController {
public:
  MotorController(UiState &state, int motorId, int pwmPin);

  void begin();
  void step(); // optional
  void apply(double targetPercent, int direction, bool brakeOn);

private:
  UiState &_state;

  int    _motorId;
  int    _pwmPin;
  int    _pwmChannel;

  // Ramping state
  double   _rampedPercent = 0.0;
  int8_t   _rampedDir     = 1;
  bool     _brakePending  = false;   // request brake once we reach 0
  uint32_t _lastMs        = 0;

  // --- Soft-start state (non-blocking) ---
  bool     _softActive    = false;
  uint32_t _softStartMs   = 0;
  double   _softFromPct   = 0.0;
  double   _softToPct     = 0.0;
  int8_t   _softDir       = 1;
  bool     _softBrakeOn   = false;

  // --- Quick-restart tracking ---
  uint32_t _lastStopMs    = 0;
  int8_t   _lastMoveDir   = 1;

  // Tuning:
  static constexpr uint32_t SOFTSTART_MS = 150;
  static constexpr double   SOFTSTART_CAP_PCT = 30.0;
  static constexpr uint32_t RESTART_SKIP_SOFT_MS = 700;

  // ---- BRAKE MODE ramp-down shaping ----
  // 30%->0% feels great; want faster 100%->30%.
  static constexpr double BRAKE_RAMP_BREAK_PCT = 30.0;
  static constexpr double BRAKE_RAMP_DOWN_FAST_PCT_PER_S = 260.0; // 100->30 region
  static constexpr double BRAKE_RAMP_DOWN_SLOW_PCT_PER_S = 140.0; // 30->0 region

  // dt clamp
  static constexpr uint32_t MAX_RAMP_DT_MS = 25;

  static constexpr double EPSILON_PCT = 0.01;

  void writeBrakeCenter(bool brakeOn);
  void writePercent(double pct, int dir, bool brakeOn);

  static double clampPct(double p) {
    if (p < 0) return 0;
    if (p > 100) return 100;
    return p;
  }
  static int8_t clampDir(int d) {
    return (d >= 0) ? 1 : -1;
  }

  static double smoothstep(double t) {
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return t * t * (3.0 - 2.0 * t);
  }

  void startSoftStart(double targetPct, int8_t dir, bool brakeOn);
  bool stepSoftStart(double targetPct, int8_t dir, bool brakeOn);

  double brakeDownRatePctPerS(double currentPct) const {
    // Piecewise: aggressive above 30%, gentle below.
    return (currentPct > BRAKE_RAMP_BREAK_PCT)
      ? BRAKE_RAMP_DOWN_FAST_PCT_PER_S
      : BRAKE_RAMP_DOWN_SLOW_PCT_PER_S;
  }
};

#endif
