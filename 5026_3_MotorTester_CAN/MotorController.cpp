#include <Arduino.h>
#include "MotorController.h"
#include "DebugConfig.h"
#if MOTOR_BUS_CAN
#include "CanBus.h"
#endif

namespace {
  constexpr int PWM_FREQ       = 100;
  // ESP32-C3 LEDC tops out at 14-bit duty resolution (the classic ESP32 did 16).
  // The mapping constants below are the 16-bit originals scaled down by 4 (>>2)
  // so the servo pulse widths are unchanged: 1.5ms center, +/-0.5ms span,
  // ~3.5ms coast, ~4.0ms brake -- all within the 14-bit (0..16383) range.
  constexpr int PWM_RESOLUTION = 14;

  constexpr int PWM_CENTER     = 2458;   // was 9831; 2458/16384*10ms = 1.50ms
  constexpr int PWM_SPAN       = 820;    // was 3280;  820/16384*10ms = 0.50ms

  constexpr int COAST_OFFSET   = 4;
  constexpr int BRAKE_OFFSET   = 5;
}

MotorController::MotorController(UiState &state, int motorId, int pwmPin)
  : _state(state),
    _motorId(motorId),
    _pwmPin(pwmPin),
    _pwmChannel(motorId - 1)
{}

void MotorController::begin() {
  if (_pwmPin >= 0) {
    // Pin-based LEDC API (core 3.x): auto-assigns a channel/timer and is the
    // mainstream, well-tested path on the ESP32-C3. Writes are addressed by pin.
    bool ok = ledcAttach(_pwmPin, PWM_FREQ, PWM_RESOLUTION);
    DBG_PRINTF("M%d LEDC attach pin %d @ %dHz/%dbit -> %s\n",
                  _motorId, _pwmPin, PWM_FREQ, PWM_RESOLUTION, ok ? "ok" : "FAILED");
  } else {
    DBG_PRINTF("M%d -> CAN (Nth Talon FX heard on the bus)\n", _motorId);
  }
  writeBrakeCenter(false);

  _rampedPercent = 0.0;
  _rampedDir     = 1;
  _brakePending  = false;
  _lastMs        = millis();

  _softActive    = false;
  _lastStopMs    = 0;
  _lastMoveDir   = 1;
}

void MotorController::step() {
  const size_t mi = (size_t)(_motorId - 1);
  bool active = _state.motorActive;
  MotorMode mode = _state.modes[mi];

  if (!active || mode == MODE_OFF) {
    apply(0.0, 1, (mode == MODE_BRAKE));
    return;
  }

  apply(_state.percents[mi], _state.directions[mi], (mode == MODE_BRAKE));
}

void MotorController::writeBrakeCenter(bool brakeOn) {
  if (_pwmPin < 0) {   // CAN: neutral output, coast or brake
#if MOTOR_BUS_CAN
    Can::setMotorDemand((uint8_t)(_motorId - 1), 0.0f, brakeOn);
#endif
    return;
  }
  int offset = brakeOn ? BRAKE_OFFSET : COAST_OFFSET;
  int duty   = PWM_CENTER + (offset * PWM_SPAN);
  ledcWrite(_pwmPin, duty);
}

void MotorController::writePercent(double pct, int dir, bool brakeOn) {
  pct = clampPct(pct);
  dir = clampDir(dir);

  if (pct <= EPSILON_PCT) {
    writeBrakeCenter(brakeOn);
    return;
  }

  if (_pwmPin < 0) {   // CAN: signed duty cycle -1..+1 (brake only matters at 0)
#if MOTOR_BUS_CAN
    Can::setMotorDemand((uint8_t)(_motorId - 1), (float)(dir * pct / 100.0), brakeOn);
#endif
    return;
  }

  int duty = PWM_CENTER + (int)(dir * (pct / 100.0) * PWM_SPAN);
  ledcWrite(_pwmPin, duty);
}

void MotorController::startSoftStart(double targetPct, int8_t dir, bool brakeOn) {
  _softActive  = true;
  _softStartMs = millis();
  _softFromPct = 0.0;
  _softDir     = dir;
  _softBrakeOn = brakeOn;

  double capped = targetPct;
  if (capped > SOFTSTART_CAP_PCT) capped = SOFTSTART_CAP_PCT;
  _softToPct = capped;

  _rampedPercent = 0.0;
  _rampedDir     = dir;
}

bool MotorController::stepSoftStart(double targetPct, int8_t dir, bool brakeOn) {
  if (!_softActive) return false;

  if (dir != _softDir) {
    startSoftStart(targetPct, dir, brakeOn);
  }

  if (targetPct <= EPSILON_PCT) {
    _softActive = false;
    return false;
  }

  uint32_t now = millis();
  uint32_t elapsed = now - _softStartMs;
  double t = (SOFTSTART_MS == 0) ? 1.0 : ((double)elapsed / (double)SOFTSTART_MS);
  double e = smoothstep(t);

  double pct = _softFromPct + (_softToPct - _softFromPct) * e;
  _rampedPercent = pct;
  _rampedDir = _softDir;

  // no braking during upward motion
  writePercent(_rampedPercent, _rampedDir, false);

  if (elapsed >= SOFTSTART_MS) {
    _softActive = false;

    // After soft window, jump to target (no ramp limiting)
    _rampedPercent = targetPct;
    _rampedDir     = dir;
    writePercent(_rampedPercent, _rampedDir, false);
  }

  return true;
}

void MotorController::apply(double targetPercent, int direction, bool brakeOn) {
  uint32_t now = millis();
  uint32_t dtMs = now - _lastMs;
  if (dtMs > MAX_RAMP_DT_MS) dtMs = MAX_RAMP_DT_MS;
  _lastMs = now;

  double dt = (double)dtMs / 1000.0;

  targetPercent = clampPct(targetPercent);
  int8_t targetDir = clampDir(direction);

  // Track last nonzero command direction (helps restart decision)
  if (targetPercent > EPSILON_PCT) {
    _lastMoveDir = targetDir;
  }

  // --- Stop behavior ---
  if (targetPercent <= EPSILON_PCT) {
    _softActive = false; // cancel any soft-start

    // If we were previously commanding motion, remember stop time for quick restart handling.
    if (_rampedPercent > EPSILON_PCT) {
      _lastStopMs = now;
    }

    if (brakeOn) {
      _brakePending = true;
      brakeOn = false; // coast while ramping down
    } else {
      // COAST mode stop: snap to neutral immediately
      _brakePending = false;
      _rampedPercent = 0.0;
      _rampedDir = targetDir;
      writeBrakeCenter(false);
      return;
    }
  } else {
    _brakePending = false;
  }

  // --- Quick restart: skip soft-start if stopped recently and re-run in SAME direction ---
  if (_rampedPercent <= EPSILON_PCT && targetPercent > EPSILON_PCT) {
    const bool recentStop = (now - _lastStopMs) <= RESTART_SKIP_SOFT_MS;
    const bool sameDir    = (targetDir == _lastMoveDir);

    if (recentStop && sameDir) {
      _softActive = false;
      _rampedPercent = targetPercent;
      _rampedDir     = targetDir;
      writePercent(_rampedPercent, _rampedDir, false);
      return;
    }
  }

  // --- Start behavior (soft-start only when starting from ~0) ---
  if (_rampedPercent <= EPSILON_PCT && targetPercent > EPSILON_PCT) {
    if (!_softActive) {
      startSoftStart(targetPercent, targetDir, brakeOn);
    }
    if (stepSoftStart(targetPercent, targetDir, brakeOn)) {
      return;
    }
  }

  // --- Direction change while moving: ramp to 0 first ---
  if (targetDir != _rampedDir && _rampedPercent > EPSILON_PCT) {
    _softActive = false;
    targetPercent = 0.0;
  }

  // --- Brake-mode ramp down shaping (FAST above 30%, SLOW below) ---
  const double downRate = brakeDownRatePctPerS(_rampedPercent);
  const double downStep = downRate * dt;

  if (targetPercent < _rampedPercent) {
    _rampedPercent -= downStep;
    if (_rampedPercent < targetPercent) _rampedPercent = targetPercent;
  } else {
    // After initial soft-start window, jump up (no ramp limiting)
    _rampedPercent = targetPercent;
    _rampedDir     = targetDir;
  }

  if (_rampedPercent <= EPSILON_PCT) {
    _rampedPercent = 0.0;
    _rampedDir = targetDir;

    if (_brakePending) writeBrakeCenter(true);
    else               writeBrakeCenter(false);
    return;
  }

  writePercent(_rampedPercent, _rampedDir, false);
}
