#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <Arduino.h>
#include <ezButton.h>
#include <math.h>
#include "uiState.h"
#include "JoystickCal.h"
#include "DebugConfig.h"

// Stick directions, from the calibrated thresholds (updated every step()).
struct JoyDirs {
  bool up = false, down = false, yMid = true;
  bool leftEdge = false, rightEdge = false, xMid = true;
};

class Joystick {
public:
  // ---- For the Tuner screens (valid after step()) ----
  const JoyDirs &dirs() const { return _dirs; }
  bool shortClick()  const { return _evShort; }   // released before LONG_PRESS_MS
  bool longPress()   const { return _evLong; }    // fired once at LONG_PRESS_MS while held
  bool buttonHeld()  const { return _buttonState == 0; }
  bool neutralSeen() const { return _neutralSeen; }
  // How far up the stick is, 0 (center or down) .. 1 (at the "up" edge).
  float upAmount() const {
    const int c = _cal.yCenter, e = _cal.yMin + Y_EDGE_MARGIN;
    if (c <= e || _valueY >= c) return 0.0f;
    const float a = (float)(c - _valueY) / (float)(c - e);
    return a > 1.0f ? 1.0f : a;
  }
  static constexpr uint32_t LONG_PRESS_MS = 700;

  // Dev/test: fake the stick for `ms` (x, y in -1..+1, y -1 = up; btn = pressed).
  // Used by the USB console command "!joy" to drive the UI without hands.
  void inject(float x, float y, bool btn, uint32_t ms) {
    _injX = x; _injY = y; _injBtn = btn; _injUntilMs = millis() + ms;
  }

  Joystick(UiState &state, JoystickCal &cal, int vrxPin, int vryPin, int buttonPin)
    : _s(state),
      _cal(cal),
      _button(buttonPin),
      _vrxPin(vrxPin),
      _vryPin(vryPin)
  {}

  void begin() {
    analogSetAttenuation(ADC_11db);
    _button.setDebounceTime(25);
    syncHoldFromSelectedMotor();
    _xPrevRaw = _cal.xCenter;

    // Safety: require stick neutral (stable) once after boot before Run is allowed
    _neutralSeen = false;
    _startupNeutralStreak = 0;
    _runArmed = false;
    _heldUpPrev = false;
  }

  void step() {
    readInputs();
    updateUi();
  }

  // ---- Calibration helpers (used by the boot-time calibration routine) ----

  // Auto-center: sample the resting stick and store as center (X/Y). Assumes
  // the stick is released. Call once at boot (and after a range sweep).
  void captureCenter() {
    const int N = 32;
    long sx = 0, sy = 0;
    for (int i = 0; i < N; i++) {
      sx += analogRead(_vrxPin);
      sy += (JOY_MAX - analogRead(_vryPin));
      delay(2);
    }
    int cx = (int)(sx / N);
    int cy = (int)(sy / N);
    // Sanity: a real center sits near mid-scale. If it doesn't (e.g. the stick
    // was held off-center at boot), fall back to the midpoint of the range.
    if (cx < 700 || cx > 3400) cx = (_cal.xMin + _cal.xMax) / 2;
    if (cy < 700 || cy > 3400) cy = (_cal.yMin + _cal.yMax) / 2;
    _cal.xCenter = cx;
    _cal.yCenter = cy;
    _xPrevRaw = cx;
  }

  // Raw reads in the Joystick's processed space (for the sweep routine).
  int  readXProc() { return analogRead(_vrxPin); }
  int  readYProc() { return JOY_MAX - analogRead(_vryPin); }

  // Button plumbing exposed for the boot calibration flow.
  void serviceButton()     { _button.loop(); }
  bool buttonPressedNow()  { return _button.getState() == 0; }  // held
  bool buttonClickEdge()   { return _button.isPressed(); }      // press edge

private:
  // ---- Fixed shape constants (calibration supplies the endpoints) ----
  static constexpr int JOY_MAX = 4095;

  // Deadzone half-width around the (calibrated) center.
  static constexpr int X_DEADZONE_HALF = 210;

  // How close to a calibrated extreme counts as a full left/right (or up/down).
  static constexpr int X_EDGE_MARGIN = 150;
  static constexpr int Y_EDGE_MARGIN = 200;

  // Percent shaping
  static constexpr double OUTPUT_MIN_PERCENT   = 6.0;
  static constexpr double OUTPUT_MAX_PERCENT   = 100.0;
  static constexpr double OUTPUT_RANGE_PERCENT =
    OUTPUT_MAX_PERCENT - OUTPUT_MIN_PERCENT;

  // ---- Latch model ----
  // A position latches when its ROUNDED bucket (the number shown on screen) has
  // been steady for the required hold time -- UNLESS the stick is still moving
  // through it (a push still rising, or a release still falling), in which case
  // the timer keeps restarting and it can't latch a value it's passing through.
  //  - The timer runs off the raw bucket: quantized, so hand tremor doesn't
  //    reset it, and zero lag, so a genuine stop latches promptly (snappy).
  //  - "Still moving" is detected on a lightly smoothed position: while it keeps
  //    moving MOVE_STEP_PCT (in EITHER direction) from its recent anchor, the
  //    timer restarts. Only a genuine stop lets it run.
  // The FIRST latch after the stick leaves neutral is more forgiving (a brief
  // pause commits the value you went straight out to); later fine-tuning needs a
  // firmer hold so accidental re-latches while adjusting are less likely.
  static constexpr uint32_t LATCH_MS_FIRST = 120;  // first latch after neutral
  static constexpr uint32_t LATCH_MS       = 200;  // subsequent latches
  static constexpr double   SMOOTH_ALPHA   = 0.30; // EMA for movement detection
  static constexpr double   MOVE_STEP_PCT  = 3.0;  // smoothed move (either way) = "still moving"

  // Reach 100% slightly before the absolute stick extreme, so a not-quite-full
  // deflection (e.g. slightly up-and-to-the-side) still reaches 100%.
  static constexpr double REACH_100_GAIN = 1.10;

  // ---- Startup safety ----
  static constexpr int STARTUP_NEUTRAL_SAMPLES = 7;

  UiState      &_s;
  JoystickCal  &_cal;
  ezButton      _button;
  int           _vrxPin;
  int           _vryPin;

  // Raw inputs
  int _valueX      = 0;
  int _valueY      = 0;
  int _buttonState = 1;   // 0 pressed

  // Simple gating
  int _lastY = 0;
  int _lastX = 0;

  // Latch state
  int      _percentHeld  = 100;   // committed percent for the selected motor
  int      _heldDir      = 1;     // committed direction
  int      _dwellBucket  = -1;    // rounded bucket currently being timed (-1 = none)
  int      _dwellDir     = 1;
  uint32_t _dwellStartMs = 0;     // hold-timer start (resets while still moving)
  double   _smoothPct    = 0.0;   // EMA of position, for movement detection
  double   _moveRef      = 0.0;   // anchor the smoothed move is measured against
  bool     _latchedSinceNeutral = false;  // has anything latched since leaving neutral?

  // Run gating
  bool _runArmed = true;
  bool _heldUpPrev = false;

  // Startup safety state
  bool _neutralSeen = false;
  int  _startupNeutralStreak = 0;

  // Spring-back detection helpers
  int  _xPrevRaw = 2048;

  // Button events (short click on release, long press while held)
  JoyDirs  _dirs;
  bool     _wasPressed = false;
  bool     _longFired = false;
  bool     _evShort = false, _evLong = false;
  uint32_t _pressStartMs = 0;
  bool     _prevTunerOpen = false;

  float    _injX = 0, _injY = 0;
  bool     _injBtn = false;
  uint32_t _injUntilMs = 0;

  static int lerpAxis(float v, int lo, int mid, int hi) {
    if (v > 1) v = 1;
    if (v < -1) v = -1;
    return v < 0 ? mid + (int)(v * (mid - lo)) : mid + (int)(v * (hi - mid));
  }

  void readInputs() {
    _button.loop();
    _valueX      = analogRead(_vrxPin);
    _valueY      = JOY_MAX - analogRead(_vryPin);
    _buttonState = _button.getState();
    if ((int32_t)(_injUntilMs - millis()) > 0) {
      _valueX = lerpAxis(_injX, _cal.xMin, _cal.xCenter, _cal.xMax);
      _valueY = lerpAxis(_injY, _cal.yMin, _cal.yCenter, _cal.yMax);
      _buttonState = _injBtn ? 0 : 1;
    }

    const bool pressed = (_buttonState == 0);
    const uint32_t now = millis();
    _evShort = _evLong = false;
    if (pressed && !_wasPressed) { _pressStartMs = now; _longFired = false; }
    if (pressed && !_longFired && (now - _pressStartMs) >= LONG_PRESS_MS) { _longFired = true; _evLong = true; }
    if (!pressed && _wasPressed && !_longFired) _evShort = true;
    _wasPressed = pressed;

    // Mirror raw inputs into shared state for the web monitor (diagnostics only)
    _s.rawX        = _valueX;
    _s.rawY        = _valueY;
    _s.buttonState = _buttonState;
  }

  void syncHoldFromSelectedMotor() {
    const size_t mi = static_cast<size_t>(_s.motor);
    int held = 10 * ((int)(_s.percents[mi] / 10.0));
    if (held < 0) held = 0;
    if (held > 100) held = 100;

    _percentHeld  = held;
    _heldDir      = _s.directions[mi];
    _dwellBucket  = -1;
    _latchedSinceNeutral = false;
  }

  void updateUi() {
    // ---- Calibration-derived thresholds ----
    const int xC   = _cal.xCenter;
    const int xMin = _cal.xMin;
    const int xMax = _cal.xMax;
    const int deadLow  = xC - X_DEADZONE_HALF;
    const int deadHigh = xC + X_DEADZONE_HALF;

    // Y lives in the inverted (_valueY) space: small = up, large = down.
    const int yUpEdge   = _cal.yMin + Y_EDGE_MARGIN;   // <= this => up
    const int yDownEdge = _cal.yMax - Y_EDGE_MARGIN;   // >= this => down

    bool up    = (_valueY <= yUpEdge);
    bool down  = (_valueY >= yDownEdge);
    bool yMid  = (!up && !down);

    bool xMid  = (_valueX > deadLow && _valueX < deadHigh);
    bool leftEdge  = (_valueX <= xMin + X_EDGE_MARGIN);
    bool rightEdge = (_valueX >= xMax - X_EDGE_MARGIN);

    // Run gesture: pushing up while NOT jammed fully left/right.
    bool heldUp = up && !leftEdge && !rightEdge;

    _dirs.up = up; _dirs.down = down; _dirs.yMid = yMid;
    _dirs.leftEdge = leftEdge; _dirs.rightEdge = rightEdge; _dirs.xMid = xMid;

    // ----------------------------
    // Startup safety: require stable neutral before Run allowed
    // ----------------------------
    if (!_neutralSeen) {
      // only count neutral if button not held and BOTH axes are neutral-ish
      if ((_buttonState != 0) && xMid && yMid) {
        _startupNeutralStreak++;
        if (_startupNeutralStreak >= STARTUP_NEUTRAL_SAMPLES) {
          _neutralSeen = true;
          _runArmed = true;   // now normal arming logic can take over
        }
      } else {
        _startupNeutralStreak = 0;
      }

      // Hard safety: never allow motors to be active before neutralSeen
      _s.motorActive = false;
      _s.liveAdjust  = false;

      // Also make sure we don't get a fake "edge" later
      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
    }

    // Tuner screens own the stick while open (see Tuner.cpp). Coming back,
    // require the stick to return to neutral before anything acts.
    if (_s.tunerOpen) {
      _s.motorActive = false;
      _s.liveAdjust  = false;
      _prevTunerOpen = true;
      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
      return;
    }
    if (_prevTunerOpen) {
      _prevTunerOpen = false;
      _runArmed = false;
      _lastX = 2; _lastY = 1;
      syncHoldFromSelectedMotor();
    }

    // Long press opens the Tuner for the selected motor (CAN builds).
#if MOTOR_BUS_CAN
    if (_evLong && _neutralSeen) {
      _s.tunerOpen = true;
      _s.motorActive = false;
      _s.liveAdjust  = false;
      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
      return;
    }
#endif

    // Only re-arm Run after UP is released AND startup safety satisfied
    if (_neutralSeen && !up) _runArmed = true;
    if (!_neutralSeen) _runArmed = false;

    // Click cycles motor column (no tilt needed). Acts on release, so a long
    // press (Tuner) doesn't also cycle.
    if (_evShort) {
      int m = (int)_s.motor;
      m = (m + 1) % (int)MOTOR_COUNT;
      _s.motor = (UiMotor)m;

      _s.focus = FOCUS_MOTOR_TOP;
      _s.motorActive = false;
      _s.liveAdjust  = false;

      _lastX = 0;
      _lastY = 0;

      _runArmed = false;          // must release UP before Run
      syncHoldFromSelectedMotor();

      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
      return;
    }

    // While button held: no actions
    if (_buttonState == 0) {
      _s.motorActive = false;
      _s.liveAdjust  = false;
      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
      return;
    }

    // RUN focus: active only while heldUp (and only after startup safety)
    if (_s.focus == FOCUS_RUN) {
      if (heldUp && _neutralSeen) {
        _s.motorActive = true;
        _s.liveAdjust  = false;
        _heldUpPrev = heldUp;
        _xPrevRaw = _valueX;
        return;
      } else {
        _s.motorActive = false;
        _s.focus = FOCUS_MOTOR_TOP;
        _runArmed = false;
        _lastX = 0;
        _lastY = 0;
      }
    }

    // TOP/BOTTOM navigation (NO wrap)
    if (down && _lastY == 0) {
      if (_s.focus == FOCUS_MOTOR_TOP) {
        _s.focus = FOCUS_MOTOR_BOTTOM;
        _runArmed = false;
      }
      _lastY = 1;
      _lastX = 0;
    }
    else if (up && _lastY == 0) {
      if (_s.focus == FOCUS_MOTOR_BOTTOM) {
        _s.focus = FOCUS_MOTOR_TOP;
        _runArmed = false;
      }
      _lastY = 1;
      _lastX = 0;
    }
    else if (yMid) {
      _lastY = 0;
    }

    // Enter RUN only from TOP, on heldUp edge, and only if armed AND startup safety satisfied
    bool heldUpEdge = (heldUp && !_heldUpPrev);
    if (_neutralSeen && _s.focus == FOCUS_MOTOR_TOP && heldUpEdge && _runArmed) {
      _s.focus = FOCUS_RUN;
      _s.motorActive = true;
      _s.liveAdjust  = false;
      _runArmed = false;
      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
      return;
    }

    // Default: not running
    _s.motorActive = false;
    _s.liveAdjust  = false;

    const size_t mi = static_cast<size_t>(_s.motor);

    // ============================
    // TOP menu: percent + direction (calibrated) + droop guard
    // ============================
    if (_s.focus == FOCUS_MOTOR_TOP) {
      if (xMid) {
        // Centered / released: show the latched value, reset the dwell tracker.
        _s.percents[mi]   = _percentHeld;
        _s.directions[mi] = _heldDir;
        _dwellBucket = -1;
        _latchedSinceNeutral = false;   // next latch is the forgiving "first"
        _lastX = 0;
        _heldUpPrev = heldUp;
        _xPrevRaw = _valueX;
        return;
      }

      // Outside the deadzone: compute the live percent for this stick position.
      double posPct = _percentHeld;
      int    posDir = _heldDir;

      if (_valueX < deadLow) {
        // Left: map [deadLow .. xMin] -> [min% .. 100%]
        double denom = (double)(deadLow - xMin);
        double fraction = (denom > 1.0) ? (double)(deadLow - _valueX) / denom : 0.0;
        fraction *= REACH_100_GAIN;
        if (fraction < 0) fraction = 0;
        if (fraction > 1) fraction = 1;
        posPct = fraction * OUTPUT_RANGE_PERCENT + OUTPUT_MIN_PERCENT;
        posDir = -1;
      }
      else if (_valueX > deadHigh) {
        // Right: map [deadHigh .. xMax] -> [min% .. 100%]
        double denom = (double)(xMax - deadHigh);
        double fraction = (denom > 1.0) ? (double)(_valueX - deadHigh) / denom : 0.0;
        fraction *= REACH_100_GAIN;
        if (fraction < 0) fraction = 0;
        if (fraction > 1) fraction = 1;
        posPct = fraction * OUTPUT_RANGE_PERCENT + OUTPUT_MIN_PERCENT;
        posDir = 1;
      }

      // Snappy display: always follow the raw live stick position (even a fast
      // spring-back racing down to 0 is shown on screen).
      _s.percents[mi]   = posPct;
      _s.directions[mi] = posDir;

      int bucket = 10 * (int)lround(posPct / 10.0);
      if (bucket < 0)   bucket = 0;
      if (bucket > 100) bucket = 100;

      uint32_t now = millis();

      if (bucket != _dwellBucket || posDir != _dwellDir) {
        // Moved to a new on-screen value/direction: (re)start the hold timer
        // and the movement tracker from here.
        _dwellBucket  = bucket;
        _dwellDir     = posDir;
        _dwellStartMs = now;
        _smoothPct    = posPct;
        _moveRef      = posPct;
      } else {
        // Same bucket: keep restarting the timer while the (smoothed) position
        // is still moving in EITHER direction -- so neither a push still rising
        // nor a release still falling can latch a value it's passing through.
        // Only a genuine stop lets the timer run.
        _smoothPct += SMOOTH_ALPHA * (posPct - _smoothPct);
        if (fabs(_smoothPct - _moveRef) > MOVE_STEP_PCT) {
          _dwellStartMs = now;
          _moveRef      = _smoothPct;
        }
      }

      // Stopped long enough -> commit the bucket. The first latch after leaving
      // neutral is quicker than later fine-tuning adjustments.
      uint32_t need = _latchedSinceNeutral ? LATCH_MS : LATCH_MS_FIRST;
      if ((now - _dwellStartMs) >= need) {
        _percentHeld = bucket;
        _heldDir     = posDir;
        _latchedSinceNeutral = true;
      }

      _lastX = 2;
      _heldUpPrev = heldUp;
      return;
    }

    // ============================
    // BOTTOM menu
    // ============================
    if (_s.focus == FOCUS_MOTOR_BOTTOM) {
      if ((leftEdge || rightEdge) && _lastX == 0) {
        MotorMode cur = _s.modes[mi];
        MotorMode next = cur;

        if (cur == MODE_COAST) {
          next = leftEdge ? MODE_OFF : MODE_BRAKE;
        } else if (cur == MODE_BRAKE) {
          next = leftEdge ? MODE_COAST : MODE_OFF;
        } else { // MODE_OFF
          next = leftEdge ? MODE_BRAKE : MODE_COAST;
        }

        _s.modes[mi] = next;
        _lastX = leftEdge ? -1 : 1;
      }
      else if (!leftEdge && !rightEdge) {
        _lastX = 0;
      }

      _heldUpPrev = heldUp;
      _xPrevRaw = _valueX;
      return;
    }

    _heldUpPrev = heldUp;
    _xPrevRaw = _valueX;
  }
};

#endif
