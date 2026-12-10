#ifndef STATE_STORE_H
#define STATE_STORE_H

#include <Arduino.h>
#include <Preferences.h>
#include "uiState.h"

// Saves/restores persistent parts of UiState (NVS flash).
// Key behavior:
// - Percents are stored as *rounded-to-10 buckets* (0..100 step 10)
// - While user is editing percent (liveAdjust==true in TOP menu), percent changes
//   for the selected motor are ignored so we DON'T save during spring-back.
// - Writes are delayed to reduce flash wear.
class StateStore {
public:
  explicit StateStore(UiState &s) : _s(s) {}

  void begin() {
    _prefs.begin("motor_tester", false);
  }

  // Call once in setup() BEFORE controller.begin().
  void load() {
    Persisted p;
    if (!readBlob(p)) {
      capture(p);
      writeBlob(p);
      _lastSaved = p;
      _lastSeen  = p;
      resetVolatile();
      return;
    }

    apply(p);
    resetVolatile();
    _lastSaved = p;
    _lastSeen  = p;
  }

  // Call each loop().
  void step() {
    Persisted now;
    capture(now);

    if (memcmp(&now, &_lastSeen, sizeof(Persisted)) != 0) {
      _lastSeen = now;
      _dirty = true;
      _dirtySinceMs = millis();
    }

    if (_dirty && (millis() - _dirtySinceMs) >= SAVE_DELAY_MS) {
      if (memcmp(&_lastSeen, &_lastSaved, sizeof(Persisted)) != 0) {
        writeBlob(_lastSeen);
        _lastSaved = _lastSeen;
      }
      _dirty = false;
    }
  }

  void clear() {
    _prefs.remove(KEY);
  }

private:
  static constexpr uint32_t MAGIC   = 0x4D545354; // 'MTST'
  static constexpr uint16_t VERSION = 3;
  static constexpr uint32_t SAVE_DELAY_MS = 700;
  static constexpr const char* KEY = "ui";

  struct Persisted {
    uint32_t magic;
    uint16_t version;

    uint8_t motor; // UiMotor
    uint8_t focus; // Focus (but we won't restore RUN)

    // Stored as rounded-to-10 buckets (0..100, step 10)
    uint8_t percent10[MOTOR_COUNT];

    int8_t  directions[MOTOR_COUNT]; // -1 or +1
    uint8_t modes[MOTOR_COUNT];      // MotorMode
  };

  UiState &_s;
  Preferences _prefs;

  bool _dirty = false;
  uint32_t _dirtySinceMs = 0;

  Persisted _lastSeen{};
  Persisted _lastSaved{};

  static uint8_t clampPct10(int p) {
    if (p < 0) p = 0;
    if (p > 100) p = 100;
    // force to multiple of 10
    p = 10 * ((int)round(p / 10.0));
    if (p < 0) p = 0;
    if (p > 100) p = 100;
    return (uint8_t)p;
  }

  static uint8_t rounded10_from_double(double p) {
    int r = (int)(10.0 * round(p / 10.0));
    return clampPct10(r);
  }

  static int8_t clampDir(int d) {
    return (d >= 0) ? 1 : -1;
  }

  static uint8_t clampMode(uint8_t m) {
    return (m <= (uint8_t)MODE_OFF) ? m : (uint8_t)MODE_COAST;
  }

  void resetVolatile() {
    _s.batteryVolts = 0;
    _s.liveAdjust   = false;
    _s.motorActive  = false;

    // Don't resume into RUN
    if (_s.focus == FOCUS_RUN) _s.focus = FOCUS_MOTOR_TOP;
  }

  void capture(Persisted &p) {
    p.magic   = MAGIC;
    p.version = VERSION;

    p.motor = (uint8_t)_s.motor;

    // Never persist momentary RUN focus.
    Focus f = _s.focus;
    if (f == FOCUS_RUN) f = FOCUS_MOTOR_TOP;
    p.focus = (uint8_t)f;

    const size_t sel = (size_t)_s.motor;

    for (size_t i = 0; i < MOTOR_COUNT; i++) {
      // --- Percent persistence gating ---
      // If user is editing percent in TOP menu, do NOT let the selected motor's
      // bucket change in the captured persisted struct. This prevents saves
      // while the stick is moving/springing back.
      bool editingSelectedPercent =
        (_s.focus == FOCUS_MOTOR_TOP) && _s.liveAdjust && (i == sel);

      if (editingSelectedPercent) {
        // freeze at last seen bucket until the user returns to neutral
        p.percent10[i] = _lastSeen.percent10[i];
      } else {
        p.percent10[i] = rounded10_from_double(_s.percents[i]);
      }

      p.directions[i] = clampDir(_s.directions[i]);
      p.modes[i]      = clampMode((uint8_t)_s.modes[i]);
    }
  }

  void apply(const Persisted &p) {
    if (p.motor < MOTOR_COUNT) _s.motor = (UiMotor)p.motor;

    Focus f = (Focus)p.focus;
    if (f == FOCUS_RUN) f = FOCUS_MOTOR_TOP;
    _s.focus = f;

    for (size_t i = 0; i < MOTOR_COUNT; i++) {
      _s.percents[i]   = (double)clampPct10((int)p.percent10[i]);
      _s.directions[i] = clampDir(p.directions[i]);
      _s.modes[i]      = (MotorMode)clampMode(p.modes[i]);
    }
  }

  bool readBlob(Persisted &out) {
    const size_t len = _prefs.getBytesLength(KEY);
    if (len != sizeof(Persisted)) return false;

    const size_t got = _prefs.getBytes(KEY, &out, sizeof(Persisted));
    if (got != sizeof(Persisted)) return false;

    if (out.magic != MAGIC) return false;
    if (out.version != VERSION) return false;

    // basic sanity for percents
    for (size_t i = 0; i < MOTOR_COUNT; i++) {
      if (out.percent10[i] > 100) out.percent10[i] = 100;
      out.percent10[i] = clampPct10(out.percent10[i]);
      out.directions[i] = clampDir(out.directions[i]);
      out.modes[i] = clampMode(out.modes[i]);
    }

    return true;
  }

  void writeBlob(const Persisted &p) {
    _prefs.putBytes(KEY, &p, sizeof(Persisted));
  }
};

#endif
