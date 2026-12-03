#ifndef JOYSTICK_CAL_H
#define JOYSTICK_CAL_H

#include <Arduino.h>
#include <Preferences.h>

// Per-board calibration (joystick travel + battery-voltage scale), in NVS.
//  - xMin/xMax/yMin/yMax: the stick's real ADC travel, captured by the boot-time
//    sweep. Same "processed" space the Joystick uses (X = raw analogRead(VRX);
//    Y = 4095 - analogRead(VRY) so small = up, large = down).
//  - xCenter/yCenter: resting position, re-captured fresh every boot (NOT
//    persisted) so per-board center offset and drift are handled automatically.
//  - voltScale: multiplies the interpreted battery voltage so a known 12V supply
//    reads exactly 12.0V. 1.0 = uncalibrated (raw lookup table).
//  - loaded: was a calibration already present in flash when we loaded? (false
//    on a virgin board => the boot sweep also auto-captures the 12V scale.)
struct JoystickCal {
  int xMin = 300, xMax = 3800;
  int yMin = 300, yMax = 3800;

  int xCenter = 2048;
  int yCenter = 2048;

  double voltScale = 1.0;

  bool loaded = false;

  void begin() { _prefs.begin("joy_cal", false); }

  void load() {
    loaded    = _prefs.isKey("xmin");   // any saved calibration present?
    xMin      = _prefs.getInt("xmin", xMin);
    xMax      = _prefs.getInt("xmax", xMax);
    yMin      = _prefs.getInt("ymin", yMin);
    yMax      = _prefs.getInt("ymax", yMax);
    voltScale = _prefs.getFloat("vscale", (float)voltScale);
  }

  void save() {
    _prefs.putInt("xmin", xMin);
    _prefs.putInt("xmax", xMax);
    _prefs.putInt("ymin", yMin);
    _prefs.putInt("ymax", yMax);
    _prefs.putFloat("vscale", (float)voltScale);
    loaded = true;
  }

private:
  Preferences _prefs;
};

#endif
