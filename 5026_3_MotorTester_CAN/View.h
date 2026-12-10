#ifndef UI_VIEW_H
#define UI_VIEW_H

#include <Arduino.h>
#include <U8g2lib.h>
#include "uiState.h"

class Tuner;

class View {
public:
  // sclPin / sdaPin: I2C pins for the OLED (the C3 wiring is SCL=4, SDA=5).
  View(const UiState &state, int sclPin, int sdaPin);

  void begin();
  void step();

  // CAN builds: when the Tuner is open, it draws the whole screen instead.
  void attachTuner(Tuner *t) { _tuner = t; }

  // Dev/test: after the next frame is drawn, print it on Serial as
  // "#fb <page> <256 hex chars>" lines (8 pages of 128 bytes, SSD1306 layout).
  void requestFrameDump() { _dumpReq = true; }

  // 7-bit I2C address the OLED answers on (0x3C / 0x3D), or 0 if it isn't
  // there right now. The OLED is hot-swappable: it's re-checked every 100 ms
  // (50 ms while missing) and re-initialized automatically when it's plugged back in.
  uint8_t oledAddress() const { return _oledAddr; }

  // Boot-time calibration screens (driven by the calibration routine).
  void showCalibration(int xMin, int xMax, int yMin, int yMax);
  void showCalMenu(int sel);              // sel: 0=Joystick, 1=Voltage, 2=Exit
  void showVoltageCal(double voltsNow);
  void showMessage(const char *line1, const char *line2);

private:
  U8G2_SSD1306_128X64_NONAME_F_HW_I2C _display;
  const UiState &_state;
  Tuner *_tuner = nullptr;
  volatile bool _dumpReq = false;
  void dumpFrame();

  uint8_t  _oledAddr = 0;
  int      _sclPin;
  int      _sdaPin;
  uint32_t _lastOledCheckMs = 0;
  uint8_t  _oledMisses = 0;
  uint8_t  _oledHits = 0;

  uint8_t detectOled(int tries, uint8_t &err);   // returns address found, or 0
  void startDisplay();
  bool checkOled();     // hot-swap: notice unplug / replug; true if OLED present

  uint32_t _imageIndex;
  bool     _prevRunActive;

  // Display-stabilized rounded percent (used ONLY for non-selected columns)
  int      _dispRounded[MOTOR_COUNT];
  uint8_t  _dispChangeStreak[MOTOR_COUNT];

  void drawStep();
};

#endif
