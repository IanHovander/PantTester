#ifndef UI_VIEW_H
#define UI_VIEW_H

#include <Arduino.h>
#include <U8g2lib.h>
#include "uiState.h"

class View {
public:
  // sclPin / sdaPin: I2C pins for the OLED (the C3 wiring is SCL=4, SDA=5).
  View(const UiState &state, int sclPin, int sdaPin);

  void begin();
  void step();

  // 7-bit I2C address the OLED answered on at begin() (0x3C / 0x3D),
  // or 0 if nothing ACKed on SDA/SCL (wiring, power, solder, or bad module).
  uint8_t oledAddress() const { return _oledAddr; }

  // Boot-time calibration screens (driven by the calibration routine).
  void showCalibration(int xMin, int xMax, int yMin, int yMax);
  void showCalMenu(int sel);              // sel: 0=Joystick, 1=Voltage, 2=Exit
  void showVoltageCal(double voltsNow);
  void showMessage(const char *line1, const char *line2);

private:
  U8G2_SSD1306_128X64_NONAME_F_HW_I2C _display;
  const UiState &_state;

  uint8_t  _oledAddr = 0;

  uint32_t _imageIndex;
  bool     _prevRunActive;

  // Display-stabilized rounded percent (used ONLY for non-selected columns)
  int      _dispRounded[MOTOR_COUNT];
  uint8_t  _dispChangeStreak[MOTOR_COUNT];

  void drawStep();
};

#endif
