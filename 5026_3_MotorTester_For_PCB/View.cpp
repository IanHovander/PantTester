#include "View.h"
#include <Wire.h>
#include "uiAssets.h"
#include "uiState.h"
#include <math.h>

// Local arrow bitmaps
static const unsigned char small_up_arrow[]    = {0x18,0x3c,0x7e,0xff};
static const unsigned char large_up_arrow[]   = {0xc0,0x00,0xc0,0x00,0xf0,0x03,0xf0,0x03,0xfc,0x0f,0xfc,0x0f,0xff,0x3f,0xff,0x3f};
static const unsigned char small_down_arrow[]  = {0xff,0x7e,0x3c,0x18};

// ----------------------------
// Small helpers local to the view
// ----------------------------
static char* formatInt(int num) {
  static char buffer[8];
  snprintf(buffer, sizeof(buffer), "%d", num);
  return buffer;
}

static char* formatPercent(int num) {
  static char buffer[8];
  snprintf(buffer, sizeof(buffer), "%d", num);
  return buffer;
}

// Column geometry (matches your original)
static inline int colX(UiMotor m) {
  switch (m) {
    case M1: return 1;
    case M2: return 43;
    case M3: return 85;
    default: return 43;
  }
}

static inline int rounded10(double p) {
  int r = (int)(10.0 * round(p / 10.0));
  if (r < 0) r = 0;
  if (r > 100) r = 100;
  return r;
}

// tweak this if you want 1px left/right without hunting through code
static constexpr int PCT_X_OFFSET = 10;

View::View(const UiState &state, int sclPin, int sdaPin)
  : _display(U8G2_R0, U8X8_PIN_NONE, sclPin, sdaPin),  // clock=SCL, data=SDA
    _state(state),
    _imageIndex(0),
    _prevRunActive(false)
{
  for (int i = 0; i < (int)MOTOR_COUNT; i++) {
    _dispRounded[i] = rounded10(_state.percents[i]);
    _dispChangeStreak[i] = 0;
  }
}

static bool i2cAcks(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void View::begin() {
  _display.begin();              // also starts Wire on our SDA/SCL pins

  // Bring-up self-test: is anything answering on the OLED bus?
  if (i2cAcks(0x3C)) {
    _oledAddr = 0x3C;
  } else if (i2cAcks(0x3D)) {    // some modules ship strapped to 0x3D
    _oledAddr = 0x3D;
    _display.setI2CAddress(0x3D << 1);
    _display.begin();            // re-init at the right address
  }
  Serial.printf("OLED: %s (0x%02X)\n", _oledAddr ? "found" : "NOT FOUND", _oledAddr);

  _display.setBusClock(400000);
  _display.setFont(silom_9px);

  // Splash: if this shows and then the screen goes blank/frozen, the OLED is
  // fine and the firmware is stalling later in setup().
  showMessage("MotorTester", "starting...");
}

void View::step() {
  drawStep();
}

void View::showCalibration(int xMin, int xMax, int yMin, int yMax) {
  _display.clearBuffer();
  _display.setDrawColor(1);
  _display.setFont(silom_9px);
  _display.drawStr(2, 12, "CALIBRATE");
  _display.setFont(silom_8px);
  _display.drawStr(2, 26, "Sweep stick fully,");
  _display.drawStr(2, 37, "then click.");

  char line[24];
  snprintf(line, sizeof(line), "X %4d-%4d", xMin, xMax);
  _display.drawStr(2, 51, line);
  snprintf(line, sizeof(line), "Y %4d-%4d", yMin, yMax);
  _display.drawStr(2, 62, line);

  _display.sendBuffer();
}

void View::showCalMenu(int sel) {
  _display.clearBuffer();
  _display.setDrawColor(1);
  _display.setFont(silom_9px);
  _display.drawStr(2, 11, "CALIBRATE");

  _display.setFont(silom_8px);
  const char *items[3] = { "Exit", "Joystick range", "Voltage (12V)" };
  for (int i = 0; i < 3; i++) {
    int y = 26 + i * 12;
    if (i == sel) _display.drawStr(2, y, ">");
    _display.drawStr(12, y, items[i]);
  }
  _display.sendBuffer();
}

void View::showVoltageCal(double voltsNow) {
  _display.clearBuffer();
  _display.setDrawColor(1);
  _display.setFont(silom_9px);
  _display.drawStr(2, 11, "VOLTAGE CAL");

  _display.setFont(silom_8px);
  _display.drawStr(2, 26, "Apply 12V,");
  _display.drawStr(2, 37, "then click.");

  char line[24];
  snprintf(line, sizeof(line), "reads %.1f V", voltsNow);
  _display.drawStr(2, 51, line);
  _display.drawStr(2, 62, "-> sets 12.0 V");

  _display.sendBuffer();
}

void View::showMessage(const char *line1, const char *line2) {
  _display.clearBuffer();
  _display.setDrawColor(1);
  _display.setFont(silom_9px);
  if (line1) _display.drawStr(2, 28, line1);
  if (line2) _display.drawStr(2, 44, line2);
  _display.sendBuffer();
}

// ----------------------------
// Widgets that match your original placements
// ----------------------------
static void drawOffWidget(U8G2 &d, int x0, bool inverted) {
  int base = x0 + 4;

  d.setDrawColor(inverted ? 2 : 1);
  d.drawBox(base,      35, 3,  17);
  d.drawBox(base,      32, 34, 3);
  d.drawBox(base,      52, 31, 3);
  d.drawBox(base + 31, 35, 3,  20);

  d.setFont(silom_11px);
  d.setDrawColor(inverted ? 2 : 1);
  d.drawStr(x0 + 9, 49, "OFF ");
}

static void drawRingAndPercent(U8G2 &d,
                               int x0,
                               const unsigned char* frame,
                               bool inverted,
                               int percentOutput)
{
  d.setDrawColor(inverted ? 2 : 1);
  d.drawXBM(x0 + 1, 29, 40, 29, frame);

  d.setFont(silom_11px);
  d.setDrawColor(inverted ? 2 : 1);

  int digitOffset = 0;
  if(percentOutput > -10 && percentOutput < 10) {
    digitOffset += 4;
  }
  if (percentOutput > -100 && percentOutput < 100) {
    digitOffset += 4;
  }

  if (percentOutput >= 10 && percentOutput < 20) {
    digitOffset += 2;
  }
  if (percentOutput >= 60 && percentOutput < 70) {
    digitOffset += 1;
  }
  if (percentOutput >= 90 && percentOutput < 100) {
    digitOffset -= 1;
  }

  d.drawStr(x0 + PCT_X_OFFSET + digitOffset, 49, formatPercent(percentOutput));
}

static void drawSelectorLabel(U8G2 &d, int x0, bool inverted, MotorMode mode) {
  const char* txt = "Coast";
  if (mode == MODE_BRAKE) txt = "Brake";
  else if (mode == MODE_OFF) txt = "OFF";

  d.setFont(silom_9px);
  d.setDrawColor(inverted ? 2 : 1);
  d.drawStr(x0 + 5, 51, txt);
}

static void drawMotorLabel(U8G2 &d, UiMotor m, bool inverted) {
  d.setFont(silom_9px);
  d.setDrawColor(inverted ? 2 : 1);
  if (m == M1) d.drawStr(16, 29, "M1");
  if (m == M2) d.drawStr(58, 29, "M2");
  if (m == M3) d.drawStr(100, 29, "M3");
}

static void drawArrows(U8G2 &d, int x0, bool inverted, bool showUp, bool showDown) {
  const int ax = x0 + 17;
  d.setDrawColor(inverted ? 2 : 1);
  if (showUp)   d.drawXBM(ax, 33, 8, 4, small_up_arrow);
  if (showDown) d.drawXBM(ax, 57, 8, 4, small_down_arrow);
}

void View::drawStep() {
  static constexpr int STATIC_FRAME_IDX = 15;

  // animate if EITHER mechanism says "run"
  const bool runActive = (_state.motorActive || (_state.focus == FOCUS_RUN));

  if (runActive) {
    if (!_prevRunActive) _imageIndex = STATIC_FRAME_IDX;
    else _imageIndex++;
  }
  _prevRunActive = runActive;

  auto frameFor = [&](int dir, bool animate) -> const unsigned char* {
    const bool isCw = (dir == 1);
    if (!animate) {
      return isCw ? loop_cw_frames[STATIC_FRAME_IDX] : loop_ccw_frames[STATIC_FRAME_IDX];
    }
    return isCw
      ? loop_cw_frames[_imageIndex % loop_cw_frames_LEN]
      : loop_ccw_frames[_imageIndex % loop_ccw_frames_LEN];
  };

  _display.clearBuffer();
  _display.setFontMode(1);
  _display.setBitmapMode(1);

  // ----------------------------
  // Run highlight (filled bar only) — includes battery region
  // ----------------------------
  const bool runSelected = (_state.focus == FOCUS_RUN);
  if (runSelected) {
    _display.setDrawColor(1);
    _display.drawBox(1, 0, 126, 16);
  }

  // Header text + icon (original positions)
  _display.setFont(silom_9px);
  _display.setDrawColor(runSelected ? 2 : 1);
  _display.drawStr(46, 13, "Run");
  _display.drawXBM(69, 5, 14, 8, large_up_arrow);

  // Battery (drawn after bar so it inverts under Run highlight)
  _display.setDrawColor(runSelected ? 2 : 1);
  _display.drawXBM(102, 1, 24, 16, battery_icon);
  _display.setFont(silom_8px);
  _display.drawStr(118, 13, "V");
  int voltLocation = 107;
  if (_state.batteryVolts < 10) voltLocation += 6;
  _display.drawStr(voltLocation, 13, formatInt(_state.batteryVolts));

  // ----------------------------
  // Motor column highlight (filled column only)
  // ----------------------------
  const bool canHighlightColumns = (_state.focus != FOCUS_RUN);
  if (canHighlightColumns) {
    _display.setDrawColor(1);
    _display.drawBox(colX(_state.motor), 16, 42, 48);
  }

  // ----------------------------
  // Draw columns
  // ----------------------------
  for (int i = 0; i < (int)MOTOR_COUNT; i++) {
    UiMotor m = (UiMotor)i;
    const size_t mi = (size_t)m;
    const int x0 = colX(m);

    const bool selectedCol = canHighlightColumns && (_state.motor == m);
    const bool inverted    = selectedCol;

    drawMotorLabel(_display, m, inverted);

    const bool selectedBottom =
      (_state.focus == FOCUS_MOTOR_BOTTOM) && selectedCol;

    if (selectedBottom) drawArrows(_display, x0, inverted, true, false);
    else               drawArrows(_display, x0, inverted, false, true);

    if (selectedBottom) {
      drawSelectorLabel(_display, x0, inverted, _state.modes[mi]);
      continue;
    }

    // Top display
    if (_state.modes[mi] == MODE_OFF) {
      drawOffWidget(_display, x0, inverted);
    } else {
      // Always rounded-to-10 on screen
      const int newRounded = rounded10(_state.percents[mi]);

      // - Selected motor: NEVER stabilized (feels immediate while adjusting)
      // - Non-selected motors: 2-frame stabilizer to kill rare flicker
      int shown = newRounded;

      if (!selectedCol) {
        if (newRounded != _dispRounded[mi]) {
          _dispChangeStreak[mi]++;
          if (_dispChangeStreak[mi] >= 2) {
            _dispRounded[mi] = newRounded;
            _dispChangeStreak[mi] = 0;
          }
        } else {
          _dispChangeStreak[mi] = 0;
        }
        shown = _dispRounded[mi];
      } else {
        _dispRounded[mi] = newRounded;
        _dispChangeStreak[mi] = 0;
      }

      // Animate only while running AND not OFF
      const bool animateThisMotor = runActive && (_state.modes[mi] != MODE_OFF);

      const unsigned char* frame = frameFor(_state.directions[mi], animateThisMotor);
      drawRingAndPercent(_display, x0, frame, inverted, shown);
    }
  }

  _display.sendBuffer();
}
