#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Exact number entry (12-09): for values a list or a slider can't hit, like a
// 3.16666 : 1 gear ratio or kP 0.37. Click on a value opens it:
//
//   [Gear ratio            was 2.5]   yellow: what, and the value before
//        0 0 3 . 1 6 6 6 6            big digits, the chosen one inverted
//              ^                      with arrows over and under it
//   : 1                    [Zero]     unit; an extra action, if the page has one
//
//   left/right  choose a digit (sign, digits, extra cell)
//   up/down     roll that digit, with carry like an odometer; hold to repeat
//   click       OK (on the extra cell: do that instead)
//   long press  cancel
//
// The value is kept as a whole number of the last digit's units, so what you
// see is exactly what is stored (no float drift while rolling digits).
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include "TunerGfx.h"
#include <math.h>

using namespace TunerUi;

namespace {
  int64_t p10(int n) { int64_t v = 1; while (n-- > 0) v *= 10; return v; }
  constexpr int CW = 10;            // u8g2_font_10x20_mn cell width
  constexpr uint32_t REPEAT_DELAY_MS = 400, REPEAT_MS = 110;
}

void Tuner::numOpen(NumWhat what, uint8_t idx, const char *title, float value, float lo, float hi,
                    uint8_t ints, uint8_t decs, const char *unit, const char *extra) {
  NumEdit &n = _num;
  n.what = what; n.idx = idx; n.title = title; n.unit = unit; n.extra = extra;
  n.ints = ints; n.decs = decs;
  n.sign = lo < 0;
  const int64_t scale = p10(decs);
  n.min = (int64_t)llroundf(lo * scale);
  n.max = (int64_t)llroundf(hi * scale);
  const int64_t cap = p10(ints + decs) - 1;          // what the digits can show
  if (n.max > cap) n.max = cap;
  if (n.min < -cap) n.min = -cap;
  n.was = value;
  n.v = (int64_t)llround((double)value * scale);
  if (n.v > n.max) n.v = n.max;
  if (n.v < n.min) n.v = n.min;
  // Start on the first digit that matters (the leading nonzero one, or the
  // ones digit), so a small change is one push away.
  const int digits = ints + decs;
  int lead = ints - 1;
  for (int j = 0; j < digits; j++) {
    if ((llabs(n.v) / p10(digits - 1 - j)) % 10) { lead = j; break; }
  }
  n.cur = (uint8_t)((n.sign ? 1 : 0) + lead);
  n.back = _page;
  n.rep = 0;
  _page = NUM;
  _lastLR = _lastUD = true;
}

void Tuner::stepNum(const JoyDirs &d) {
  _running = false;
  NumEdit &n = _num;
  const int digits = n.ints + n.decs;
  const int cells = (n.sign ? 1 : 0) + digits + (n.extra ? 1 : 0);
  int e = lrEdge(d);
  if (e) { int c = n.cur + e; n.cur = (uint8_t)(c < 0 ? 0 : c >= cells ? cells - 1 : c); }

  // Up / down with repeat (faster the longer it's held).
  const int dir = d.up ? 1 : d.down ? -1 : 0;
  const uint32_t now = millis();
  int s = 0;
  if (!dir) n.rep = 0;
  else if (dir != n.rep) { n.rep = (int8_t)dir; n.repMs = now + REPEAT_DELAY_MS; n.repStart = now; s = dir; }
  else if ((int32_t)(now - n.repMs) >= 0) { n.repMs = now + (now - n.repStart > 1500 ? 60 : REPEAT_MS); s = dir; }
  if (s) {
    const int j = n.cur - (n.sign ? 1 : 0);          // digit index, -1 = sign
    if (j < 0) n.v = -n.v;
    else if (j < digits) n.v += s * p10(digits - 1 - j);
    if (n.v > n.max) n.v = n.max;
    if (n.v < n.min) n.v = n.min;
  }

  if (!clicked()) return;
  const bool onExtra = n.extra && n.cur == cells - 1;
  const float v = (float)((double)n.v / (double)p10(n.decs));
  _page = n.back;
  _lastLR = _lastUD = true;
  numApply(onExtra, v);
}

// What the value is for. onExtra: the page's extra action instead.
void Tuner::numApply(bool onExtra, float v) {
  NumEdit &n = _num;
  MotorSetup &m = _setup[_slot];
  switch (n.what) {
    case NUM_GAIN: {                    // PID page cell (applies at once)
      float *p = pidVal(n.idx);
      if (p && (v > 0 || (n.idx != PC_CRUISE && n.idx != PC_ACCEL))) { const float old = *p; *p = v; pidChanged(n.idx, old); message("Set"); }
      else message("Must be above 0");
      _pidAdj = false;
      break;
    }
    case NUM_LIMIT:
      message(writeLimit(v) == 0 ? "Limit written" : "Write failed");
      break;
    case NUM_RATIO:
      if (writeRatio(v) == 0) message("Ratio written");
      else message("Write failed");
      break;
    case NUM_TARGET: {
      MotorCfg &c = _cfg[_slot];
      if (onExtra) {                    // Position: zero the motor here
        if (Can::slotDeviceId(_slot) < 0) { message("No motor"); break; }
        c.target[POSITION] = 0.0f;
        _homed[_slot] = false;          // Points' home no longer holds
        message(Can::setPosition(_slot, 0.0f) == 0 ? "Zeroed here" : "Zero failed");
      } else {
        c.target[c.mode] = c.mode == DUTY ? v / 100.0f : v;
      }
      markDirty();
      break;
    }
    case NUM_SHOOT:
      _mcfg[_slot].shootRps = v;
      _dip = Stat(); _rec = Stat();
      markDirty();
      break;
    case NUM_STAGE_IN: {                // stage: motor-side teeth, then mechanism side
      GearCfg &g = _gear[_slot];
      if (v <= 0) {                     // 0 = remove the stage
        if (n.idx < g.n) {
          for (int i = n.idx; i + 1 < g.n; i++) { g.in[i] = g.in[i + 1]; g.out[i] = g.out[i + 1]; }
          g.n--;
          markDirty();
          message("Stage removed");
        }
        break;
      }
      _grTmpIn = v;
      static char t[16];
      snprintf(t, sizeof(t), "Stage %d out", n.idx + 1);
      const float o = n.idx < g.n ? g.out[n.idx] : 60.0f;
      numOpen(NUM_STAGE_OUT, n.idx, t, o, 1.0f, 999.99f, 3, 2, "teeth, mech side");
      break;
    }
    case NUM_STAGE_OUT: {
      GearCfg &g = _gear[_slot];
      const int i = n.idx < g.n ? n.idx : g.n;
      if (i >= 4) break;
      g.in[i] = _grTmpIn; g.out[i] = v;
      if (i == g.n) g.n++;
      markDirty();
      break;
    }
    case NUM_ARM_ANGLE:                 // the arm's stop, degrees from level
      ptShift(v / 360.0f - _pts[_slot].home);
      _pts[_slot].level = 0.0f;
      ptWizEnter(W_ENDS);
      break;
    case NUM_CC_ID:
      _pts[_slot].ccId = (uint8_t)lroundf(v);
      numOpen(NUM_CC_RATIO, 0, "CANcoder gear", _pts[_slot].ccRatio, 0.01f, 99.999f, 2, 3, ": 1  (on the pivot = 1)");
      break;
    case NUM_CC_RATIO:
      ptCancoderSetup(_pts[_slot].ccId, v);
      break;
  }
}

// ---------------------------------------------------------------------------
// Gear stages (12-09): the ratio as tooth counts, e.g. 12:60 then 18:36 =
// 10 : 1. Each stage is typed with the digit editor: motor-side teeth, then
// mechanism-side teeth (2 decimals, so a 5.23:1 planetary is 1 -> 5.23).
//   [12:60]   [18:36]      stages 1, 2
//   [+ stage] [ ]          stages 3, 4
//   = 10 : 1   motor 1     the product; what the motor has now
//   [Decimal] [Write]      type the ratio instead / write the product
// ---------------------------------------------------------------------------
float Tuner::gearTotal() const {
  const GearCfg &g = _gear[_slot];
  float r = 1.0f;
  for (int i = 0; i < g.n; i++) if (g.in[i] > 0) r *= g.out[i] / g.in[i];
  return r;
}

// Total motor : mechanism. With a remote CANcoder the motor splits it into
// RotorToSensor (motor : CANcoder) and SensorToMechanism (CANcoder : mech).
int Tuner::writeRatio(float total) {
  MotorSetup &m = _setup[_slot];
  int r;
  if (m.fbSrc == 1) r = writeCfgF(Kraken::Cfg::ROTOR_TO_SENSOR, total / fmaxf(m.s2m, 1e-3f));
  else {
    const float old = m.s2m;
    r = writeCfgF(Kraken::Cfg::SENSOR_TO_MECH, total);
    if (r == 0) { m.s2m = total; rescaleUnits(old / total); }   // positions are now in new units
  }
  if (r == 0) m.ratio = total;
  return r;
}

void Tuner::openGear() {
  _page = GEAR;
  _grRow = 0; _grCol = 0;
  _lastLR = _lastUD = true;
}

void Tuner::stepGear(const JoyDirs &d) {
  _running = false;
  GearCfg &g = _gear[_slot];
  udMove(d, _grRow, 3);
  int e = lrEdge(d);
  if (e) _grCol = e > 0 ? 1 : 0;
  if (!clicked()) return;
  if (_grRow < 2) {
    int i = _grRow * 2 + _grCol;
    if (i > g.n) i = g.n;                // an empty cell = the next stage
    if (i >= 4) { message("4 stages max"); return; }
    static char t[16];
    snprintf(t, sizeof(t), "Stage %d in", i + 1);
    numOpen(NUM_STAGE_IN, (uint8_t)i, t, i < g.n ? g.in[i] : 12.0f, 0.0f, 999.99f, 3, 2,
            i < g.n ? "motor side, 0 = remove" : "teeth, motor side");
    return;
  }
  const MotorSetup &m = _setup[_slot];
  if (!(m.dev >= 0 && m.dev == Can::slotDeviceId(_slot))) { message("Settings not read"); return; }
  if (_grCol == 0) {
    numOpen(NUM_RATIO, 0, "Gear ratio", m.ratio, 0.001f, 999.99999f, 3, 5, ": 1");
    return;
  }
  if (!g.n) { message("Add a stage first"); return; }
  const float r = gearTotal();
  char b[24];
  if (writeRatio(r) == 0) { snprintf(b, sizeof(b), "Ratio %.5g written", r); _page = SETUP; }
  else snprintf(b, sizeof(b), "Write failed");
  message(b);
}

void Tuner::gearHeader(U8G2 &d) {
  char b[20];
  snprintf(b, sizeof(b), "now %.5g", _setup[_slot].ratio);
  gfxHeader(d, "Gear stages", b);
}

void Tuner::drawGear(U8G2 &d) {
  const GearCfg &g = _gear[_slot];
  char lab[4][14];
  const char *L[4];
  for (int i = 0; i < 4; i++) {
    if (i < g.n) {
      char a[8], b[8];
      snprintf(a, sizeof(a), "%g", roundf(g.in[i] * 100) / 100);
      snprintf(b, sizeof(b), "%g", roundf(g.out[i] * 100) / 100);
      snprintf(lab[i], sizeof(lab[i]), "%s : %s", a, b);
    } else snprintf(lab[i], sizeof(lab[i]), "%s", i == g.n ? "+ stage" : "");
    L[i] = lab[i];
  }
  cells(d, 0, L, 2, _grCol, _grRow == 0);
  cells(d, 1, L + 2, 2, _grCol, _grRow == 1);
  char t[28];
  if (g.n) snprintf(t, sizeof(t), "= %.5g : 1  motor:mech", gearTotal());
  else snprintf(t, sizeof(t), "teeth: motor side : mech");
  textRow(d, 2, t);
  static const char *const A[2] = {"Decimal", "Write"};
  cells(d, 3, A, 2, _grCol, _grRow == 2);
}

void Tuner::numHeader(U8G2 &d) {
  char r[20];
  snprintf(r, sizeof(r), "was %.6g", _num.was);
  gfxHeader(d, _num.title, r);
}

void Tuner::drawNum(U8G2 &d) {
  const NumEdit &n = _num;
  const int digits = n.ints + n.decs;
  // The text: sign, digits (leading zeros shown: it is an odometer), point.
  char t[24]; int k = 0;
  if (n.sign) t[k++] = n.v < 0 ? '-' : '+';
  const int64_t a = llabs(n.v);
  int cellOf[24]; int cell = n.sign ? 1 : 0;
  for (int j = 0; j < digits; j++) {
    if (j == n.ints) t[k++] = '.';
    cellOf[k] = cell++;
    t[k++] = (char)('0' + (a / p10(digits - 1 - j)) % 10);
  }
  if (n.sign) cellOf[0] = 0;
  t[k] = 0;
  const int extraW = n.extra ? d.getStrWidth(n.extra) + 8 : 0;
  int x0 = (128 - k * CW) / 2;
  if (x0 < 0) x0 = 0;
  const int yBase = 42, yTop = 24;
  d.setFont(u8g2_font_10x20_mn);
  for (int i = 0; i < k; i++) {
    const int x = x0 + i * CW;
    const bool isDot = t[i] == '.';
    const bool sel = !isDot && cellOf[i] == n.cur;
    char c[2] = {t[i], 0};
    if (sel) {
      d.setDrawColor(1);
      d.drawBox(x, yTop, CW, 20);
      d.setDrawColor(0);
      d.drawStr(x, yBase, c);
      d.setDrawColor(1);
      d.drawTriangle(x + 1, 21, x + CW - 2, 21, x + CW / 2 - 1, 17);   // up
      d.drawTriangle(x + 1, 46, x + CW - 2, 46, x + CW / 2 - 1, 50);   // down
    } else {
      d.drawStr(x, yBase, c);
    }
  }
  d.setFont(uiFont());
  // Unit (left) and the extra action (right).
  if (n.unit) d.drawStr(2, 62, n.unit);
  if (n.extra) {
    const bool sel = n.cur == (n.sign ? 1 : 0) + digits;
    const int x = 127 - extraW;
    if (sel) { d.drawRBox(x, 51, extraW, 13, 3); d.setDrawColor(0); }
    else d.drawRFrame(x, 51, extraW, 13, 3);
    d.drawStr(x + 4, 61, n.extra);
    d.setDrawColor(1);
  } else if (!n.unit || d.getStrWidth(n.unit) + d.getStrWidth("click OK") + 10 < 128) {
    drawRight(d, 126, 62, "click OK");
  }
}

#endif // MOTOR_BUS_CAN
