#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Bring-up, part 1: the motor. One screen per step: rows 0-1 say what to do,
// row 2 shows or edits a value, row 3 holds the answers. Every answer writes
// to the motor at once, so stopping halfway still leaves it better.
//   Identify > Reset > Links > Safe limits > Gear ratio > Check ratio >
//   Direction > Kind
// Kind hands over: "Go to spots" continues in the Points wizard (zero, ends,
// points, model, profile, Auto at rising speeds); "Spin at speed" opens the
// velocity auto-tune.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include <math.h>

using namespace TunerUi;

namespace {
  const char *const TITLES[] = {"Identify", "Reset", "Links", "Safe limits", "Gear ratio", "Check ratio",
                                "Direction", "What is it?"};
  const char *const PROMPT[][2] = {
    {"Blinking: this one?", "Give it its own ID:"},
    {"Factory reset clears", "old configs (or skip)."},
    {"Motors geared to this", "one: link them here."},
    {"Low power while you", "bring it up:"},
    {"Motor turns for one", "mechanism turn:"},
    {"Turn it 1 mech turn", "by hand. Shows ~1?"},
    {"Hold ^ = +1 V.", "Did it go up / fwd?"},
    {"What does it do?", ""},
  };
  constexpr float JOG_V = 1.0f;
  constexpr float AMPS[] = {10, 20, 30, 40, 60, 80, 120};
  constexpr int AMPS_N = sizeof(AMPS) / sizeof(AMPS[0]);

  bool editsRow2(uint8_t s) {
    return s == Tuner::G_ID || s == Tuner::G_LINKS || s == Tuner::G_LIMIT || s == Tuner::G_RATIO;
  }
  int cellCount(uint8_t s) {
    switch (s) {
      case Tuner::G_ID: case Tuner::G_RESET: case Tuner::G_CHECK: case Tuner::G_DIR: case Tuner::G_KIND: return 2;
      default: return 1;
    }
  }
  const char *const *cellLabels(uint8_t s) {
    static const char *const L[][2] = {
      {"Set ID", "Next >"}, {"Reset", "Skip >"}, {"Next >", ""}, {"Apply >", ""}, {"Apply >", ""},
      {"Yes >", "No: ratio"}, {"Yes >", "No: invert"}, {"Go to spots", "Spin speed"}};
    return L[s];
  }
  void others(uint8_t slot, int &a, int &b) { a = slot == 0 ? 1 : 0; b = slot == 2 ? 1 : 2; }
}

void Tuner::openGuide() {
  if (Can::slotDeviceId(_slot) < 0) { message("No motor on bus"); return; }
  loadSetup(true);
  _page = GUIDE;
  _lastUD = _lastLR = true;
  guideEnter(G_ID);
}

void Tuner::guideEnter(uint8_t step) {
  _gStep = step;
  _gSel = editsRow2(step) ? 2 : 3;
  _gCol = 0;
  _gDir = 0;
  _running = false;
  _gPos0 = Can::slotPosition(_slot);
  const MotorSetup &m = _setup[_slot];
  const int dev = Can::slotDeviceId(_slot);
  switch (step) {
    case G_ID:    _gVal = dev; if (dev >= 0) Can::blink(dev); break;
    case G_LIMIT:   // bring-up power: at most 3 V and 30 A (lower kept)
      _gVal = (m.dev >= 0 && m.limitV < 3.0f) ? m.limitV : 3.0f;
      _gAmps = (m.dev >= 0 && m.stator > 0 && m.stator < 30.0f) ? m.stator : 30.0f;
      break;
    case G_RATIO: _gVal = m.dev >= 0 ? m.ratio : 1.0f; break;
    default: break;
  }
}

void Tuner::stepGuide(const JoyDirs &d) {
  const int dev = Can::slotDeviceId(_slot);
  const uint32_t now = millis();
  MotorSetup &m = _setup[_slot];
  if (dev < 0) { _running = false; _gDir = 0; return; }

  // ---- Direction: +1 V while up is held ----
  if (_gStep == G_DIR) {
    const int dir = (!_j.buttonHeld() && _j.neutralSeen() && d.up) ? 1 : 0;
    if (dir != _gDir) { _gDir = (int8_t)dir; _gHeldMs = now; }
    _running = _gDir != 0;
    _gCtl = Can::Ctl::Voltage; _gPid = 0; _gCmd = _gDir * JOG_V;
  } else {
    _running = false;
    _gDir = 0;
    if (editsRow2(_gStep)) { uint8_t r = _gSel - 2; udMove(d, r, 2); _gSel = r + 2; }
  }

  // ---- left/right ----
  if (_gSel == 2) {
    if (_gStep == G_LINKS) {                         // the chosen slot follows this one: off / same / opposite
      _repDir = 0;
      const int e = lrEdge(d);
      if (e) {
        int a, b; others(_slot, a, b);
        const int o = _gCol ? b : a;
        if (Can::followerOf(_slot) >= 0) message("This one follows: Setup", 2000);
        else {
          bool opp = false;
          const int st = Can::followerOf(o, &opp) == _slot ? (opp ? 2 : 1) : 0;
          const int nx = (st + e + 3) % 3;
          Can::setFollower(o, nx ? _slot : -1, nx == 2);
        }
      }
    } else {
      const int s = repeatStep();
      if (s && _gStep == G_ID) { int v = (int)_gVal + s; _gVal = v < 0 ? 0 : v > 62 ? 62 : v; }
      if (s && _gStep == G_LIMIT) {
        if (_gCol == 0) _gVal = listStep(LIMITS, LIMITS_N - 1, _gVal, s);   // no "none" here
        else _gAmps = listStep(AMPS, AMPS_N, _gAmps, s);
      }
      if (s && _gStep == G_RATIO) _gVal = listStep(RATIOS, RATIOS_N, _gVal, s);
    }
  } else {
    _repDir = 0;
    const int e = lrEdge(d);
    if (e) { int c = _gCol + e, n = cellCount(_gStep); _gCol = (uint8_t)(c < 0 ? 0 : c >= n ? n - 1 : c); }
  }

  if (!clicked()) return;
  if (_gSel == 2 && (_gStep == G_LINKS || _gStep == G_LIMIT)) { _gCol ^= 1; return; }   // the other value
  const int col = _gSel == 2 ? 0 : _gCol;   // a click on the edited row = first answer
  switch (_gStep) {
    case G_ID:
      if (col == 1) { guideEnter(G_RESET); break; }
      if ((int)_gVal == dev) { message("Keeps its ID"); guideEnter(G_RESET); break; }
      {
        int r = Can::setDeviceId(dev, (int)_gVal);
        if (r == 0) { for (int i = 0; i < 3; i++) _setup[i].dev = _setup[i].tried = -1;
                      loadSetup(true); message("ID set"); guideEnter(G_RESET); }
        else message(r == -6 ? "ID taken on bus" : "ID change failed");
      }
      break;
    case G_RESET:
      if (col == 1) { guideEnter(G_LINKS); break; }
      if (Can::factoryDefault(dev) == 0) {
        m.dev = m.tried = -1;
        _gainsDev[_slot][0] = _gainsDev[_slot][1] = -1;
        message("Factory reset done");
        loadSetup(true);
        guideEnter(G_LINKS);
      } else message("Reset failed");
      break;
    case G_LINKS:
      guideEnter(G_LIMIT);
      break;
    case G_LIMIT:
      if (writeLimit(_gVal) != 0 || writeStator(_gAmps) != 0) { message("Write failed"); break; }
      guideEnter(G_RATIO);
      break;
    case G_RATIO:
      if (writeRatio(_gVal) == 0) guideEnter(G_CHECK);   // rescales points / gains to the new unit
      else message("Write failed");
      break;
    case G_CHECK:
      guideEnter(col == 0 ? G_DIR : G_RATIO);
      break;
    case G_DIR:
      if (col == 0) { guideEnter(G_KIND); break; }
      if (writeCfgI(Kraken::Cfg::INVERTED, m.inverted ? 0 : 1) == 0) {
        m.inverted = !m.inverted;
        message("Inverted. Try again");
      } else message("Write failed");
      break;
    case G_KIND:
      save();
      if (col == 0) {                       // position: on to the Points wizard
        _cfg[_slot].mode = AB;
        markDirty();
        openPoints();
        ptWizStart();
      } else openAuto();                    // speed: the velocity auto-tune
      break;
  }
}

void Tuner::guideHeader(U8G2 &d) {
  char buf[24];
  if (Can::slotDeviceId(_slot) < 0) {
    snprintf(buf, sizeof(buf), "M%u motor lost", _slot + 1);
    d.drawStr(2, 11, buf);
    return;
  }
  snprintf(buf, sizeof(buf), "Motor %u/%u", _gStep + 1, (unsigned)G_COUNT);
  d.drawStr(2, 11, buf);
  drawRight(d, 126, 11, TITLES[_gStep]);
}

void Tuner::drawGuide(U8G2 &d) {
  char buf[28], a[12], b[12];
  const float pos = Can::slotPosition(_slot);
  textRow(d, 0, PROMPT[_gStep][0]);
  textRow(d, 1, PROMPT[_gStep][1]);
  const bool s2 = _gSel == 2;
  switch (_gStep) {
    case G_ID:    snprintf(buf, sizeof(buf), "%d", (int)_gVal); valueRow(d, 2, "CAN ID", buf, s2, true); break;
    case G_LINKS: {
      int o[2]; others(_slot, o[0], o[1]);
      char c[2][12];
      for (int i = 0; i < 2; i++) {
        bool opp = false;
        const int st = Can::followerOf(o[i], &opp) == _slot ? (opp ? 2 : 1) : 0;
        snprintf(c[i], sizeof(c[i]), s2 && _gCol == i ? "<M%d %s>" : "M%d %s", o[i] + 1, st == 2 ? "opp" : st ? "same" : "off");
      }
      snprintf(buf, sizeof(buf), "%s %s", c[0], c[1]);
      valueRow(d, 2, "", buf, s2, false);
      break;
    }
    case G_LIMIT:
      snprintf(a, sizeof(a), "%gV", _gVal); snprintf(b, sizeof(b), "%.0fA", _gAmps);
      if (s2) snprintf(buf, sizeof(buf), _gCol ? "%s <%s>" : "<%s> %s", a, b); else snprintf(buf, sizeof(buf), "%s %s", a, b);
      valueRow(d, 2, "Max", buf, s2, false);
      break;
    case G_RATIO: snprintf(buf, sizeof(buf), "%g : 1", _gVal); valueRow(d, 2, "Ratio", buf, s2, true); break;
    case G_CHECK: fmtNum(a, sizeof(a), pos - _gPos0); snprintf(buf, sizeof(buf), "%s turns", a);
                  valueRow(d, 2, "Moved", buf, false, false); break;
    case G_DIR:
      fmtNum(a, sizeof(a), pos); snprintf(buf, sizeof(buf), "%s turns", a);
      valueRow(d, 2, _running ? "RUN" : "Position", buf, false, false); break;
    case G_KIND: textRow(d, 2, "spots: elevator, arm..."); break;
    default: break;
  }
  cells(d, 3, cellLabels(_gStep), cellCount(_gStep), _gCol, _gSel == 3);
}

#endif // MOTOR_BUS_CAN
