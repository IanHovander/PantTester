#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Bring-up guide: the 5026 wiki's "How To Calibrate Mechanisms" steps, one
// screen each. Rows 0-1 say what to do, row 2 shows the live number (or the
// value being edited), row 3 holds the answers. Every answer writes to the
// motor at once, so stopping halfway still leaves it better than it was.
//
// Moving steps (direction, soft limits, kS, kV, kP) drive only while the
// stick is held up (or down), with the Tuner's usual 300 ms deadman.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include <math.h>

using namespace TunerUi;

namespace {
  const char *const TITLES[] = {"Identify", "Reset", "Limit", "Gear ratio", "Check ratio", "Zero",
                                "Direction", "Soft limits", "kS / kG", "kV", "kP", "Copy to code"};
  const char *const PROMPT[][2] = {
    {"Blinking: this one?", "Give it its own ID:"},
    {"Factory reset clears", "old configs (or skip)."},
    {"Max output while you", "bring it up:"},
    {"Motor turns for one", "mechanism turn:"},
    {"Turn it 1 mech turn", "by hand. Shows ~1?"},
    {"Move it to its zero", "spot (e.g. all down)."},
    {"Hold ^ = +1 V.", "Did it go up / fwd?"},
    {"Jog ^ v to each end", "and store it there."},
    {"From mid-travel hold ^", "(then v) till it moves."},
    {"Hold ^: runs at 3 V,", "needs free travel."},
    {"Hold ^: holds here.", "</>: kP x2 or /2."},
    {"", ""},
  };
  constexpr float JOG_V = 1.0f;
  constexpr float CREEP_V_PER_S = 0.2f;
  constexpr float KV_V = 3.0f;
  constexpr uint32_t KV_SETTLE_MS = 1000;

  bool editsRow2(uint8_t s) { return s == Tuner::G_ID || s == Tuner::G_LIMIT || s == Tuner::G_RATIO; }
  bool jogStep(uint8_t s) {
    return s == Tuner::G_DIR || s == Tuner::G_SOFT || s == Tuner::G_KS || s == Tuner::G_KV || s == Tuner::G_KP;
  }
  int cellCount(uint8_t s) {
    switch (s) {
      case Tuner::G_ID: case Tuner::G_RESET: case Tuner::G_CHECK: case Tuner::G_DIR:
      case Tuner::G_KS: case Tuner::G_KV: return 2;
      case Tuner::G_SOFT: return 3;
      default: return 1;
    }
  }
  const char *const *cellLabels(uint8_t s) {
    static const char *const L[][3] = {
      {"Set ID", "Next >", ""}, {"Reset", "Skip >", ""}, {"Apply >", "", ""}, {"Apply >", "", ""},
      {"Yes >", "No: ratio", ""}, {"Zero here >", "", ""}, {"Yes >", "No: invert", ""},
      {"Fwd", "Rev", "Next >"}, {"Save >", "Redo", ""}, {"Save >", "Skip", ""}, {"Save >", "", ""},
      {"Finish", "", ""}};
    return L[s];
  }
}

void Tuner::openGuide() {
  if (Can::slotDeviceId(_slot) < 0) { message("No motor on bus"); return; }
  loadSetup(true);
  _gKs = _cfg[_slot].gains[0][3];
  _gKv = _cfg[_slot].gains[0][4];
  _gKg = 0;
  _gKp = 0.02f;
  _gSoft[0] = _gSoft[1] = NAN;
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
    case G_LIMIT: _gVal = (m.dev >= 0 && m.limitV < 15.9f) ? m.limitV : 5.0f; break;
    case G_RATIO: _gVal = m.dev >= 0 ? m.ratio : 1.0f; break;
    case G_KS:    _gKsUp = _gKsDn = NAN; break;
    case G_KV:    _gVelSum = 0; _gVelN = 0; break;
    case G_KP:    writeGuideGains(); break;
    default: break;
  }
}

// kS/kV into the velocity slot (0), kP/kS/kV/kG into the position slot (1); kept
// in the Tuner's gains too so the home page shows and uses them.
void Tuner::writeGuideGains() {
  float *g0 = _cfg[_slot].gains[0], *g1 = _cfg[_slot].gains[1];
  g0[3] = _gKs; g0[4] = _gKv;
  g1[0] = _gKp; g1[3] = _gKs; g1[4] = _gKv;   // kV too: A<->B profiles feed velocity forward
  markDirty();
  save();                                       // measured: keep them even if power goes now
  const float s0[7] = {g0[0], g0[1], g0[2], _gKs, _gKv, 0, 0};
  const float s1[7] = {_gKp, g1[1], g1[2], _gKs, _gKv, 0, _gKg};
  int dev = Can::slotDeviceId(_slot);
  bool ok = Can::writeGains(_slot, 0, s0, 7) == 0 && Can::writeGains(_slot, 1, s1, 7) == 0;
  if (!ok) message("Gains write failed");
  _gainsDev[_slot][0] = _gainsDev[_slot][1] = ok ? (int8_t)dev : -1;
}

void Tuner::stepGuide(const JoyDirs &d) {
  const int dev = Can::slotDeviceId(_slot);
  const uint32_t now = millis();
  const float pos = Can::slotPosition(_slot), vel = Can::slotVelocity(_slot);
  MotorSetup &m = _setup[_slot];
  if (dev < 0) { _running = false; _gDir = 0; return; }

  // ---- stick: moving steps drive while held; others navigate rows 2/3 ----
  if (jogStep(_gStep)) {
    int dir = (!_j.buttonHeld() && _j.neutralSeen()) ? (d.up ? 1 : d.down ? -1 : 0) : 0;
    if (_gStep == G_DIR || _gStep == G_KV || _gStep == G_KP) dir = dir > 0 ? 1 : 0;   // up only
    if (dir != _gDir) {
      _gDir = (int8_t)dir;
      _gHeldMs = now;
      _gPos0 = pos;
      _gMoved = false;
      if (dir) { _gVelSum = 0; _gVelN = 0; }   // keep the last run's samples after release
    }
    _running = false;
    if (_gDir) {
      const float held = (now - _gHeldMs) / 1000.0f;
      const float lim = m.dev >= 0 ? m.limitV : 5.0f;
      _gCtl = Can::Ctl::Voltage; _gPid = 0; _running = true;
      switch (_gStep) {
        case G_DIR: case G_SOFT: _gCmd = _gDir * JOG_V; break;
        case G_KS:
          if (_gMoved) { _running = false; break; }
          _gRampV = fminf(CREEP_V_PER_S * held, lim);
          _gCmd = _gDir * _gRampV;
          if (fabsf(pos - _gPos0) > 0.01f || fabsf(vel) > 0.05f) {
            if (_gDir > 0) _gKsUp = _gRampV; else _gKsDn = _gRampV;
            _gMoved = true; _running = false;
          } else if (held > lim / CREEP_V_PER_S + 1.0f) {   // at the limit and still not moving
            message("No move: at an end?", 2500);
            _gMoved = true; _running = false;
          }
          break;
        case G_KV:
          _gCmd = fminf(KV_V, lim);
          if (_gMoved) break;                                // stopped early: keep what we had
          if (now - _gHeldMs > KV_SETTLE_MS) {
            const float avg = _gVelN ? _gVelSum / _gVelN : vel;
            if (vel < 0.05f || (_gVelN > 5 && vel < 0.7f * avg)) {   // hit a soft limit or a stop
              _gMoved = true;
              message(_gVelN > 10 ? "Stopped: kept speed" : "Stopped: free travel?", 2500);
              break;
            }
            _gVelSum += vel; _gVelN++;
            if (_gVelN > 10) _gKv = (_gCmd - _gKs - _gKg) / (_gVelSum / _gVelN);
          }
          break;
        case G_KP:
          _gCtl = Can::Ctl::Position; _gPid = 1; _gCmd = _gPos0;
          break;
      }
    }
  } else {
    _running = false;
    _gDir = 0;
    if (editsRow2(_gStep)) { uint8_t r = _gSel - 2; udMove(d, r, 2); _gSel = r + 2; }
  }

  // ---- left/right ----
  if (_gSel == 2) {
    int s = repeatStep();
    if (s && _gStep == G_ID) { int v = (int)_gVal + s; _gVal = v < 0 ? 0 : v > 62 ? 62 : v; }
    if (s && _gStep == G_LIMIT) _gVal = listStep(LIMITS, LIMITS_N - 1, _gVal, s);   // no "none" here
    if (s && _gStep == G_RATIO) _gVal = listStep(RATIOS, RATIOS_N, _gVal, s);
  } else {
    _repDir = 0;
    int e = lrEdge(d);
    if (e && _gStep == G_KP) {
      _gKp = e > 0 ? _gKp * 2.0f : _gKp * 0.5f;
      if (_gKp < 0.001f) _gKp = 0.001f;
      if (_gKp > 500.0f) _gKp = 500.0f;
      writeGuideGains();
    } else if (e) {
      int c = _gCol + e, n = cellCount(_gStep);
      _gCol = (uint8_t)(c < 0 ? 0 : c >= n ? n - 1 : c);
    }
  }

  if (!clicked()) return;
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
      if (col == 1) { guideEnter(G_LIMIT); break; }
      if (Can::factoryDefault(dev) == 0) {
        m.dev = m.tried = -1;
        _gainsDev[_slot][0] = _gainsDev[_slot][1] = -1;
        message("Factory reset done");
        loadSetup(true);   // re-reads and puts the 5 V limit back
        guideEnter(G_LIMIT);
      } else {
        message("Reset failed");
      }
      break;
    case G_LIMIT:
      if (writeLimit(_gVal) == 0) guideEnter(G_RATIO); else message("Write failed");
      break;
    case G_RATIO:
      if (writeCfgF(Kraken::Cfg::SENSOR_TO_MECH, _gVal) == 0) { m.ratio = _gVal; guideEnter(G_CHECK); }
      else message("Write failed");
      break;
    case G_CHECK:
      guideEnter(col == 0 ? G_ZERO : G_RATIO);
      break;
    case G_ZERO:
      if (Can::setPosition(_slot, 0.0f) == 0) guideEnter(G_DIR); else message("Zero failed");
      break;
    case G_DIR:
      if (col == 0) { guideEnter(G_SOFT); break; }
      if (writeCfgI(Kraken::Cfg::INVERTED, m.inverted ? 0 : 1) == 0) {
        m.inverted = !m.inverted;
        message("Inverted. Try again");
      } else {
        message("Write failed");
      }
      break;
    case G_SOFT:
      if (col < 2) { _gSoft[col] = pos; break; }
      if (isnan(_gSoft[0]) && isnan(_gSoft[1])) { guideEnter(G_KS); break; }   // skipped
      if (isnan(_gSoft[0]) || isnan(_gSoft[1]) || _gSoft[0] <= _gSoft[1]) { message("Need Fwd above Rev"); break; }
      {
        const float margin = 0.03f * (_gSoft[0] - _gSoft[1]);   // stop just inside each end
        Can::ConfigParam p[4] = {Can::cfgFloat(Kraken::Cfg::FWD_SOFT_TH, _gSoft[0] - margin),
                                 Can::cfgFloat(Kraken::Cfg::REV_SOFT_TH, _gSoft[1] + margin),
                                 Can::cfgInt(Kraken::Cfg::FWD_SOFT_EN, 1), Can::cfgInt(Kraken::Cfg::REV_SOFT_EN, 1)};
        if (Can::configWrite(_slot, p, 4) == 0) { message("Soft limits on"); guideEnter(G_KS); }
        else message("Write failed");
      }
      break;
    case G_KS:
      if (col == 1) { _gKsUp = _gKsDn = NAN; break; }
      if (isnan(_gKsUp) && isnan(_gKsDn)) { message("Hold ^ first"); break; }
      if (!isnan(_gKsUp) && !isnan(_gKsDn)) {   // up = kS + kG, down = kS - kG
        _gKs = (_gKsUp + _gKsDn) / 2; _gKg = (_gKsUp - _gKsDn) / 2;
      } else {
        _gKs = isnan(_gKsUp) ? _gKsDn : _gKsUp; _gKg = 0;
      }
      writeGuideGains();
      guideEnter(G_KV);
      break;
    case G_KV:
      if (col == 0 && _gVelN <= 10) { message("Hold ^ first"); break; }
      if (col == 0) writeGuideGains();
      guideEnter(G_KP);
      break;
    case G_KP:
      writeGuideGains();
      guideEnter(G_DONE);
      break;
    case G_DONE:
      save();
      _page = HOME;
      _row = ROW_TARGET;
      _runArmed = false;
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
  snprintf(buf, sizeof(buf), "Step %u/%u", _gStep + 1, (unsigned)G_COUNT);
  d.drawStr(2, 11, buf);
  drawRight(d, 126, 11, TITLES[_gStep]);
}

void Tuner::drawGuide(U8G2 &d) {
  char buf[28], a[12], b[12];
  const float pos = Can::slotPosition(_slot);
  if (_gStep == G_DONE) {   // numbers for the robot code's constants (case COMP)
    const MotorSetup &m = _setup[_slot];
    snprintf(buf, sizeof(buf), "ID %d  ratio %g  %s", Can::slotDeviceId(_slot), m.ratio, m.inverted ? "inv" : "fwd");
    textRow(d, 0, buf);
    snprintf(buf, sizeof(buf), "kS %.3g  kG %.3g", _gKs, _gKg);
    textRow(d, 1, buf);
    snprintf(buf, sizeof(buf), "kV %.3g  kP %.3g", _gKv, _gKp);
    textRow(d, 2, buf);
  } else {
    textRow(d, 0, PROMPT[_gStep][0]);
    textRow(d, 1, PROMPT[_gStep][1]);
    const bool s2 = _gSel == 2;
    switch (_gStep) {
      case G_ID:    snprintf(buf, sizeof(buf), "%d", (int)_gVal); valueRow(d, 2, "CAN ID", buf, s2, true); break;
      case G_RESET: break;
      case G_LIMIT: fmtLimit(buf, sizeof(buf), _gVal); valueRow(d, 2, "Limit", buf, s2, true); break;
      case G_RATIO: snprintf(buf, sizeof(buf), "%g : 1", _gVal); valueRow(d, 2, "Ratio", buf, s2, true); break;
      case G_CHECK: fmtNum(a, sizeof(a), pos - _gPos0); snprintf(buf, sizeof(buf), "%s turns", a);
                    valueRow(d, 2, "Moved", buf, false, false); break;
      case G_ZERO: case G_DIR:
        fmtNum(a, sizeof(a), pos); snprintf(buf, sizeof(buf), "%s turns", a);
        valueRow(d, 2, _running ? "RUN" : "Position", buf, false, false); break;
      case G_SOFT:
        if (isnan(_gSoft[0])) snprintf(a, sizeof(a), "--"); else fmtNum(a, sizeof(a), _gSoft[0]);
        if (isnan(_gSoft[1])) snprintf(b, sizeof(b), "--"); else fmtNum(b, sizeof(b), _gSoft[1]);
        snprintf(buf, sizeof(buf), "F %s  R %s", a, b);
        valueRow(d, 2, _running ? "RUN" : "Ends", buf, false, false); break;
      case G_KS:
        if (_running) { snprintf(buf, sizeof(buf), "%+.2f V", _gDir * _gRampV); valueRow(d, 2, "Now", buf, false, false); break; }
        if (isnan(_gKsUp)) snprintf(a, sizeof(a), "--"); else snprintf(a, sizeof(a), "%.2f", _gKsUp);
        if (isnan(_gKsDn)) snprintf(b, sizeof(b), "--"); else snprintf(b, sizeof(b), "%.2f", _gKsDn);
        snprintf(buf, sizeof(buf), "^ %s  v %s V", a, b);
        valueRow(d, 2, "Moved at", buf, false, false); break;
      case G_KV:
        fmtNum(a, sizeof(a), Can::slotVelocity(_slot));
        snprintf(buf, sizeof(buf), "%s/s kV %.3g", a, _gKv);
        valueRow(d, 2, _running ? "RUN" : "v", buf, false, false); break;
      case G_KP:
        fmtNum(a, sizeof(a), _running ? pos - _gPos0 : 0.0f);
        snprintf(buf, sizeof(buf), "%.3g err %s", _gKp, a);
        valueRow(d, 2, _running ? "HOLD kP" : "kP", buf, false, false); break;
    }
  }
  cells(d, 3, cellLabels(_gStep), cellCount(_gStep), _gCol, _gSel == 3);
}

#endif // MOTOR_BUS_CAN
