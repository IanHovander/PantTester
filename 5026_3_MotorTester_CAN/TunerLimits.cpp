#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Limits for Go to a spot (the "Set" chip): one page, four rows.
//   Links  which other slots follow this motor (same way / opposite)
//   Ends   the real ends of travel: taught by a slow jog; moves and jogs stay
//          inside (sent as travel limits with every command, never saved in
//          the motor); an elevator or arm needs them before its first move
//   Speed  % of the tuned profile (cruise and accel)
//   Power  the motor's own peak volts and stator current limit
// Plus the safety checks every move runs: linked motors fighting, moving the
// wrong way, too hot.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include "TunerGfx.h"
#include <math.h>

using namespace TunerUi;

namespace {
  constexpr float AMPS[] = {10, 20, 30, 40, 60, 80, 120, 200};   // 200 = off
  constexpr int AMPS_N = sizeof(AMPS) / sizeof(AMPS[0]);
  constexpr int HOT_STOP_C = 80, HOT_OK_C = 70;

  // The two other slots, in order.
  void others(uint8_t slot, int &a, int &b) { a = slot == 0 ? 1 : 0; b = slot == 2 ? 1 : 2; }
}

// margin < 0: the default slack (1 % of the ends' span, at least 0.01 motor
// turn): a spot taught right at an end may rest a hair outside it.
bool Tuner::ptInEnds(float p, float margin) const {
  const LimCfg &L = _lim[_slot];
  if (margin < 0) margin = fmaxf(0.01f * (L.hi - L.lo), 0.01f / rotR());
  return !L.ends || (p >= L.lo - margin && p <= L.hi + margin);
}

int Tuner::writeStator(float amps) {
  const bool on = amps > 0 && amps < 199;
  Can::ConfigParam c[2] = {Can::cfgFloat(Kraken::Cfg::STATOR_LIMIT, on ? amps : 120.0f), Can::cfgInt(Kraken::Cfg::STATOR_LIMIT_EN, on ? 1 : 0)};
  const int r = Can::configWrite(_slot, c, 2);
  if (r == 0) _setup[_slot].stator = on ? amps : 0;
  return r;
}

void Tuner::openPtLim(uint8_t row) {
  _ptLim = true; _ptLimRow = row; _ptLimCol = 0; _ptEndTeach = -1;
  _running = false; _ptJog = 0;
  _lastUD = _lastLR = true;
  loadSetup();
}

void Tuner::stepPtLim(const JoyDirs &d) {
  LimCfg &L = _lim[_slot];
  MotorSetup &m = _setup[_slot];
  const int dev = Can::slotDeviceId(_slot);
  const uint32_t now = millis();

  if (_ptEndTeach >= 0) { ptEndsJog(d); return; }

  _running = false;
  if (udMove(d, _ptLimRow, 4)) _endOffMs = 0;
  const bool known = m.dev >= 0 && m.dev == dev;
  if (_ptLimRow == 2 || _ptLimRow == 3) {           // values: hold to repeat
    const int s = repeatStep();
    if (s && _ptLimRow == 2) {
      int v = L.speed + 10 * s;
      L.speed = (uint8_t)(v < 10 ? 10 : v > 100 ? 100 : v);
      _ptCfgDev = -1; markDirty();                  // the profile is rewritten before the next move
    } else if (s && !known) message("Settings not read");
    else if (s && _ptLimCol == 0) {
      const float oldV = m.limitV;
      if (writeLimit(listStep(LIMITS, LIMITS_N, m.limitV, s)) != 0) message("Write failed");
      else { _ptCfgDev = -1; ptResizeProfile(oldV); }
    }
    else if (s) { if (writeStator(listStep(AMPS, AMPS_N, m.stator > 0 ? m.stator : 200, s)) != 0) message("Write failed"); }
  } else {
    _repDir = 0;
    const int e = lrEdge(d);
    if (e && _ptLimRow == 0) {                      // links: the chosen slot follows us: off -> same -> opposite
      int a, b; others(_slot, a, b);
      const int o = _ptLimCol ? b : a;
      if (Can::followerOf(_slot) >= 0) { message("This one follows: Setup", 2000); }
      else {
        bool opp = false;
        const int st = Can::followerOf(o, &opp) == _slot ? (opp ? 2 : 1) : 0;
        const int nx = (st + e + 3) % 3;
        Can::setFollower(o, nx ? _slot : -1, nx == 2);
      }
    }
    if (e && _ptLimRow == 1 && L.ends) { _endOffMs = now; message("Click: ends off", 3000); }   // asks first
  }
  if (!clicked()) return;
  if (_ptLimRow == 0 || _ptLimRow == 3) { _ptLimCol ^= 1; return; }   // the other cell
  if (_ptLimRow == 1 && _endOffMs && now - _endOffMs < 3000) { _endOffMs = 0; L.ends = 0; markDirty(); message("Ends off", 1500); return; }
  if (_ptLimRow == 1) {
    if (dev < 0) { message("No motor"); return; }
    _ptEndTeach = 0; _ptJog = 0; _lastLR = true;
    return;
  }
}

// Teach the ends: jog (speed-capped, pointsDrive) to one end, click, to the
// other, click. True once both are stored.
bool Tuner::ptEndsJog(const JoyDirs &d) {
  LimCfg &L = _lim[_slot];
  const int dev = Can::slotDeviceId(_slot);
  ptJogStick(d);
  if (!clicked()) return false;
  if (dev < 0) { message("No motor"); return false; }
  const float p = Can::slotPosition(_slot);
  if (_ptEndTeach == 0) { _endA = p; _ptEndTeach = 1; message("First end set", 1500); return false; }
  const float lo = fminf(_endA, p), hi = fmaxf(_endA, p);
  if (hi - lo < 0.05f / rotR()) { message("Ends too close", 2000); return false; }
  L.lo = lo; L.hi = hi; L.ends = 1; markDirty();
  _ptEndTeach = -1; _ptJog = 0; _running = false;
  const PointCfg &q = _pts[_slot];
  int out = -1;
  for (int i = 0; i < q.n; i++) if (!ptInEnds(q.pt[i])) { out = i; break; }
  if (out >= 0) { char b[22]; snprintf(b, sizeof(b), "Ends set: %c outside", 'A' + out); message(b, 3000); }
  else message("Ends set", 1500);
  return true;
}

void Tuner::ptJogStick(const JoyDirs &d) {
  const int dev = Can::slotDeviceId(_slot);
  const int dir = d.rightEdge ? 1 : d.leftEdge ? -1 : 0;
  if (_ptFault) { _running = false; _ptJog = 0; if (!dir) _ptFault = false; return; }
  if (dir && dev >= 0 && !_j.buttonHeld()) {
    if (dir != _ptJog) { ptSoftLimits(false); _ptJog = (int8_t)dir; _ptJogMs = millis(); }
    _running = true;
  } else { _ptJog = 0; _running = false; }
}

void Tuner::drawEndsJog(U8G2 &d) {
  char b[24], a[12];
  textRow(d, 0, _ptEndTeach == 0 ? "Jog to one end of" : "Now jog to the other");
  textRow(d, 1, _ptEndTeach == 0 ? "travel (slow, gentle)" : "end of travel");
  fmtNum(a, sizeof(a), Can::slotPosition(_slot));
  snprintf(b, sizeof(b), "%s  %sr", _ptJog ? (_ptJog > 0 ? "jog >>" : "<< jog") : "</> jog", a);
  textRow(d, 2, b);
  textRow(d, 3, "click = end is here");
}

void Tuner::ptLimHeader(U8G2 &d) {
  char b[20], a[12];
  if (_ptEndTeach >= 0) {
    fmtNum(a, sizeof(a), Can::slotPosition(_slot)); snprintf(b, sizeof(b), "%sr", a);
    gfxHeader(d, _ptEndTeach == 0 ? "First end" : "Other end", b);
    return;
  }
  gfxHeader(d, "Limits", "");
}

void Tuner::drawPtLim(U8G2 &d) {
  const LimCfg &L = _lim[_slot];
  const MotorSetup &m = _setup[_slot];
  const bool known = m.dev >= 0 && m.dev == Can::slotDeviceId(_slot);
  char b[28], x[12], y[12];
  if (_ptEndTeach >= 0) { drawEndsJog(d); return; }
  // Links
  {
    int a, c; others(_slot, a, c);
    const int os[2] = {a, c};
    char cell[2][12];
    for (int i = 0; i < 2; i++) {
      bool opp = false;
      const int st = Can::followerOf(os[i], &opp) == _slot ? (opp ? 2 : 1) : 0;
      snprintf(cell[i], sizeof(cell[i]), _ptLimRow == 0 && _ptLimCol == i ? "<M%d %s>" : "M%d %s", os[i] + 1, st == 2 ? "opp" : st ? "same" : "off");
    }
    snprintf(b, sizeof(b), "%s %s", cell[0], cell[1]);
    if (Can::followerOf(_slot) >= 0) snprintf(b, sizeof(b), "follows M%d", Can::followerOf(_slot) + 1);
    valueRow(d, 0, "Links", b, _ptLimRow == 0, false);
  }
  // Ends
  if (L.ends) { snprintf(x, sizeof(x), "%.2f", L.lo); snprintf(y, sizeof(y), "%.2f", L.hi); snprintf(b, sizeof(b), "%s..%sr", x, y); }
  else snprintf(b, sizeof(b), _ptLimRow == 1 ? "click: set" : "none");
  valueRow(d, 1, "Ends", b, _ptLimRow == 1, false);
  // Speed
  snprintf(b, sizeof(b), "%d%% %.3gr/s", L.speed, ptCruise());
  valueRow(d, 2, "Speed", b, _ptLimRow == 2, true);
  // Power
  if (!known) snprintf(x, sizeof(x), "?");
  else if (m.limitV >= 15.9f) snprintf(x, sizeof(x), "noV");
  else snprintf(x, sizeof(x), "%gV", m.limitV);
  if (!known) snprintf(y, sizeof(y), "?");
  else if (m.stator > 0) snprintf(y, sizeof(y), "%.0fA", m.stator);
  else snprintf(y, sizeof(y), "noA");
  if (_ptLimRow == 3) snprintf(b, sizeof(b), _ptLimCol ? "%s <%s>" : "<%s> %s", x, y);
  else snprintf(b, sizeof(b), "%s %s", x, y);
  valueRow(d, 3, "Power", b, _ptLimRow == 3, false);
}

// Too hot (motor or controller): stop and stay stopped until it cools.
bool Tuner::safetyHot() {
  Kraken::Elec e;
  if (Can::slotElec(_slot, e) && e.elecMs) {
    const int t = e.tempDev > e.tempAnc ? e.tempDev : e.tempAnc;
    if (!_hotLock && t >= HOT_STOP_C) _hotLock = true;
    else if (_hotLock && t < HOT_OK_C) { _hotLock = false; message("Cooled down", 1500); }
    if (_hotLock) {
      static uint32_t said = 0;
      if (millis() - said > 2500) { said = millis(); char b[22]; snprintf(b, sizeof(b), "Too hot %dC: stopped", t); message(b, 2500); }
    }
  }
  if (_hotLock) { _running = false; if (_page == PTS) _ptFault = true; }
  return _hotLock;
}

// During a Points move. Wrong way: moving away from the goal while still far
// from it (a backwards sensor or a bad invert runs away under closed loop).
// Fighting: a linked motor set the wrong way: both push hard, nothing moves.
const char *Tuner::ptSafety(float pos) {
  const uint32_t now = millis();
  const float R = rotR();
  const float dist = _ptGoal - _ptFrom, dir = dist >= 0 ? 1.0f : -1.0f;
  const float v = Can::slotVelocity(_slot);
  const bool far = fabsf(_ptGoal - pos) > 0.25f * fabsf(dist) && !_ptOnSpot;
  if (far && _ptGoMs && v * dir < -fmaxf(0.3f / R, 0.1f * ptCruise())) {
    if (!_sfMs[1]) _sfMs[1] = now;
    else if (now - _sfMs[1] > 150) { _sfMs[1] = 0; return "Wrong way: stopped"; }
  } else _sfMs[1] = 0;

  int a, b; others(_slot, a, b);
  const int os[2] = {a, b};
  const float *g = _cfg[_slot].gains[1];
  Kraken::Elec el;
  bool fight = false;
  if (far && g[4] > 1e-4f && Can::slotElec(_slot, el) && el.elecMs && el.outMs) {
    const float expect = (fabsf(el.motorV) - g[3] - fabsf(_pts[_slot].kG)) / g[4];   // speed this voltage should give
    for (int i = 0; i < 2 && !fight; i++) {
      if (Can::followerOf(os[i]) != _slot || Can::slotDeviceId(os[i]) < 0) continue;
      Kraken::Elec ef;
      if (!Can::slotElec(os[i], ef) || !ef.elecMs) continue;
      fight = el.statorA > 15 && ef.statorA > 15 && expect > 0.3f / R && fabsf(v) < 0.25f * expect;
    }
  }
  if (fight) {
    if (!_sfMs[0]) _sfMs[0] = now;
    else if (now - _sfMs[0] > 300) { _sfMs[0] = 0; return "Linked motors fight!"; }
  } else _sfMs[0] = 0;
  return nullptr;
}

#endif // MOTOR_BUS_CAN
