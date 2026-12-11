#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Prototype modes (stage 4 of the screen plan).
//
// Shooter: velocity on PID slot 0. Hold up = spin. The wheel is "ready" once
// it has been within the band (3 % of the speed, at least 0.5 rot/s) for
// 100 ms; then the feeder motor (if one is set) starts and keeps feeding
// until release. A shot is a drop of more than 2 bands below the speed; it
// ends when the speed is back in the band. Each shot adds its dip depth (% of
// the speed) and recovery time to running stats (mean +- spread).
//
// A <-> B: hold up = travel to the other taught position. The PantTester
// makes the trapezoid itself (cruise speed, 0.25 s to reach it) and sends
// PositionVoltage on slot 1 with the setpoint's velocity as feedforward.
// Release stops (deadman); holding again carries on to the same end. Once
// there, the next hold goes back.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "TunerUi.h"
#include <math.h>

using namespace TunerUi;

namespace {
  constexpr float AB_VELS[] = {0.25f, 0.5f, 1, 2, 3, 5, 8, 10, 15, 20, 30, 50, 80};
  constexpr int AB_VELS_N = sizeof(AB_VELS) / sizeof(AB_VELS[0]);
  constexpr float AB_RAMP_S = 0.25f;       // time to reach cruise speed
  constexpr float AB_STEP = 0.25f, AB_FAST = 1.0f;
  constexpr uint32_t FAST_AFTER_MS = 1500;
  constexpr uint32_t READY_MS = 100;
  constexpr uint32_t SHOT_MAX_MS = 3000;   // never back in the band: not a shot

  float band(float rps, float R) { return fmaxf(0.03f * fabsf(rps), 0.5f / R); }   // R: motor turns per mech turn
}

// Push up and hold on the run row = run; release = stop. Returns true while
// the run row owns the stick (the caller skips its other input).
bool Tuner::runRow(const JoyDirs &d, bool onRunRow) {
  const bool heldUp = d.up && !d.leftEdge && !d.rightEdge;
  if (onRunRow && !_j.buttonHeld()) {
    if (_running) {
      if (!heldUp) { _running = false; _runArmed = false; }
      return true;
    }
    if (heldUp && _runArmed && _j.neutralSeen()) {
      _runArmed = false;
      if (_cfg[_slot].mode == SHOT) { openShot(); return true; }
      if (Can::slotDeviceId(_slot) < 0) { message("No motor on bus"); return true; }
      if (closedLoop() && !ensureGains()) return true;
      if (!startRun()) return true;
      _runArmed = true;
      _running = true;
      return true;
    }
  } else {
    _running = false;
  }
  if (!d.up) _runArmed = true;
  return false;
}

float Tuner::abTol() const {
  const ModeCfg &m = _mcfg[_slot];
  return fmaxf(0.02f * fabsf(m.b - m.a), 0.02f);
}

bool Tuner::startRun() {
  ModeCfg &m = _mcfg[_slot];
  switch (_cfg[_slot].mode) {
    case SHOOTER:
      if (fabsf(m.shootRps) < 0.5f) { message("Set a speed first"); return false; }
      _ready = _feedOn = _shotOn = false;
      _bandMs = 0;
      if (m.feedSlot >= 0 && Can::slotDeviceId(m.feedSlot) < 0) message("Feeder not on bus");
      return true;
    case AB: {
      if (fabsf(m.a - m.b) < 0.05f) { message("Set A and B first"); return false; }
      const float pos = Can::slotPosition(_slot);
      if (fabsf(pos - (_abGoal ? m.b : m.a)) < abTol()) _abGoal ^= 1;   // already there: go back
      _pSet = pos;
      _pVel = 0;
      _pMs = millis();
      _abArrived = false;
      return true;
    }
    default:
      return true;
  }
}

void Tuner::onStop() {
  if (_abArrived) { _abGoal ^= 1; _abArrived = false; }
  _ready = _feedOn = _shotOn = false;
  _bandMs = 0;
}

void Tuner::modeTick() {
  if (_page == GUIDE) return;
  const ModeCfg &m = _mcfg[_slot];
  const uint32_t now = millis();
  if (_cfg[_slot].mode == SHOOTER) {
    const float t = m.shootRps, b = band(t, rotR());
    const float err = (Can::slotVelocity(_slot) - t) * (t >= 0 ? 1.0f : -1.0f);   // < 0 = slow
    if (fabsf(err) < b) {
      if (!_bandMs) _bandMs = now ? now : 1;
      if (!_ready && now - _bandMs >= READY_MS) _ready = true;
    } else {
      _bandMs = 0;
    }
    if (_ready) _feedOn = true;
    if (_ready && !_shotOn && err < -2.0f * b) { _shotOn = true; _shotMs = now; _shotMin = err; }
    if (_shotOn) {
      if (err < _shotMin) _shotMin = err;
      if (fabsf(err) < b) {
        _dip.add(-_shotMin / fabsf(t) * 100.0f);
        _rec.add((now - _shotMs) / 1000.0f);
        _shotOn = false;
      } else if (now - _shotMs > SHOT_MAX_MS) {
        _shotOn = false;
      }
    }
  } else if (_cfg[_slot].mode == AB) {
    float dt = (now - _pMs) / 1000.0f;
    _pMs = now;
    if (dt > 0.05f) dt = 0.05f;
    const float goal = _abGoal ? m.b : m.a;
    const float vmax = fabsf(m.abVel), acc = vmax / AB_RAMP_S;
    const float dist = goal - _pSet;
    const float dir = dist >= 0 ? 1.0f : -1.0f;
    const float vWant = dir * fminf(vmax, sqrtf(2.0f * acc * fabsf(dist)));   // slow down in time
    float dv = vWant - _pVel;
    if (dv > acc * dt) dv = acc * dt;
    if (dv < -acc * dt) dv = -acc * dt;
    _pVel += dv;
    _pSet += _pVel * dt;
    if ((goal - _pSet) * dir <= 0.0f || fabsf(goal - _pSet) < 1e-4f) { _pSet = goal; _pVel = 0; }
    _abArrived = _pSet == goal && fabsf(Can::slotPosition(_slot) - goal) < abTol();
  }
}

void Tuner::modeAdjust(int dir) {
  if (_cfg[_slot].mode != SHOOTER) return;
  ModeCfg &m = _mcfg[_slot];
  const float step = millis() - _repStartMs >= FAST_AFTER_MS ? 5.0f : 1.0f;
  float v = roundf(m.shootRps + dir * step);
  if (v > 100.0f) v = 100.0f;
  if (v < -100.0f) v = -100.0f;
  if (v != m.shootRps) { m.shootRps = v; _dip = Stat(); _rec = Stat(); markDirty(); }
}

void Tuner::openModePage() {
  if (_cfg[_slot].mode == SHOT) { openShot(); return; }
  if (_cfg[_slot].mode == AB) { openPoints(); return; }
  _page = _cfg[_slot].mode == SHOOTER ? SHOOT : ABPAGE;
  _mRow = 0;
  _runArmed = false;
  _lastUD = _lastLR = true;
}

// ---------------------------------------------------------------------------
// Shooter page: Speed (run row), Feeder, stats (click clears)
// ---------------------------------------------------------------------------
namespace {
  // Feeder choices: none, then each other slot at 10..100 %.
  void feedStep(int slot, int8_t &feedSlot, float &duty, int dir) {
    int others[2], n = 0;
    for (int i = 0; i < 3; i++) if (i != slot) others[n++] = i;
    int idx = -1;
    if (feedSlot >= 0) {
      int k = feedSlot == others[0] ? 0 : 1;
      int d = (int)lroundf(duty * 10.0f);
      if (d < 1) d = 1;
      if (d > 10) d = 10;
      idx = k * 10 + d - 1;
    }
    idx += dir;
    if (idx < -1) idx = -1;
    if (idx > 19) idx = 19;
    if (idx < 0) { feedSlot = -1; return; }
    feedSlot = (int8_t)others[idx / 10];
    duty = (idx % 10 + 1) / 10.0f;
  }
}

void Tuner::stepShoot(const JoyDirs &d) {
  if (runRow(d, _mRow == 0)) return;
  if (udMove(d, _mRow, 4)) _runArmed = false;
  ModeCfg &m = _mcfg[_slot];
  if (_mRow == 0) {
    int s = repeatStep();
    if (s) modeAdjust(s);
  } else if (_mRow == 1) {
    int s = repeatStep();
    if (s) { feedStep(_slot, m.feedSlot, m.feedDuty, s); markDirty(); }
  } else if (_mRow == 3) {
    int s = lrEdge(d);
    if (s) {
      static const float RAMP[] = {0.0f, 0.25f, 0.5f, 1.0f, 2.0f};
      int i = 0;
      while (i < 4 && RAMP[i] < m.spinUpS - 0.01f) i++;
      i += s; if (i < 0) i = 0; if (i > 4) i = 4;
      if (RAMP[i] != m.spinUpS) { m.spinUpS = RAMP[i]; markDirty(); }
    }
  } else {
    _repDir = 0;
  }
  if (clicked() && _mRow == 0) numOpen(NUM_SHOOT, 0, "Shooter", m.shootRps, -100.0f, 100.0f, 3, 1, "rot/s");
  if (clicked() && _mRow == 2) { _dip = Stat(); _rec = Stat(); message("Stats cleared"); }
}

void Tuner::drawShoot(U8G2 &d) {
  const ModeCfg &m = _mcfg[_slot];
  char buf[28];
  snprintf(buf, sizeof(buf), "%+.0f rps", m.shootRps);
  valueRow(d, 0, _running ? (_feedOn ? "RUN + feed" : "RUN") : "Shoot ^", buf, _mRow == 0, true);
  if (m.feedSlot < 0) snprintf(buf, sizeof(buf), "none");
  else snprintf(buf, sizeof(buf), "M%d at %d%%", m.feedSlot + 1, (int)lroundf(m.feedDuty * 100.0f));
  valueRow(d, 1, "Feeder", buf, _mRow == 1, true);
  const int y = cell(d, 2, 0, 128, _mRow == 2);
  if (_dip.n == 0) snprintf(buf, sizeof(buf), "%s", m.feedSlot >= 0 ? "No shots: feeds at speed" : "No shots: feed at READY");
  else snprintf(buf, sizeof(buf), "%d: dip %.1f+-%.1f%% %.2fs", _dip.n, _dip.mean, _dip.sd(), _rec.mean);
  d.drawStr(2, y, buf);
  d.setDrawColor(1);
  if (m.spinUpS > 0.0f) snprintf(buf, sizeof(buf), "ramp %.2gs", m.spinUpS); else snprintf(buf, sizeof(buf), "full power");
  valueRow(d, 3, "Spin-up", buf, _mRow == 3, true);
}

// ---------------------------------------------------------------------------
// A <-> B page: Go (run row), A, B (click = here, left/right steps), speed
// ---------------------------------------------------------------------------
void Tuner::stepAB(const JoyDirs &d) {
  if (runRow(d, _mRow == 0)) return;
  if (udMove(d, _mRow, 4)) _runArmed = false;
  ModeCfg &m = _mcfg[_slot];
  if (_mRow == 1 || _mRow == 2) {
    int s = repeatStep();
    if (s) {
      float &v = _mRow == 1 ? m.a : m.b;
      const float step = millis() - _repStartMs >= FAST_AFTER_MS ? AB_FAST : AB_STEP;
      v = roundf((v + s * step) / AB_STEP) * AB_STEP;
      _abArrived = false;
      markDirty();
    }
  } else if (_mRow == 3) {
    int s = repeatStep();
    if (s) { m.abVel = listStep(AB_VELS, AB_VELS_N, m.abVel, s); markDirty(); }
  } else {
    _repDir = 0;
  }
  if (clicked() && (_mRow == 1 || _mRow == 2)) {
    if (Can::slotDeviceId(_slot) < 0) { message("No motor on bus"); return; }
    (_mRow == 1 ? m.a : m.b) = Can::slotPosition(_slot);
    _abArrived = false;
    markDirty();
    message(_mRow == 1 ? "A = here" : "B = here");
  }
}

void Tuner::drawAB(U8G2 &d) {
  const ModeCfg &m = _mcfg[_slot];
  char buf[24], n[12];
  snprintf(buf, sizeof(buf), _abArrived ? "at %s" : "to %s", _abGoal ? "B" : "A");
  valueRow(d, 0, _running ? "RUN" : "Go ^", buf, _mRow == 0, false);
  fmtNum(n, sizeof(n), m.a); snprintf(buf, sizeof(buf), "%s r", n);
  valueRow(d, 1, _mRow == 1 ? "A  click=here" : "A", buf, _mRow == 1, true);
  fmtNum(n, sizeof(n), m.b); snprintf(buf, sizeof(buf), "%s r", n);
  valueRow(d, 2, _mRow == 2 ? "B  click=here" : "B", buf, _mRow == 2, true);
  snprintf(buf, sizeof(buf), "%g rps", m.abVel);
  valueRow(d, 3, "Max speed", buf, _mRow == 3, true);
}

// Header in a mode: "M1 #0" and the number that matters there.
bool Tuner::modeHeader(U8G2 &d) {
  if (!protoMode() || _cfg[_slot].mode == SHOT) return false;
  const int dev = Can::slotDeviceId(_slot);
  if (dev < 0) return false;
  const ModeCfg &m = _mcfg[_slot];
  char buf[28], a[12];
  if (_cfg[_slot].mode == SHOOTER) {
    const float v = Can::slotVelocity(_slot);
    fmtNum(a, sizeof(a), v);
    if (_running && _ready && _bandMs) snprintf(buf, sizeof(buf), "%s READY", a);
    else if (_running) snprintf(buf, sizeof(buf), "err %+.1f", v - m.shootRps);
    else snprintf(buf, sizeof(buf), "%s/s", a);
  } else {
    const float pos = Can::slotPosition(_slot), goal = _abGoal ? m.b : m.a;
    fmtNum(a, sizeof(a), pos);
    if (_abArrived) snprintf(buf, sizeof(buf), "at %s", _abGoal ? "B" : "A");
    else if (_running) snprintf(buf, sizeof(buf), "%s in %.2f", _abGoal ? "B" : "A", fabsf(goal - pos));
    else snprintf(buf, sizeof(buf), "%sr", a);
  }
  gfxHeader(d, _cfg[_slot].mode == SHOOTER ? "Shooter" : "A <-> B", buf);
  return true;
}

#endif // MOTOR_BUS_CAN
