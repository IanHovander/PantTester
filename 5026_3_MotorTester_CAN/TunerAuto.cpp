#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Auto-tune that explains itself (stage 5 of the screen plan).
//
//   1 Type    spins freely (roller, flywheel) or has ends (arm, elevator: it
//             runs between the A and B points of the A<->B page)
//   2 Creep   volts ramp 0.2 V/s each way until it moves:
//             kS = (up + down) / 2, kG = (up - down) / 2 (ends only)
//   3 Speeds  three runs at 30 / 60 / 90 % of the headroom above kS; every
//             status frame (timed in the CAN task) is folded into a least-
//             squares fit of  V - kS sgn(v) - kG = kV v + kA a
//   4 Model   gains from the model: velocity kP = 2 kV; position kP, kD for
//             a critically damped loop at the motor's own speed (kV / kA,
//             capped at 40 rad/s)
//   5 Test    a test move (spin to 60 % of free speed, or a step of 1/4 of
//             the range); you rate it slow / good / jumpy: kP x2 or /2
//   6 Result  the numbers, and the biggest change since this motor's last
//             saved run ("Friction 0.42>0.18 V -57%"), ranked against each
//             number's run-to-run noise (kA 30 %, others 5 %); Save writes them.
//
// Everything moves only while the stick is held up. Releasing pauses (the
// current creep or run starts again); a motor that drops off the bus pauses
// it too, and holding up again after it is back carries on.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include <math.h>

using namespace TunerUi;

namespace {
  enum : uint8_t { A_TYPE = 0, A_CREEP, A_SPEEDS, A_FIT, A_TEST, A_DONE, A_COUNT };
  const char *const TITLE[A_COUNT] = {"Type", "Creep", "Speeds", "Model", "Test", "Result"};
  constexpr float CREEP_V_PER_S = 0.2f;
  constexpr float RUN_FRAC[3] = {0.3f, 0.6f, 0.9f};
  constexpr uint32_t RUN_MAX_MS = 3000, REST_MIN_MS = 400, REST_MAX_MS = 3000;
  constexpr float MOVING_RPS = 0.5f;          // samples below this aren't fitted
  constexpr float W_MAX = 40.0f;              // position loop: rad/s cap
  enum : uint8_t { S_IDLE = 0, S_DRIVE, S_REST, S_STUCK, S_JOG };

  int cellsFor(uint8_t p) { return p == A_TEST ? 3 : (p == A_TYPE || p == A_FIT || p == A_DONE) ? 2 : 1; }
  const char *const *labelsFor(uint8_t p) {
    static const char *const L[A_COUNT][3] = {
      {"Spins free", "Has ends", ""}, {"Redo", "", ""}, {"Redo", "", ""},
      {"Test >", "Redo", ""}, {"Slow", "Good", "Jumpy"}, {"Save", "Discard", ""}};
    return L[p];
  }
  float sgn(float v) { return v > 0 ? 1.0f : v < 0 ? -1.0f : 0.0f; }
  // "%.Ng" without the leading zero: 0.0887 -> ".0887" (the result rows are tight).
  void gnum(char *b, size_t n, float v, int digits) {
    char t[16];
    snprintf(t, sizeof(t), "%.*g", digits, v);
    const char *src = t;
    if (t[0] == '0' && t[1] == '.') src = t + 1;
    else if (t[0] == '-' && t[1] == '0' && t[2] == '.') { snprintf(b, n, "-%s", t + 2); return; }
    snprintf(b, n, "%s", src);
  }
}

void Tuner::openAuto() {
  const int dev = Can::slotDeviceId(_slot);
  if (dev < 0) { message("No motor on bus"); return; }
  loadSetup(true);
  _page = AUTO;
  _lastUD = _lastLR = true;
  _aLost = false;
  Can::watchDevice(dev);
  autoEnter(A_TYPE);
}

// "Ends": run between the outermost taught points (Points page).
void Tuner::autoStartEnds() {
  const PointCfg &q = _pts[_slot];
  float lo = q.pt[0], hi = q.pt[0];
  for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
  if (hi - lo < 0.5f / rotR()) { message("Teach points farther apart", 2500); return; }
  _aEnds = true; _aLo = lo; _aHi = hi;
  autoEnter(A_CREEP);
}

// Back to the Points tune wizard after its auto-tune.
void Tuner::autoBackToPoints(bool ok) {
  _ptAutoReturn = false;
  _page = PTS;
  _ptWiz = true;
  _lastUD = _lastLR = true;
  if (ok && _arun[_slot].valid) ptWizEnter(W_PROFILE);
  else ptWizEnter(W_MODEL);
}

void Tuner::autoEnter(uint8_t phase) {
  _aPhase = phase;
  _aCol = phase == A_TEST ? 1 : 0;   // test: cursor starts on "Good"
  _aSub = S_IDLE;
  _running = false;
  _gCmd = 0;
  if (phase == A_CREEP) { _aUp = _aDn = NAN; }
  if (phase == A_SPEEDS) {
    _aRun = 0;
    for (double &s : _aSum) s = 0;
    _aN = 0;
    _aSsOk = 0;
  }
  if (phase == A_TEST && !autoWriteGains()) message("Gains write failed");
}

// New status samples -> least-squares sums (central difference over 2 frames).
void Tuner::autoSamples(float volts) {
  Can::Sample s[32];
  const int n = Can::takeSamples(s, 32);
  for (int i = 0; i < n; i++) {
    if (_aHistN == 3) { _aHist[0] = _aHist[1]; _aHist[1] = _aHist[2]; _aHistN = 2; }
    _aHist[_aHistN++] = s[i];
    if (_aHistN < 3 || volts == 0.0f) continue;
    const float dt = (_aHist[2].us - _aHist[0].us) / 1e6f;
    if (dt < 0.005f || dt > 0.2f) continue;
    const float a = (_aHist[2].vel - _aHist[0].vel) / dt, v = _aHist[1].vel;
    if (fabsf(v) < MOVING_RPS / rotR()) continue;
    const float y = volts - _aKs * sgn(v) - _aKg;
    _aSum[0] += (double)v * v; _aSum[1] += (double)v * a; _aSum[2] += (double)a * a;
    _aSum[3] += (double)y * v; _aSum[4] += (double)y * a; _aSum[5] += (double)sgn(v) * a;
    _aN++;
  }
}

void Tuner::autoFit() {
  const double vv = _aSum[0], va = _aSum[1], aa = _aSum[2], yv = _aSum[3], ya = _aSum[4];
  const double det = vv * aa - va * va;
  _aKv = vv > 0 ? (float)(yv / vv) : 0.0f;
  _aKa = 0.0f;
  if (_aN >= 10 && det > 1e-9 * vv * aa) {
    const float kv = (float)((yv * aa - ya * va) / det), ka = (float)((ya * vv - yv * va) / det);
    if (ka > 0 && kv > 0) { _aKv = kv; _aKa = ka; }
  }
  Serial.printf("#at fit n %d vv %.4g va %.4g aa %.4g yv %.4g ya %.4g kS %.3f kV %.4f kA %.5f\n", _aN, vv, va, aa, yv, ya, _aKs, _aKv, _aKa);
  // Better kV: the slope through the steady runs. Friction once moving is
  // often far below the breakaway kS the creep found; subtracting the
  // breakaway from every sample pulls kV low (12 % on the bench). kS stays
  // the breakaway: it is what starts the motor, and what finishes a move.
  if (_aSsOk == 7) {
    float mx = 0, my = 0;
    for (int i = 0; i < 3; i++) { mx += _aSsX[i] / 3; my += _aSsY[i] / 3; }
    float sxx = 0, sxy = 0;
    for (int i = 0; i < 3; i++) { sxx += (_aSsX[i] - mx) * (_aSsX[i] - mx); sxy += (_aSsX[i] - mx) * (_aSsY[i] - my); }
    if (sxx > 1e-9f && sxy > 0) {
      const float kv = sxy / sxx, b0 = my - kv * mx;   // b0: friction while moving
      _aKv = kv;
      // kA from what the steady line leaves unexplained while speeding up.
      const double ra = ya + (double)(_aKs - b0) * _aSum[5] - (double)kv * va;
      _aKa = aa > 0 ? fmaxf((float)(ra / aa), 0.0f) : 0.0f;
      Serial.printf("#at line kV %.4f b0 %.3f kA %.5f\n", kv, b0, _aKa);
    }
  }
  _aKpV = 2.0f * _aKv;
  if (_aKa > 1e-5f) {
    const float w = fminf(_aKv / _aKa, W_MAX);
    _aKpP = _aKa * w * w;
    _aKdP = fmaxf(0.0f, 2.0f * _aKa * w - _aKv);
  } else {                     // no inertia measured: first order, 10/s
    _aKpP = 10.0f * _aKv;
    _aKdP = 0.0f;
  }
  const float R = rotR();                         // limits in motor-turn terms
  _aKpV = fminf(fmaxf(_aKpV, 0.001f * R), 10.0f * R);
  _aKpP = fminf(fmaxf(_aKpP, 0.01f * R), 100.0f * R);
}

// Model gains onto the motor (slot 0 velocity, slot 1 position). The Tuner's
// own gains change only on Save; until then the next normal run rewrites them.
bool Tuner::autoWriteGains() {
  const float s0[7] = {_aKpV, 0, 0, _aKs, _aKv, _aKa, 0};
  const float s1[7] = {_aKpP, 0, _aKdP, _aKs, _aKv, _aKa, _aKg};
  bool ok = Can::writeGains(_slot, 0, s0, 7) == 0 && Can::writeGains(_slot, 1, s1, 7) == 0;
  _gainsDev[_slot][0] = _gainsDev[_slot][1] = -1;
  return ok;
}

void Tuner::stepAuto(const JoyDirs &d) {
  const int dev = Can::slotDeviceId(_slot);
  const uint32_t now = millis();
  if (dev < 0) {                                   // pause until it is back
    _aLost = true; _running = false;
    if (_aSub != S_IDLE) _aSub = S_IDLE;
    return;
  }
  if (_aLost) { _aLost = false; Can::watchDevice(dev); _aHistN = 0; }

  const float pos = Can::slotPosition(_slot), vel = Can::slotVelocity(_slot);
  const MotorSetup &ms = _setup[_slot];
  const float lim = ms.dev >= 0 ? fminf(ms.limitV, 12.0f) : 5.0f;
  const float R = rotR();                           // thresholds below are in motor turns
  const float range = _aHi - _aLo, mid = (_aLo + _aHi) / 2, guard = 0.1f * range;
  const bool hold = !_j.buttonHeld() && _j.neutralSeen() && d.up && !d.leftEdge && !d.rightEdge;
  // Stop early enough to brake inside the ends: guard plus ~80 ms of travel.
  const float lead = guard + 0.08f * fabsf(vel);
  auto atEnd = [&](float dir) { return _aEnds && ((dir > 0 && pos > _aHi - lead) || (dir < 0 && pos < _aLo + lead)); };
  // Safety: well outside the taught ends, nothing drives (only the jog back
  // toward the middle, which needs the motor inside 2 ranges).
  if (_aEnds && (pos > _aHi + range || pos < _aLo - range)) {
    _running = false; _gCmd = 0;
    if (_aSub != S_STUCK) { message("Outside the ends: move it back", 3000); _aSub = S_STUCK; }
    return;
  }

  _running = false;
  _gCtl = Can::Ctl::Voltage; _gPid = 0; _gCmd = 0;
  if (!hold) {
    if (_aSub != S_IDLE) _aSub = S_IDLE;          // released: this creep / run starts again
  } else if (_aPhase == A_CREEP) {
    if (_aSub == S_IDLE) {
      const float first = (_aEnds && pos >= mid) ? -1.0f : 1.0f;
      const float &got1 = first > 0 ? _aUp : _aDn;
      _aDir = isnan(got1) ? first : -first;
      if (!isnan(_aUp) && !isnan(_aDn)) {
        _aKs = (_aUp + _aDn) / 2;
        _aKg = _aEnds ? (_aUp - _aDn) / 2 : 0.0f;
        autoEnter(A_SPEEDS);
        return;
      }
      if (atEnd(_aDir)) {
        // No room this way (e.g. an arm resting on its stop): after the first
        // creep, drive gently to the middle first; before it, give up.
        if (isnan(_aUp) && isnan(_aDn)) { message("At an end: go to mid", 2500); _aSub = S_STUCK; return; }
        _aSub = S_JOG; _aT0 = now;
      } else {
        _aSub = S_DRIVE; _aT0 = now; _aP0 = pos;
      }
    }
    if (_aSub == S_JOG) {
      const float found = isnan(_aUp) ? _aDn : _aUp;
      const float jogDir = pos < mid ? 1.0f : -1.0f;
      _running = true; _gCmd = jogDir * fminf(found + 0.3f, lim);
      if (fabsf(pos - mid) < 0.25f * range) { _aSub = S_REST; _aT0 = now; }
      else if (now - _aT0 > 5000) { message("Can't reach the middle", 2500); _aSub = S_STUCK; }
      return;
    }
    if (_aSub == S_DRIVE) {
      const float t = (now - _aT0) / 1000.0f;
      _aV = fminf(CREEP_V_PER_S * t, lim);
      _running = true; _gCmd = _aDir * _aV;
      if (atEnd(_aDir)) { _gCmd = 0; message("Reached an end", 2000); _aSub = S_REST; _aT0 = now; return; }
      if (fabsf(pos - _aP0) > 0.01f / R || fabsf(vel) > 0.05f / R) {
        (_aDir > 0 ? _aUp : _aDn) = _aV;
        _aSub = S_REST; _aT0 = now;
      } else if (t > lim / CREEP_V_PER_S + 1.0f) {
        message("No move at max V", 2500);
        _aSub = S_STUCK;
      }
    } else if (_aSub == S_REST) {
      _running = true; _gCmd = 0;
      if (now - _aT0 > 500 && fabsf(vel) < 0.05f / R) _aSub = S_IDLE;
    }
  } else if (_aPhase == A_SPEEDS) {
    if (_aSub == S_IDLE) {
      if (lim - _aKs < 0.5f) { message("Limit too low to run"); _aSub = S_STUCK; return; }
      _aDir = (_aEnds && pos >= mid) ? -1.0f : 1.0f;
      if (atEnd(_aDir)) { message("At an end: go to mid"); _aSub = S_STUCK; return; }
      _aV = _aDir * (_aKs + RUN_FRAC[_aRun] * (lim - _aKs));
      Can::Sample junk[32];
      while (Can::takeSamples(junk, 32) == 32) {}
      _aHistN = 0;
      _aSub = S_DRIVE; _aT0 = _aChkMs = now; _aChkV = vel;
    }
    if (_aSub == S_DRIVE) {
      _running = true; _gCmd = _aV;
      autoSamples(_aV);
      bool done = now - _aT0 > RUN_MAX_MS || atEnd(_aDir), steady = false;
      if (now - _aChkMs >= 300) {                  // steady: < 1 % change in 300 ms
        if (now - _aT0 > 600 && fabsf(vel - _aChkV) < 0.01f * fabsf(vel) + 0.05f / R) done = steady = true;
        _aChkV = vel; _aChkMs = now;
      }
      if (done) {
        Kraken::Elec el; const bool eo = Can::slotElec(_slot, el) && el.outMs;
        if (steady && !atEnd(_aDir)) {           // a point on the steady line: volts = kS + kV v
          const float vOut = eo ? el.motorV : _aV;  // what the motor really put out (sag, limits)
          _aSsX[_aRun] = fabsf(vel);
          _aSsY[_aRun] = _aDir * (vOut - _aKg);
          _aSsOk |= 1 << _aRun;
        }
        Serial.printf("#at run %d cmd %.2f V out %.2f V vel %.2f n %d lim %.2f\n", _aRun, _aV, eo ? el.motorV : -99.0f, vel, _aN, lim);
        _aSub = S_REST; _aT0 = now;
      }
    } else if (_aSub == S_REST) {
      _running = true; _gCmd = 0;
      autoSamples(0.0f);
      if ((now - _aT0 > REST_MIN_MS && fabsf(vel) < MOVING_RPS / R) || now - _aT0 > REST_MAX_MS) {
        if (++_aRun >= 3) {
          autoFit();
          if (_aN < 10 || !(_aKv > 0)) { message("Too few samples: redo", 2500); autoEnter(A_SPEEDS); }
          else autoEnter(A_FIT);
          return;
        }
        _aSub = S_IDLE;
      }
    }
  } else if (_aPhase == A_TEST) {
    if (_aSub == S_IDLE) {
      _aP0 = pos;
      _aDir = pos >= mid ? -1.0f : 1.0f;
      _aSet = _aEnds ? pos + _aDir * 0.25f * range : roundf(0.6f * (lim - _aKs) / _aKv);
      _aSub = S_DRIVE; _aT0 = now;
    }
    _running = true;
    if (_aEnds) { _gCtl = Can::Ctl::Position; _gPid = 1; }
    else        { _gCtl = Can::Ctl::Velocity; _gPid = 0; }
    _gCmd = _aSet;
  }

  // Answers (row 3)
  int e = lrEdge(d);
  if (e) { int c = _aCol + e, n = cellsFor(_aPhase); _aCol = (uint8_t)(c < 0 ? 0 : c >= n ? n - 1 : c); }
  if (!clicked()) return;
  switch (_aPhase) {
    case A_TYPE:
      if (_aCol == 0) { _aEnds = false; autoEnter(A_CREEP); break; }
      autoStartEnds();
      break;
    case A_CREEP:  autoEnter(A_CREEP); break;
    case A_SPEEDS: autoEnter(A_SPEEDS); break;
    case A_FIT:
      if (_aCol == 0 && _ptAutoReturn) {   // Points tune: keep the model, its wizard does the rest
        AutoRun &r = _arun[_slot];
        r.kS = _aKs; r.kV = _aKv; r.kA = _aKa; r.kG = _aKg; r.valid = 1;
        float *g1 = _cfg[_slot].gains[1];
        g1[0] = _aKpP; g1[1] = 0; g1[2] = _aKdP; g1[3] = _aKs; g1[4] = _aKv; mvForget();   // new model: old tries don't apply
        markDirty();
        save();
        Can::watchDevice(-1);
        autoBackToPoints(true);
        break;
      }
      autoEnter(_aCol == 0 ? A_TEST : A_CREEP);
      break;
    case A_TEST:
      if (_aCol == 1) { autoEnter(A_DONE); break; }
      {
        float &kp = _aEnds ? _aKpP : _aKpV;
        kp = _aCol == 0 ? kp * 2.0f : kp * 0.5f;
        if (_aEnds) _aKdP *= _aCol == 0 ? 2.0f : 0.5f;
        message(autoWriteGains() ? (_aCol == 0 ? "kP x2: try again" : "kP /2: try again") : "Gains write failed");
      }
      break;
    case A_DONE:
      if (_aCol == 0) {
        float *g0 = _cfg[_slot].gains[0], *g1 = _cfg[_slot].gains[1];
        g0[0] = _aKpV; g0[1] = 0; g0[2] = 0; g0[3] = _aKs; g0[4] = _aKv;
        g1[0] = _aKpP; g1[1] = 0; g1[2] = _aKdP; g1[3] = _aKs; g1[4] = _aKv; mvForget();   // new model: old tries don't apply
        bool ok = autoWriteGains();
        if (ok) _gainsDev[_slot][0] = _gainsDev[_slot][1] = (int8_t)dev;
        AutoRun &r = _arun[_slot];
        r.kS = _aKs; r.kV = _aKv; r.kA = _aKa; r.kG = _aKg; r.valid = 1;
        markDirty();
        save();
        message(ok ? "Saved" : "Saved here, write failed");
      } else {
        _gainsDev[_slot][0] = _gainsDev[_slot][1] = -1;   // next run puts the old gains back
        message("Not saved");
      }
      Can::watchDevice(-1);
      _page = SETUP;
      _lastUD = _lastLR = true;
      if (_ptAutoReturn) autoBackToPoints(_aCol == 0);
      break;
  }
}

void Tuner::autoHeader(U8G2 &d) {
  char buf[28];
  if (_aLost) {
    snprintf(buf, sizeof(buf), "M%u lost: plug in, hold ^", _slot + 1);
    d.drawStr(2, 11, buf);
    return;
  }
  snprintf(buf, sizeof(buf), "Auto-tune %u/%u", _aPhase + 1, (unsigned)A_COUNT);
  d.drawStr(2, 11, buf);
  drawRight(d, 126, 11, TITLE[_aPhase]);
}

void Tuner::drawAuto(U8G2 &d) {
  char buf[32], a[12], b[12];
  const ModeCfg &m = _mcfg[_slot];
  const MotorSetup &ms = _setup[_slot];
  const float lim = ms.dev >= 0 ? fminf(ms.limitV, 12.0f) : 5.0f;
  switch (_aPhase) {
    case A_TYPE:
      textRow(d, 0, "What does it drive?");
      textRow(d, 1, "Ends: runs between A, B");
      {
        const PointCfg &q = _pts[_slot];
        float lo = q.pt[0], hi = q.pt[0];
        for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
        fmtNum(a, sizeof(a), lo); fmtNum(b, sizeof(b), hi);
        snprintf(buf, sizeof(buf), "pts %s .. %s", a, b);
      }
      textRow(d, 2, buf);
      break;
    case A_CREEP:
      textRow(d, 0, "Hold ^: volts creep up");
      textRow(d, 1, "till it moves, both ways");
      if (_aSub == S_JOG) snprintf(buf, sizeof(buf), "Going to the middle...");
      else if (_aSub == S_STUCK) snprintf(buf, sizeof(buf), "Stopped: release ^, retry");
      else if (_aSub == S_DRIVE) snprintf(buf, sizeof(buf), "Now %+.2f V", _aDir * _aV);
      else {
        if (isnan(_aUp)) snprintf(a, sizeof(a), "--"); else snprintf(a, sizeof(a), "%.2f", _aUp);
        if (isnan(_aDn)) snprintf(b, sizeof(b), "--"); else snprintf(b, sizeof(b), "%.2f", _aDn);
        snprintf(buf, sizeof(buf), "Moved at ^ %s  v %s V", a, b);
      }
      textRow(d, 2, buf);
      break;
    case A_SPEEDS:
      textRow(d, 0, "Hold ^: 3 runs, then");
      snprintf(buf, sizeof(buf), _aEnds ? "it fits the model." : "fits it. Up to %.1f V.", _aKs + 0.9f * (lim - _aKs));
      textRow(d, 1, buf);
      fmtNum(a, sizeof(a), Can::slotVelocity(_slot));
      snprintf(buf, sizeof(buf), "Run %u/3  %s/s  n %d", (unsigned)(_aRun < 3 ? _aRun + 1 : 3), a, _aN);
      textRow(d, 2, buf);
      break;
    case A_FIT:
      snprintf(buf, sizeof(buf), "kS %.3g  kG %.3g", _aKs, _aKg); textRow(d, 0, buf);
      snprintf(buf, sizeof(buf), "kV %.3g  kA %.3g", _aKv, _aKa); textRow(d, 1, buf);
      snprintf(buf, sizeof(buf), "kP vel %.3g pos %.3g", _aKpV, _aKpP); textRow(d, 2, buf);
      break;
    case A_TEST: {
      const float lim2 = lim;
      if (_aEnds) textRow(d, 0, "Hold ^: steps 1/4 range");
      else { snprintf(buf, sizeof(buf), "Hold ^: spins to %.0f/s", roundf(0.6f * (lim2 - _aKs) / _aKv)); textRow(d, 0, buf); }
      textRow(d, 1, "Then: how did it look?");
      if (_aSub == S_DRIVE) {
        const float err = _aEnds ? Can::slotPosition(_slot) - _aSet : Can::slotVelocity(_slot) - _aSet;
        snprintf(buf, sizeof(buf), "err %+.3f  kP %.3g", err, _aEnds ? _aKpP : _aKpV);
      } else {
        snprintf(buf, sizeof(buf), "kP %.3g  kD %.3g", _aEnds ? _aKpP : _aKpV, _aEnds ? _aKdP : 0.0f);
      }
      textRow(d, 2, buf);
      break;
    }
    case A_DONE: {
      char c[12], e[12];
      gnum(a, sizeof(a), _aKs, 3); gnum(b, sizeof(b), _aKv, 3); gnum(c, sizeof(c), fabsf(_aKg) < 0.005f ? 0.0f : _aKg, 2);
      snprintf(buf, sizeof(buf), "kS %s kV %s kG %s", a, b, c); textRow(d, 0, buf);
      gnum(a, sizeof(a), _aKa, 2); gnum(c, sizeof(c), _aKpV, 2); gnum(e, sizeof(e), _aKpP, 3);
      snprintf(buf, sizeof(buf), "kA %s kP %s/%s", a, c, e); textRow(d, 1, buf);
      const AutoRun &p = _arun[_slot];
      if (!p.valid) { textRow(d, 2, "First run on this motor"); break; }
      // Headline = the change that is biggest against its own run-to-run noise
      // (kA from 50 Hz frames scatters ~30 %; the others repeat within ~5 %).
      const char *names[4] = {"Friction", "Speed kV", "Inertia", "Gravity"};
      const char *units[4] = {" V", "", "", " V"};
      const float noise[4] = {5, 5, 30, 5};
      const float olds[4] = {p.kS, p.kV, p.kA, p.kG}, news[4] = {_aKs, _aKv, _aKa, _aKg};
      int best = -1; float bestPct = 0, bestScore = 1.0f;
      for (int i = 0; i < 4; i++) {
        if (fabsf(olds[i]) < 1e-6f) continue;
        const float pct = (news[i] - olds[i]) / fabsf(olds[i]) * 100.0f;
        if (fabsf(pct) / noise[i] > bestScore) { bestScore = fabsf(pct) / noise[i]; bestPct = pct; best = i; }
      }
      if (best < 0) textRow(d, 2, "Same as last run");
      else {
        snprintf(buf, sizeof(buf), "%s %.2g>%.2g%s %+d%%", names[best], olds[best], news[best], units[best], (int)lroundf(bestPct));
        textRow(d, 2, buf);
      }
      break;
    }
  }
  static const char *const USE[2] = {"Use >", "Redo"};
  cells(d, 3, (_ptAutoReturn && _aPhase == A_FIT) ? USE : labelsFor(_aPhase), cellsFor(_aPhase), _aCol, true);
}

#endif // MOTOR_BUS_CAN
