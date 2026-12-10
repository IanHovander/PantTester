#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Shot profiles (stage 6): a shot a new member can tune without a timeline.
//
// Templates, each with three knobs:
//   Roller shot        roller + feeder   speed, feed %, feed time
//   Pivot + roller     pivot + roller    angle, speed, release (deg early)
//   Pivot+roll+feed    all three         angle, speed, feed %
// Events, not clocks: the feeder runs when the roller is at speed (3 %); the
// roller releases when the pivot passes "angle - release"; with a feeder, it
// feeds once the pivot is within 0.5 deg and the roller is at speed. The pivot
// follows the same trapezoid engine as A<->B (that motor's A<->B speed),
// position + velocity feedforward on its slot 1.
//
// Hold up = shoot (deadman: release stops everything). After a finished shot,
// push up = hit, down = miss. The coach then suggests ONE change: try a knob
// one step; if that still misses, undo it and try the other way; then the
// next knob. Hits keep the knobs; three in a row = locked in. Double click =
// the profile as text in a QR, to paste into robot code.
//
// Roles (which of M1-M3 is roller / pivot / feeder): click the top row.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "TunerUi.h"
#include <math.h>

using namespace TunerUi;

namespace {
  const char *const TMPL[3] = {"Roller shot", "Pivot+roller", "Pivot+roll+feed"};
  enum Knob : uint8_t { K_ANGLE, K_SPEED, K_RELEASE, K_FEED, K_FEEDT };
  const uint8_t KNOBS[3][3] = {{K_SPEED, K_FEED, K_FEEDT}, {K_ANGLE, K_SPEED, K_RELEASE}, {K_ANGLE, K_SPEED, K_FEED}};
  const char *const KNAME[5] = {"Angle", "Speed", "Release", "Feed", "Feed time"};
  const float KSTEP[5] = {2.0f, 2.0f, 2.0f, 0.1f, 0.1f};
  const float KMIN[5] = {-360.0f, 1.0f, 0.0f, 0.1f, 0.1f}, KMAX[5] = {360.0f, 100.0f, 90.0f, 1.0f, 3.0f};
  const int8_t ROLES[6][3] = {{1, 0, 2}, {0, 1, 2}, {2, 0, 1}, {0, 2, 1}, {1, 2, 0}, {2, 1, 0}};   // roller, pivot, feeder
  enum : uint8_t { SP_IDLE = 0, SP_MOVE, SP_FIRE, SP_DONE };
  constexpr float BAND_FRAC = 0.03f, AIM_TOL_DEG = 0.5f;
  constexpr uint32_t READY_MS = 100, EJECT_MS = 600, FEED3_MS = 500, MOVE_MAX_MS = 6000;

  float band(float rps) { return fmaxf(BAND_FRAC * fabsf(rps), 0.5f); }
  bool hasPivot(uint8_t t) { return t != 0; }
  bool hasFeeder(uint8_t t) { return t != 1; }
}

float &Tuner::shotKnob(uint8_t k) {
  switch (k) {
    case K_ANGLE: return _shot.angleDeg;
    case K_SPEED: return _shot.rps;
    case K_RELEASE: return _shot.releaseDeg;
    case K_FEED: return _shot.feedDuty;
    default: return _shot.feedS;
  }
}

void Tuner::shotFmt(char *b, size_t n, uint8_t k, float v) const {
  switch (k) {
    case K_ANGLE: case K_RELEASE: snprintf(b, n, "%g deg", v); break;
    case K_SPEED: snprintf(b, n, "%g rps", v); break;
    case K_FEED: snprintf(b, n, "%d %%", (int)lroundf(v * 100)); break;
    default: snprintf(b, n, "%.1f s", v); break;
  }
}

void Tuner::openShot() {
  _page = SHOTP;
  _spRow = 0; _spCoach = 0; _spState = SP_IDLE; _spArmed = false;
  _running = false;
  _lastUD = _lastLR = true;
}

void Tuner::shotRoles(int8_t &roller, int8_t &pivot, int8_t &feeder) const {
  const int8_t *r = ROLES[_shot.roles % 6];
  roller = r[0]; pivot = r[1]; feeder = r[2];
}

// Suggest one change after a shot (see the file comment).
void Tuner::shotCoach(bool hit) {
  _spShots++;
  if (hit) {
    _spHits++; _spStreak++;
    _spLastK = -1; _spTryK = -1;
    snprintf(_spTry, sizeof(_spTry), _spStreak >= 3 ? "Locked in: dbl-click = QR" : "Keep it: shoot again");
    return;
  }
  _spStreak = 0;
  const uint8_t *ks = KNOBS[_shot.tmpl % 3];
  bool undone = false;
  if (_spLastK >= 0) {                         // the last change didn't help: undo it
    float &v = shotKnob(ks[_spLastK]);
    v -= _spLastDelta;
    undone = true;
    markDirty();
    if (!_spTriedOpp) { _spTryK = _spLastK; _spTryDelta = -_spLastDelta; _spTriedOpp = true; }
    else { _spK = (uint8_t)((_spLastK + 1) % 3); _spTryK = _spK; _spTryDelta = KSTEP[ks[_spK]]; _spTriedOpp = false; }
  } else {
    _spTryK = _spK; _spTryDelta = KSTEP[ks[_spK]]; _spTriedOpp = false;
  }
  _spLastK = -1;
  const uint8_t k = ks[_spTryK];
  const bool up = _spTryDelta > 0;
  const float a = fabsf(_spTryDelta);
  char what[26];
  switch (k) {
    case K_ANGLE:   snprintf(what, sizeof(what), "aim %g deg %s", a, up ? "higher" : "lower"); break;
    case K_SPEED:   snprintf(what, sizeof(what), "%g rps %s", a, up ? "faster" : "slower"); break;
    case K_RELEASE: snprintf(what, sizeof(what), "release %g deg %s", a, up ? "sooner" : "later"); break;
    case K_FEED:    snprintf(what, sizeof(what), "feed %d%% %s", (int)lroundf(a * 100), up ? "harder" : "softer"); break;
    default:        snprintf(what, sizeof(what), "feed %.1fs %s", a, up ? "longer" : "shorter"); break;
  }
  snprintf(_spTry, sizeof(_spTry), "%s%s", undone ? "Undone. " : "Try: ", what);
}

void Tuner::stepShot(const JoyDirs &d) {
  const uint32_t now = millis();
  int8_t roller, pivot, feeder;
  shotRoles(roller, pivot, feeder);
  const uint8_t t = _shot.tmpl % 3;

  // ---- coach: answer, then apply / keep ----
  if (_spCoach == 1) {
    _running = false;
    if (!d.up && !d.down) _lastUD = false;
    else if (!_lastUD) { _lastUD = true; shotCoach(d.up); _spCoach = 2; _aCol = 0; }
    if (clicked()) _spCoach = 0;               // skip rating this one
    return;
  }
  if (_spCoach == 2) {
    _running = false;
    int e = lrEdge(d);
    if (e && _spTryK >= 0) _aCol = e > 0 ? 1 : 0;
    if (clicked()) {
      if (_spTryK >= 0 && _aCol == 0) {
        const uint8_t k = KNOBS[t][_spTryK];
        float &v = shotKnob(k);
        v = fminf(fmaxf(v + _spTryDelta, KMIN[k]), KMAX[k]);
        _spLastK = _spTryK; _spLastDelta = _spTryDelta;
        markDirty();
      } else if (_spTryK >= 0) {
        _spLastK = -1;                         // keep: shoot again as is
      }
      _spCoach = 0;
      _lastUD = true;
    }
    return;
  }

  // ---- shooting (top row, hold up) ----
  const bool hold = _spRow == 0 && !_j.buttonHeld() && _j.neutralSeen() && d.up && !d.leftEdge && !d.rightEdge;
  if (_spState == SP_IDLE) {
    if (!d.up) _spArmed = true;
    if (hold && _spArmed) {
      _spArmed = false;
      if (Can::slotDeviceId(roller) < 0) { message("Roller not on bus"); return; }
      if (hasPivot(t) && Can::slotDeviceId(pivot) < 0) { message("Pivot not on bus"); return; }
      if (hasFeeder(t) && Can::slotDeviceId(feeder) < 0) message("No feeder: feed by hand");
      if (!ensureGainsFor(roller, 0)) return;
      if (hasPivot(t) && !ensureGainsFor(pivot, 1)) return;
      _spSet = hasPivot(t) ? Can::slotPosition(pivot) : 0;
      _spVel = 0; _spMs = now; _spT0 = now; _spBandMs = 0;
      _spActA = _spActV = NAN; _spMin = 1e9f;
      _spState = SP_MOVE;
    }
  } else if (!hold) {                            // released: stop; rate it if it finished
    const bool done = _spState == SP_DONE;
    _spState = SP_IDLE;
    _running = false;
    if (done) { _spCoach = 1; _lastUD = true; }
    else message("Stopped early");
    return;
  }

  if (_spState != SP_IDLE) {
    _running = true;
    const float goal = _shot.angleDeg / 360.0f;
    const float pPos = hasPivot(t) ? Can::slotPosition(pivot) : 0;
    const float rVel = Can::slotVelocity(roller);
    // pivot profile (A<->B engine, that motor's A<->B speed)
    if (hasPivot(t)) {
      float dt = (now - _spMs) / 1000.0f;
      if (dt > 0.05f) dt = 0.05f;
      _spMs = now;
      const float vmax = fabsf(_mcfg[pivot].abVel), acc = vmax / 0.25f;
      const float dist = goal - _spSet, dir = dist >= 0 ? 1.0f : -1.0f;
      const float vWant = dir * fminf(vmax, sqrtf(2.0f * acc * fabsf(dist)));
      float dv = vWant - _spVel;
      if (dv > acc * dt) dv = acc * dt;
      if (dv < -acc * dt) dv = -acc * dt;
      _spVel += dv; _spSet += _spVel * dt;
      if ((goal - _spSet) * dir <= 0 || fabsf(goal - _spSet) < 1e-4f) { _spSet = goal; _spVel = 0; }
    }
    const bool rollerOn = (t != 1 && _spState <= SP_FIRE) || (t == 1 && _spState == SP_FIRE);
    const bool ready = rollerOn && fabsf(rVel - _shot.rps) < band(_shot.rps);
    if (ready) { if (!_spBandMs) _spBandMs = now ? now : 1; } else _spBandMs = 0;
    const bool atSpeed = _spBandMs && now - _spBandMs >= READY_MS;

    if (_spState == SP_MOVE) {
      bool fire = false;
      if (t == 0) fire = atSpeed;
      else if (t == 1) {
        const float dirTravel = _spVel != 0 ? (_spVel > 0 ? 1.0f : -1.0f) : (goal - pPos >= 0 ? 1.0f : -1.0f);
        const float relPos = goal - dirTravel * _shot.releaseDeg / 360.0f;
        fire = dirTravel * (pPos - relPos) >= 0;
      } else {
        fire = atSpeed && fabsf(pPos - goal) * 360.0f < AIM_TOL_DEG;
      }
      if (fire) {
        _spState = SP_FIRE; _spPhaseMs = now;
        if (hasPivot(t)) _spActA = pPos * 360.0f;
        if (t != 1) _spActV = rVel;
      } else if (now - _spT0 > MOVE_MAX_MS) {
        message(t == 1 ? "Never reached release" : "Never ready: speed?", 2500);
        _spState = SP_IDLE; _running = false;
        return;
      }
    } else if (_spState == SP_FIRE) {
      const uint32_t in = now - _spPhaseMs;
      if (t != 1 && rVel < _spMin) _spMin = rVel;
      if (t == 1 && in >= 300 && isnan(_spActV)) _spActV = rVel;
      const uint32_t len = t == 0 ? (uint32_t)(_shot.feedS * 1000) : t == 1 ? EJECT_MS : FEED3_MS;
      if (in >= len) _spState = SP_DONE;
    }
    return;
  }

  // ---- settings (not shooting) ----
  _running = false;
  if (udMove(d, _spRow, 4)) _spArmed = false;
  if (_spRow == 0) {
    _repDir = 0;
    int e = lrEdge(d);
    if (e) { _shot.tmpl = (uint8_t)((_shot.tmpl + (e > 0 ? 1 : 2)) % 3); _spK = 0; _spLastK = -1; markDirty(); }
    if (clicked()) { _shot.roles = (uint8_t)((_shot.roles + 1) % 6); markDirty(); }
  } else {
    int s = repeatStep();
    if (s) {
      const uint8_t k = KNOBS[t][_spRow - 1];
      float &v = shotKnob(k);
      const float step = (k == K_SPEED || k == K_ANGLE) && millis() - _repStartMs >= 1500 ? 5 * KSTEP[k] : KSTEP[k];
      v = fminf(fmaxf(roundf((v + s * step) / KSTEP[k]) * KSTEP[k], KMIN[k]), KMAX[k]);
      _spLastK = -1;                            // a hand edit isn't the coach's change
      markDirty();
    }
  }
}

// Commands for every role, every loop while shooting.
void Tuner::shotDrive() {
  int8_t roller, pivot, feeder;
  shotRoles(roller, pivot, feeder);
  const uint8_t t = _shot.tmpl % 3;
  constexpr uint32_t REFRESH = 300;
  const bool rollerOn = (t != 1 && _spState <= SP_FIRE) || (t == 1 && _spState == SP_FIRE);
  if (rollerOn) Can::setTestControl(roller, Can::Ctl::Velocity, _shot.rps, 0, REFRESH);
  else          Can::setTestControl(roller, Can::Ctl::Duty, 0.0f, 0, REFRESH);
  if (hasPivot(t)) Can::setTestControl(pivot, Can::Ctl::Position, _spSet, 1, REFRESH, _spVel);
  if (hasFeeder(t)) {
    const float duty = _spState == SP_FIRE ? _shot.feedDuty : 0.0f;
    Can::setTestControl(feeder, Can::Ctl::Duty, duty, 0, REFRESH);
  }
}

void Tuner::shotHeader(U8G2 &d) {
  char buf[28];
  int8_t roller, pivot, feeder;
  shotRoles(roller, pivot, feeder);
  const uint8_t t = _shot.tmpl % 3;
  if (_spState != SP_IDLE) {
    static const char *const ST[4] = {"", "Aim / spin", "FIRE", "Done: let go"};
    d.drawStr(2, 11, ST[_spState]);
    if (hasPivot(t)) snprintf(buf, sizeof(buf), "%.1fdeg %.0f/s", Can::slotPosition(pivot) * 360.0f, Can::slotVelocity(roller));
    else snprintf(buf, sizeof(buf), "%.1f/s", Can::slotVelocity(roller));
    drawRight(d, 126, 11, buf);
    return;
  }
  if (t == 0) snprintf(buf, sizeof(buf), "R=M%d F=M%d", roller + 1, feeder + 1);
  else if (t == 1) snprintf(buf, sizeof(buf), "P=M%d R=M%d", pivot + 1, roller + 1);
  else snprintf(buf, sizeof(buf), "P%d R%d F%d", pivot + 1, roller + 1, feeder + 1);
  d.drawStr(2, 11, buf);
  snprintf(buf, sizeof(buf), "hit %d/%d", _spHits, _spShots);
  drawRight(d, 126, 11, buf);
}

void Tuner::drawShot(U8G2 &d) {
  char buf[32], v[16];
  const uint8_t t = _shot.tmpl % 3;
  if (_spCoach) {
    if (_spCoach == 1) snprintf(buf, sizeof(buf), "Shot %d done. Result?", _spShots + 1);
    else if (_spStreak) snprintf(buf, sizeof(buf), "Shot %d: HIT  (%d in a row)", _spShots, _spStreak);
    else snprintf(buf, sizeof(buf), "Shot %d: miss  (hits %d/%d)", _spShots, _spHits, _spShots);
    textRow(d, 0, buf);
    if (t == 0) snprintf(buf, sizeof(buf), "fed at %.1f/s, dip %.0f%%", _spActV,
                         _shot.rps ? (_spActV - _spMin) / fabsf(_shot.rps) * 100 : 0.0f);
    else if (t == 1) snprintf(buf, sizeof(buf), "released at %.1f deg %.0f/s", _spActA, _spActV);
    else snprintf(buf, sizeof(buf), "fed at %.1f deg, %.1f/s", _spActA, _spActV);
    textRow(d, 1, buf);
    if (_spCoach == 1) {
      textRow(d, 2, "^ = hit     v = miss");
      textRow(d, 3, "click = don't rate");
    } else {
      textRow(d, 2, _spTry);
      static const char *const AK[2] = {"Apply", "Keep"};
      static const char *const OK1[1] = {"OK"};
      if (_spTryK >= 0) cells(d, 3, AK, 2, _aCol, true);
      else cells(d, 3, OK1, 1, 0, true);
    }
    return;
  }
  valueRow(d, 0, "Shoot ^", TMPL[t], _spRow == 0, true);
  for (int r = 0; r < 3; r++) {
    const uint8_t k = KNOBS[t][r];
    shotFmt(v, sizeof(v), k, shotKnob(k));
    valueRow(d, r + 1, KNAME[k], v, _spRow == r + 1, true);
  }
}

#endif // MOTOR_BUS_CAN
