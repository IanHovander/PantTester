#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Points mode (replaces A <-> B; mode value AB): teach set points, then move
// between them with Motion Magic, and tune it.
//
// Page: a track with the points (A, B, C ...) and the live position; chips
//   [A][B]..[+][Set][Tune][fix][PID] along the bottom. Left/right picks one.
//   On a point: hold UP = go there (release = stop), click = teach it
//   (left/right jogs, click sets it here, long press cancels), down then
//   click = delete it (2 points stay).  "+" = add a point here (gone at 4).
//   Letters follow the track (12-10): A is the lowest; teaching a point
//   past another re-letters them. PID = every gain and the profile.
// Motion: 2026 motors get MotionMagicVoltage on PID slot 1 with the profile
//   (MotionMagicCruiseVelocity / Acceleration / Jerk) and gains written to
//   the motor; gravity is added by the PantTester as feedforward volts
//   (elevator: kG; arm: kG * cos(angle from level)). 2025 motors: the same
//   trapezoid generated here, sent as PositionVoltage + velocity feedforward.
//
// Tune wizard (CTRE / WPILib order: feedforward first, then feedback):
//   1 Mechanism: spins free / elevator / arm.
//   2 Model: the auto-tune measures kS, kG, kV, kA between the outer points
//     (or "Use last" run).
//   3 Arm only: jog the arm level, click (cosine gravity reference).
//   4 Profile from the model and the output limit: cruise = 70 % of the
//     speed the volts allow, acceleration = 70 % of what is left at cruise
//     (kA), jerk = acceleration / 0.05 s (S-curve: no kick).
//   5 Refine: hold up; it moves between A and B, measuring overshoot, lag
//     behind the profile and oscillation after each move, and adjusts kP / kD
//     (overshoot or ringing -> kP x0.7, kD up; sluggish -> kP x1.4) until two
//     moves in a row are clean (max 10).
//   6 Result: Save keeps it (gains slot 1, profile, gravity) for robot code.
//
// Safety (12-09):
//   - Soft limits on the motor itself (points + 5 %) for every Points move;
//     off for teaching and for every other page.
//   - Watchdog: a move stops if the mechanism falls far behind the profile
//     (blocked / too heavy) or heads past the end of the points.
//   - Refine starts gentle: 25 % speed with just enough stator current for
//     it (+50 %), then 50 %, then the full profile and the motor's own limit.
//   - Zero (where 0 is): hard stop = rest it on its stop and click, every
//     power-up (moves are locked until then); or a remote CANcoder (absolute,
//     nothing to do). Arm: 0 = level, by jogging it level or typing the
//     stop's angle, so robot code can use Arm_Cosine as is.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include "TunerGfx.h"
#include <math.h>
#include <time.h>
#include <Preferences.h>

using namespace TunerUi;

namespace {
  const char *const MECH[3] = {"Spins", "Elevator", "Arm"};
  constexpr uint32_t RUN_REFRESH = 300;
  constexpr int MAX_MOVES = 40;   // whole Refine (Auto: up to 12 changes per speed)
  constexpr float AMPS_PER_VOLT = 30.5f;   // Kraken X60: 366 A stall at 12 V (winding ~0.033 ohm)
  const float STAGE_SCALE[3] = {0.25f, 0.5f, 1.0f};

  float sgn(float x) { return x > 0 ? 1.0f : x < 0 ? -1.0f : 0.0f; }
  // 3 significant digits, no leading zero (0.0848 -> ".0848"): tight rows.
  void g3(char *b, size_t n, float v, int sig = 3) {
    char t[16]; snprintf(t, sizeof(t), "%.*g", sig, v);
    if (t[0] == '0' && t[1] == '.') snprintf(b, n, "%s", t + 1);
    else if (t[0] == '-' && t[1] == '0' && t[2] == '.') snprintf(b, n, "-%s", t + 2);
    else snprintf(b, n, "%s", t);
  }
  constexpr float JERK_MAX = 9999.0f;   // the Kraken clamps MotionMagicJerk here (readback 12-09)
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
uint32_t Tuner::exportNow() {
  const time_t t = time(nullptr);
  return t > 1700000000 ? (uint32_t)t : 0;   // set by the laptop (!time), else unknown
}

float Tuner::ptGravity(float pos) const {
  const PointCfg &q = _pts[_slot];
  if (q.mech == 1) return q.kG;
  if (q.mech == 2) return q.kG * cosf(2.0f * (float)M_PI * (pos - q.level));
  return 0.0f;
}

// "On the spot": 0.2 % of the points' span, at least 0.005 rot.
float Tuner::ptHoldBand() const {
  float lo, hi; ptRange(lo, hi);
  return fmaxf(0.002f * (hi - lo), 0.005f / rotR());
}

void Tuner::ptRange(float &lo, float &hi) const {
  const PointCfg &q = _pts[_slot];
  lo = hi = q.pt[0];
  for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
}

float Tuner::ptTol() const {
  float lo, hi; ptRange(lo, hi);
  return fmaxf(0.01f * (hi - lo), 0.01f / rotR());
}

bool Tuner::ptNeedsHome() const { return _pts[_slot].ref == 1 && _pts[_slot].mech != 0 && !_homed[_slot]; }

// Soft limits on the motor: the points' range + 5 % (it refuses to drive
// further out on its own, whatever we send). Rewritten at each move start.
// Travel window = points +- 5 % (at least 0.02). Sent as flags with every
// command (Can::setTravelLimits), never saved in the motor: unplugging the
// PantTester mid-tune leaves nothing behind. Off = also clear saved soft
// limits an older firmware may have left on.
void Tuner::ptSoftLimits(bool on) {
  const int dev = Can::slotDeviceId(_slot);
  if (!on) {
    if (_travelOn[_slot]) { Can::setTravelLimits(_slot, false); _travelOn[_slot] = false; }
    if (_softDev[_slot] >= 0 && dev == _softDev[_slot]) {
      Can::ConfigParam p[2] = {Can::cfgInt(Kraken::Cfg::FWD_SOFT_EN, 0), Can::cfgInt(Kraken::Cfg::REV_SOFT_EN, 0)};
      if (Can::configWrite(_slot, p, 2) != 0) { message("Soft limit off failed"); return; }
    }
    _softDev[_slot] = -1;
    return;
  }
  if (dev < 0) return;
  float lo, hi; ptRange(lo, hi);
  const float m = fmaxf(0.05f * (hi - lo), 0.02f / rotR());
  const LimCfg &L = _lim[_slot];
  if (L.ends) {                          // the real ends (+ the slack ptInEnds allows a spot)
    const float k = fmaxf(0.01f * (L.hi - L.lo), 0.01f / rotR());
    Can::setTravelLimits(_slot, true, L.lo - k, L.hi + k);
  }
  else Can::setTravelLimits(_slot, true, lo - m, hi + m);
  _travelOn[_slot] = true;
}

// Where a trapezoid move from -> goal (v max, a accel) is t s after the start.
static float trapPos(float from, float goal, float t, float v, float a) {
  const float D = fabsf(goal - from), dir = goal >= from ? 1.0f : -1.0f;
  if (t <= 0 || D < 1e-6f) return from;
  float ta = v / a, s;
  const float da = 0.5f * a * ta * ta;
  if (2 * da > D) {                     // triangle
    ta = sqrtf(D / a);
    if (t <= ta) s = 0.5f * a * t * t;
    else if (t < 2 * ta) { const float r = 2 * ta - t; s = D - 0.5f * a * r * r; }
    else s = D;
  } else {
    const float tc = (D - 2 * da) / v;
    if (t <= ta) s = 0.5f * a * t * t;
    else if (t <= ta + tc) s = da + v * (t - ta);
    else if (t < 2 * ta + tc) { const float r = 2 * ta + tc - t; s = D - 0.5f * a * r * r; }
    else s = D;
  }
  return from + dir * s;
}

// Move watchdog. False = stop now (message shown). The reference runs on
// the clock (not loop counts), so a slow loop can't make it trip.
// The cruise speed the motor can really hold: a profile faster than the volt
// limit allows (stale gains, a lowered limit) falls behind and trips the
// stuck watchdog. 90 % of (limit - kS - kG) / kV.
float Tuner::ptCruise() const {
  const PointCfg &q = _pts[_slot];
  const float *g = _cfg[_slot].gains[1];
  float v = q.cruise * _ptScale * ptSpeedK();   // Limits page: speed %
  if (g[4] > 1e-4f && _setup[_slot].dev >= 0) {
    const float room = _setup[_slot].limitV - g[3] - fabsf(q.kG);
    if (room > 0) v = fminf(v, 0.9f * room / g[4]);
  }
  return fmaxf(v, 0.05f / rotR());
}

bool Tuner::ptWatch(float pos) {
  float lo, hi; ptRange(lo, hi);
  const float span = fmaxf(hi - lo, 0.05f / rotR());
  const uint32_t now = millis();
  const char *why = nullptr;
  // Heading out past the points (farther from the goal than where it started).
  if ((pos > hi + 0.15f * span || pos < lo - 0.15f * span) &&
      fabsf(pos - _ptGoal) > fabsf(_ptFrom - _ptGoal) + 0.05f * span) why = "Past the end: stop";
  // Far behind (or ahead of) the profile for 0.4 s: blocked, binding, too heavy.
  const PointCfg &q = _pts[_slot];
  const float v = ptCruise(), a = ptAccel();
  // The profile clock starts when the motor does: enabling and the config
  // write take ~0.2 s, and a fast profile would be "far ahead" by then.
  if (!_ptGoMs && (fabsf(pos - _ptFrom) > 0.01f / rotR() || now - _ptT0 > 1000)) _ptGoMs = now;
  const uint32_t t0 = _ptGoMs ? _ptGoMs : now;
  const float t = (now - t0) / 1000.0f - (q.jerk > 0 ? 0.5f * a / fminf(q.jerk * _ptScale, JERK_MAX) : 0.0f);
  const float ref = trapPos(_ptFrom, _ptGoal, t, v, a);
  const float lim = fmaxf(0.3f * fabsf(_ptGoal - _ptFrom), fmaxf(5.0f * ptTol(), 0.05f / rotR()));
  if (fabsf(pos - ref) > lim) {
    if (!_ptBadMs) _ptBadMs = now;
    else if (now - _ptBadMs > 400) {
      // Say why when the motor can tell: pushing at its current limit = blocked
      // or too heavy for this stage; otherwise binding or a bad model.
      Kraken::Elec e;
      const bool atLim = Can::slotElec(_slot, e) && e.faultMs && (e.faults & Kraken::Fault::STATOR_LIMIT);
      why = atLim ? "Stuck at amp limit" : "Stuck? stopped";
    }
  } else _ptBadMs = 0;
  { // Supply collapsing under the move: stop before the motor browns out again.
    Kraken::Elec e;
    if (Can::slotElec(_slot, e) && e.faultMs && (e.faults & Kraken::Fault::BROWNOUT)) why = "Brownout: stopped";
  }
  if (!why && _lim[_slot].ends && !ptInEnds(pos, fmaxf(0.01f * (_lim[_slot].hi - _lim[_slot].lo), 0.01f / rotR())) &&
      fabsf(pos - _ptGoal) > fabsf(_ptFrom - _ptGoal)) why = "Past an end: stop";
  if (!why) why = ptSafety(pos);
  if (!why) return true;
  _ptFault = true; _ptArmed = false; _running = false; _pwMoving = false; _ptBadMs = 0;
  message(why, 3000);
  return false;
}

// Move the position frame by delta: the motor's position and everything
// stored with it (points, level, home) shift together; nothing moves.
void Tuner::ptShift(float delta) {
  PointCfg &q = _pts[_slot];
  if (Can::setPosition(_slot, Can::slotPosition(_slot) + delta) != 0) { message("Set position failed"); return; }
  for (int i = 0; i < q.n; i++) q.pt[i] += delta;
  q.level += delta; q.home += delta;
  _ptCfgDev = -1;
  markDirty();
}

// Gentle refine stages: 25 % / 50 % speed with a stator current limit just
// above what those moves need; stage 2 = full profile, the motor's own limit.
void Tuner::ptStageApply() {
  _ptScale = STAGE_SCALE[_pwStage];
  _ptCfgDev = -1;                          // profile rewritten (scaled) at the next move
  MotorSetup &m = _setup[_slot];
  const PointCfg &q = _pts[_slot];
  const float *g = _cfg[_slot].gains[1];
  if (_pwStatorOrig < 0) {                 // remember the motor's own limit, also in flash
    _pwStatorOrig = m.stator;
    Preferences p; char key[8]; snprintf(key, sizeof(key), "sr%d", _slot);
    if (p.begin("tuner", false)) { p.putFloat(key, m.stator); p.end(); }
  }
  if (_pwStage >= 2) { ptRestoreStator(); _ptScale = 1.0f; _pwCurA = m.stator; return; }
  const float vT = g[3] + fabsf(q.kG) + q.kA * q.accel * _ptScale;   // torque volts for these moves
  const float cap = _pwStatorOrig > 0 ? _pwStatorOrig : 120.0f;
  const float a = fminf(fmaxf(1.5f * AMPS_PER_VOLT * vT + 10.0f, 20.0f), cap);
  Can::ConfigParam c[2] = {Can::cfgFloat(Kraken::Cfg::STATOR_LIMIT, a), Can::cfgInt(Kraken::Cfg::STATOR_LIMIT_EN, 1)};
  if (Can::configWrite(_slot, c, 2) == 0) _pwCurA = a; else message("Current limit failed");
}

void Tuner::ptRestoreStator() {
  _ptScale = 1.0f;
  _ptCfgDev = -1;
  if (_pwStatorOrig < 0) return;
  const float a = _pwStatorOrig;
  Can::ConfigParam c[2] = {Can::cfgFloat(Kraken::Cfg::STATOR_LIMIT, a > 0 ? a : 120.0f), Can::cfgInt(Kraken::Cfg::STATOR_LIMIT_EN, a > 0 ? 1 : 0)};
  if (Can::configWrite(_slot, c, 2) == 0) {
    Preferences p; char key[8]; snprintf(key, sizeof(key), "sr%d", _slot);
    if (p.begin("tuner", false)) { p.remove(key); p.end(); }
    _pwStatorOrig = -1;
  }   // else: left in flash, put back when the motor is read next
}

// Remote CANcoder as the motor's sensor (absolute: no homing). The points
// keep their place: the frame change is measured and applied to them.
bool Tuner::ptCancoderSetup(uint8_t id, float ccRatio) {
  MotorSetup &m = _setup[_slot];
  PointCfg &q = _pts[_slot];
  if (!(m.dev >= 0 && m.dev == Can::slotDeviceId(_slot))) { message("Settings not read"); return false; }
  const float total = m.ratio, before = Can::slotPosition(_slot);
  Can::ConfigParam p[4] = {Can::cfgInt(Kraken::Cfg::FB_REMOTE_ID, id), Can::cfgFloat(Kraken::Cfg::ROTOR_TO_SENSOR, total / ccRatio),
                           Can::cfgFloat(Kraken::Cfg::SENSOR_TO_MECH, ccRatio), Can::cfgInt(Kraken::Cfg::FB_SOURCE, 1)};
  if (Can::configWrite(_slot, p, 4) != 0) { message("Write failed"); return false; }
  // Found? The missing-sensor fault isn't readable as a config (checked
  // 12-09), but a Talon without its remote sensor reports exactly 0.000.
  // So: a CTRE sensor with that ID on the bus, or a live (nonzero) position.
  const uint32_t tw = millis();
  delay(300);                            // status frames from the new sensor
  bool live = false;
  for (int i = 0; i < 8 && !live; i++) { delay(60); live = Can::slotPosition(_slot) != 0.0f; }
  // 2026 firmware also reports it directly (fault bit 11, found 12-09):
  // trust a fault frame sent after the write over the guesses above.
  int faultSays = -1;                    // -1 unknown, 0 present, 1 missing
  {
    Kraken::Elec e;
    for (int i = 0; i < 10 && faultSays < 0; i++) {
      if (Can::slotElec(_slot, e) && e.faultMs && (int32_t)(e.faultMs - tw) > 150)
        faultSays = (e.faults & Kraken::Fault::REMOTE_SENSOR) ? 1 : 0;
      else delay(60);
    }
  }
  bool seen = false;
  {
    static Can::DevInfo dl[48];
    const int nd = Can::robotDevices(dl, 48);
    for (int i = 0; i < nd; i++)
      if (dl[i].mfr == FrcCan::MFR_CTRE && dl[i].num == id && dl[i].type != FrcCan::DT_MOTOR_CONTROLLER && !dl[i].lost) seen = true;
  }
  if (faultSays == 1 || (faultSays < 0 && !live && !seen)) {
    Can::ConfigParam b[3] = {Can::cfgInt(Kraken::Cfg::FB_SOURCE, 0), Can::cfgFloat(Kraken::Cfg::SENSOR_TO_MECH, total),
                             Can::cfgFloat(Kraken::Cfg::ROTOR_TO_SENSOR, 1.0f)};
    Can::configWrite(_slot, b, 3);
    char t[24]; snprintf(t, sizeof(t), "No CANcoder %d", id);
    message(t, 3000);
    return false;
  }
  const float delta = Can::slotPosition(_slot) - before;
  for (int i = 0; i < q.n; i++) q.pt[i] += delta;
  q.level += delta;
  m.fbSrc = 1; m.fbId = id; m.s2m = ccRatio;
  q.ref = 2; q.ccId = id; q.ccRatio = ccRatio;
  _homed[_slot] = true;
  _ptCfgDev = -1;
  markDirty();
  message("CANcoder in use", 2000);
  ptWizEnter(q.mech == 2 ? W_LEVEL : W_ENDS);
  return true;
}

bool Tuner::ptUseMM() const { return Can::slotProto(_slot) == Kraken::Proto::Y2026; }

// Gains (slot 1, kG 0: gravity is our feedforward) and the profile -> motor.
bool Tuner::ptWriteMotion() {
  const PointCfg &q = _pts[_slot];
  const float *g = _cfg[_slot].gains[1];
  const float gains[7] = {g[0], g[1], g[2], g[3], g[4], q.kA, 0.0f};
  if (Can::writeGains(_slot, 1, gains, 7) != 0) return false;
  _gainsDev[_slot][1] = (int8_t)Can::slotDeviceId(_slot);
  if (ptUseMM()) {
    const float s = _ptScale;   // < 1 for the gentle refine stages
    Can::ConfigParam p[3] = {Can::cfgFloat(Kraken::Cfg::MM_CRUISE, ptCruise()), Can::cfgFloat(Kraken::Cfg::MM_ACCEL, ptAccel()),
                             Can::cfgFloat(Kraken::Cfg::MM_JERK, fminf(q.jerk * s, JERK_MAX))};
    if (Can::configWrite(_slot, p, 3) != 0) return false;
  }
  _ptCfgDev = (int8_t)Can::slotDeviceId(_slot);
  _ptCruiseW = ptCruise(); _ptAccelW = ptAccel();
  return true;
}

// Trapezoid toward `goal` (2025 fallback; also our reference for timing).
void Tuner::ptProfile(float goal, float dt) {
  const PointCfg &q = _pts[_slot];
  const float vmax = ptCruise(), acc = ptAccel();
  const float dist = goal - _qSet, dir = dist >= 0 ? 1.0f : -1.0f;
  const float vWant = dir * fminf(vmax, sqrtf(2.0f * acc * fabsf(dist)));
  float dv = vWant - _qVel;
  if (dv > acc * dt) dv = acc * dt;
  if (dv < -acc * dt) dv = -acc * dt;
  _qVel += dv; _qSet += _qVel * dt;
  if ((goal - _qSet) * dir <= 0 || fabsf(goal - _qSet) < 1e-4f) { _qSet = goal; _qVel = 0; }
}

// Expected profile time for a move of `dist` (trapezoid / triangle).
static float profileTime(float dist, float vc, float a) {
  dist = fabsf(dist);
  if (vc <= 0 || a <= 0) return 1.0f;
  return dist > vc * vc / a ? dist / vc + vc / a : 2.0f * sqrtf(dist / a);
}

// Refuses when the motor is far outside its points (more than the points'
// span, at least 0.5 rot): the zero was lost (motor restarted, spun in
// another mode, slipped), and driving all the way back is never what's wanted.
// Far outside the points (more than their span, at least 0.5 rot): the zero
// was lost (motor restarted, spun in another mode, slipped) or it really is
// out there. by = how far outside.
bool Tuner::ptFarOff(float &by) const {
  float lo, hi; ptRange(lo, hi);
  const float far = fmaxf(hi - lo, 0.5f / rotR()), pos = Can::slotPosition(_slot);
  by = pos < lo ? lo - pos : pos > hi ? pos - hi : 0;
  return pos < lo - far || pos > hi + far;
}

// A Kraken that lost power counts from 0 again: reading ~0 while the points
// are nowhere near 0 most likely means that, not a real trip out there.
bool Tuner::ptRestarted() const {
  float lo, hi; ptRange(lo, hi);
  const float pos = Can::slotPosition(_slot), m = fmaxf(hi - lo, 0.5f / rotR());
  return fabsf(pos) < 0.05f * m && (lo > m || hi < -m);
}

// Refuses when the motor is far outside its points (ptFarOff): driving all
// the way back is never done unasked. It opens the off-the-points screen
// instead, where "go back slowly" calls this with slowBack.
bool Tuner::ptStartMove(float goal, bool slowBack) {
  float by;
  if (!slowBack && _pts[_slot].mech != 0 && !_lim[_slot].ends) {   // elevator / arm: ends first
    _running = false;
    openPtLim(1);
    message("Set the ends first", 2500);
    return false;
  }
  if (!ptInEnds(goal)) {                                         // can't get there: the ends stop it
    _running = false;
    char b[22]; snprintf(b, sizeof(b), "%c is past an end", 'A' + _ptSel); message(b, 2500);
    return false;
  }
  if (!slowBack && ptFarOff(by)) {
    _running = false;
    _ptOff = true; _ptOffGo = false;
    _ptOffRow = ptRestarted() ? 0 : 1;
    return false;
  }
  _ptJog = 0;
  _ptMM = ptUseMM();              // decided once per move, never mid-move
  _ptGoal = goal;
  _qSet = _ptFrom = Can::slotPosition(_slot);
  _qVel = 0;
  _qMs = millis();
  _ptBadMs = 0;
  ptSoftLimits(true);
  _ptT0 = millis();
  _ptGoMs = 0;
  mvReset();
  _ptOnSpot = false; _ptPushDir = 0; _ptStillMs = _ptT0; _ptBreak = 0; _ptStall = 0;
  return true;
}

// Called from drive() while running on the Points page.
void Tuner::pointsDrive() {
  const float pos = Can::slotPosition(_slot);
  const bool jogging = _ptTeach || _ptEndTeach >= 0 || (_ptWiz && (_pwPhase == W_LEVEL || (_pwPhase == W_POINTS && _pwSub > 0)));
  if (!jogging) _ptJog = 0;
  if (_ptJog) {   // teaching: voltage jog, gravity held
    const MotorSetup &m = _setup[_slot];
    const float t = (millis() - _ptJogMs) / 1000.0f;
    const float ks = _arun[_slot].valid ? _arun[_slot].kS : 0.2f;
    float v = ptGravity(pos) + _ptJog * (ks + fminf(0.3f + 0.6f * t, 2.0f));
    if (_ptEndTeach >= 0) {   // finding the ends: a slow, steady creep (10 % of cruise) whatever the load
      const float kV = _cfg[_slot].gains[1][4] > 1e-4f ? _cfg[_slot].gains[1][4] : (_arun[_slot].valid ? _arun[_slot].kV : 0);
      const float sp = fmaxf(0.1f * _pts[_slot].cruise, 0.05f / rotR()) * fminf(t / 0.5f, 1.0f);
      v = kV > 0 ? ptGravity(pos) + _ptJog * (ks + kV * sp) : ptGravity(pos) + _ptJog * (ks + fminf(0.3f * t, 0.5f));
    }
    const float lim = m.dev >= 0 ? m.limitV : 4.0f;
    v = fmaxf(-lim, fminf(lim, v));
    const LimCfg &L = _lim[_slot];
    if (L.ends && _ptEndTeach < 0) {   // nearing an end: creep (just over friction), so it can't coast past
      const float left = _ptJog > 0 ? L.hi - pos : pos - L.lo;
      const float zone = fmaxf(0.1f * (L.hi - L.lo), 0.2f / rotR());
      if (left < zone) v = ptGravity(pos) + _ptJog * (ks * 1.1f + 0.1f);
    }
    if (L.ends && _ptEndTeach < 0 && ((_ptJog > 0 && pos >= L.hi) || (_ptJog < 0 && pos <= L.lo))) {
      // At an end: push no further; if it coasted past, ease back in.
      const float past = _ptJog > 0 ? pos - L.hi : L.lo - pos;
      const float k = fmaxf(0.01f * (L.hi - L.lo), 0.01f / rotR());
      v = ptGravity(pos) - (past > k ? _ptJog * (ks * 1.1f + 0.1f) : 0.0f);
      static uint32_t said = 0;
      if (millis() - said > 2000) { said = millis(); message("At the end", 1500); }
    }
    // A remote sensor that counts the wrong way would run away under
    // position control: check it on every jog (motor pushes +, sensor -).
    if (m.fbSrc == 1 && t > 0.15f && Can::slotVelocity(_slot) * _ptJog < -0.02f / rotR()) {
      _ptJog = 0; _running = false; _ptFault = true;
      if (writeCfgI(Kraken::Cfg::INVERTED, _setup[_slot].inverted ? 0 : 1) == 0) {
        _setup[_slot].inverted = !_setup[_slot].inverted;
        message("Sensor backwards: motor flipped", 3000);
      } else message("Sensor backwards!", 3000);
      return;
    }
    Can::setTestControl(_slot, Can::Ctl::Voltage, v, 0, RUN_REFRESH);
    return;
  }
  float ff = ptGravity(pos);
  float dt = (millis() - _qMs) / 1000.0f;   // our profile: the 2025 setpoint, and the watchdog's reference
  if (dt > 0.05f) dt = 0.05f;
  _qMs = millis();
  ptProfile(_ptGoal, dt);
  // Finishing on the spot: once the profile has stopped, the motor's own kS
  // (applied with the profile's velocity) is gone, and kP alone can't beat
  // friction near the goal: it stalls short. If it stalls outside the hold
  // band, creep in: push toward the goal while it's stopped, starting at kS and
  // growing until it breaks loose; coast while it moves; stop for good once it
  // reaches or crosses the goal. It never pushes the other way, so it can't
  // oscillate (kS is a breakaway force: a steady push flies past, and +/-kS
  // around the goal hunts). Stalling short at all means kP is too soft for
  // the friction (stall distance ~ friction / kP): the end message says so.
  if (_qSet == _ptGoal && _qVel == 0.0f && !_ptOnSpot) {
    constexpr uint32_t NUDGE_MAX_MS = 3000;  // still not there (blocked): give up, kP holds
    constexpr float RAMP_VPS = 0.4f;         // push growth while stuck, V/s
    const uint32_t tnow = millis();
    const float e = _ptGoal - pos, vel = Can::slotVelocity(_slot), creep = 0.3f / rotR();
    const int8_t d = (int8_t)sgn(e);
    const float ks = _cfg[_slot].gains[1][3];
    if (!_ptPushDir) {                                   // wait till it has stopped, then look
      if (fabsf(vel) >= 0.05f / rotR()) _ptStillMs = tnow;
      else if (tnow - _ptStillMs >= 40) {
        if (fabsf(e) <= ptHoldBand()) _ptOnSpot = true;  // close enough: done
        else if (fabsf(e) < 0.5f * fabsf(_ptGoal - _ptFrom)) {
          _ptPushDir = d; _ptTapMs = _ptRampMs = tnow; _ptPush = fmaxf(ks, 0.02f); _ptBreak = 0; _ptPushPos = pos;
          _ptStall = e * sgn(_ptGoal - _ptFrom);   // + short of the goal, - past it
        }
      }
    }
    if (_ptPushDir) {
      const float lim = fminf(_setup[_slot].dev >= 0 ? _setup[_slot].limitV : 4.0f, fmaxf(4.0f * ks, 1.5f));
      if (d != _ptPushDir || fabsf(e) <= 0.002f / rotR() || tnow - _ptTapMs > NUDGE_MAX_MS) {
        _ptOnSpot = true;
      } else {
        // Broke loose = really moved toward the goal (velocity is too noisy at
        // a standstill to tell): remember the push that did it.
        if ((pos - _ptPushPos) * _ptPushDir > 0.003f / rotR()) {
          if (!_ptBreak) _ptBreak = _ptPush;
          _ptPushPos = pos; _ptRampMs = tnow;            // a new stall starts from here
        }
        if (vel * _ptPushDir >= creep) _ptRampMs = tnow;  // moving: coast
        else {                                           // stopped: push, harder the longer it's stuck
          const float base = _ptBreak ? _ptBreak : fmaxf(ks, 0.02f);
          _ptPush = fminf(base + RAMP_VPS * (tnow - _ptRampMs) / 1000.0f, lim);
          ff += _ptPush * _ptPushDir;
        }
      }
    }
  }
  if (!ptWatch(pos)) return;
  {   // track the move; once it has settled, score it (TunerAdvise.cpp)
    static uint32_t scored = 0, stillMs = 0;
    const uint32_t now = millis();
    mvTrack(pos);
    if (fabsf(Can::slotVelocity(_slot)) > 0.05f / rotR()) stillMs = now;
    if (scored != _ptT0 && _ptOnSpot && now - _ptT0 > 300 && now - stillMs > 300) {
      scored = _ptT0;
      const uint32_t t0 = _ptGoMs ? _ptGoMs : _ptT0;   // stillMs can predate this move (it never moved)
      if (!_ptWiz || _pwPhase == W_REFINE) mvScore(pos, (int32_t)(stillMs - t0) > 0 ? (stillMs - t0) / 1000.0f : 0.0f);
    }
  }
  if (_ptMM) Can::setTestControl(_slot, Can::Ctl::MotionMagic, _ptGoal, 1, RUN_REFRESH, 0.0f, ff);
  else Can::setTestControl(_slot, Can::Ctl::Position, _qSet, 1, RUN_REFRESH, _qVel, ff);
}

// ---------------------------------------------------------------------------
// Page
// ---------------------------------------------------------------------------
void Tuner::openPoints() {
  _page = PTS;
  _ptTeach = false; _ptJog = 0; _ptWiz = false;
  _ptDelMs = 0;
  _ptArmed = false;
  _ptFault = false;
  _ptScale = 1.0f;
  { uint8_t k[12]; if (_ptSel >= ptChips(k)) _ptSel = 0; }
  _lastUD = _lastLR = true;
}

// Chips left to right: the points, "+" (under 4 points), Set, Tune, the
// suggestion / Auto chip (after a move), PID at the bottom right.
int Tuner::ptChips(uint8_t *k) const {
  const PointCfg &q = _pts[_slot];
  int n = 0;
  for (int i = 0; i < q.n; i++) k[n++] = (uint8_t)i;
  if (q.n < 4) k[n++] = CK_ADD;
  k[n++] = CK_SET;
  k[n++] = CK_TUNE;
  if (_sgKnob || _sgAuto || _tyN > 0) k[n++] = CK_FIX;
  k[n++] = CK_PID;
  return n;
}

uint8_t Tuner::ptChip() const {
  uint8_t k[12];
  const int n = ptChips(k);
  return k[_ptSel < n ? _ptSel : 0];
}

// Keep the letters in track order (A = lowest position). The chosen chip and
// the last move's point follow their point to its new letter.
void Tuner::ptSortPoints() {
  PointCfg &q = _pts[_slot];
  uint8_t idx[6];
  for (int i = 0; i < q.n; i++) idx[i] = (uint8_t)i;
  for (int a = 1; a < q.n; a++)
    for (int b = a; b > 0 && q.pt[idx[b]] < q.pt[idx[b - 1]]; b--) { uint8_t t = idx[b]; idx[b] = idx[b - 1]; idx[b - 1] = t; }
  bool moved = false;
  for (int i = 0; i < q.n; i++) moved |= idx[i] != i;
  if (!moved) return;
  float p[6];
  for (int i = 0; i < q.n; i++) p[i] = q.pt[idx[i]];
  for (int i = 0; i < q.n; i++) {
    if (_ptSel == idx[i] && _ptSel < q.n) { _ptSel = (uint8_t)(100 + i); }
    if (_mvPt == idx[i] && _mvPt < q.n) { _mvPt = (uint8_t)(100 + i); }
  }
  if (_ptSel >= 100) _ptSel -= 100;
  if (_mvPt >= 100) _mvPt -= 100;
  memcpy(q.pt, p, sizeof(float) * q.n);
  markDirty();
}

void Tuner::stepPoints(const JoyDirs &d) {
  if (_ptOff) { stepPtOff(d); return; }        // far from the points: first, wizard or not
  if (_ptWiz) { stepPointsWiz(d); return; }
  if (_ptLim) { stepPtLim(d); return; }
  PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  if (dev >= 0 && !_running) loadSetup();
  const uint32_t now = millis();

  if (!_ptTeach) _ptJog = 0;
  if (_ptTeach) {   // left/right jog (hold), click = set here
    const int dir = d.rightEdge ? 1 : d.leftEdge ? -1 : 0;
    if (_ptFault) { _running = false; _ptJog = 0; if (!dir) _ptFault = false; }
    else if (dir && dev >= 0 && !_j.buttonHeld()) {
      if (dir != _ptJog) { ptSoftLimits(false); _ptJog = (int8_t)dir; _ptJogMs = now; }
      _running = true;
    } else { _ptJog = 0; _running = false; }
    if (clicked()) {
      if (dev < 0) { message("No motor"); return; }
      float p = Can::slotPosition(_slot);
      if (!ptInEnds(p, 0.05f * (_lim[_slot].hi - _lim[_slot].lo))) { message("Outside the ends", 2000); return; }
      if (_lim[_slot].ends) p = fminf(fmaxf(p, _lim[_slot].lo), _lim[_slot].hi);   // a hair past an end: the end
      q.pt[_ptSel] = p;
      markDirty();
      ptSortPoints();                      // it may have passed another point
      char b[22]; snprintf(b, sizeof(b), "%c set", 'A' + _ptSel);
      message(b);
      _ptTeach = false; _ptJog = 0; _running = false;
    }
    return;
  }

  uint8_t chips[12];
  const int nChips = ptChips(chips);               // points, [+], Set, Tune, [fix], PID
  if (_ptSel >= nChips) _ptSel = 0;
  const uint8_t chip = chips[_ptSel];
  const bool onPoint = chip < q.n;
  const bool onFix = chip == CK_FIX;
  // Hold up on a point = go there (deadman).
  const bool held = d.up && !d.leftEdge && !d.rightEdge && !_j.buttonHeld() && _j.neutralSeen();
  if (_ptFault) { _running = false; if (!d.up) _ptFault = false; return; }   // release first
  if (ptNeedsHome()) {                   // hard-stop zero: nothing moves until homed
    _running = false;
    if (clicked()) {
      if (dev < 0) { message("No motor"); return; }
      if (Can::setPosition(_slot, q.home) == 0) { _homed[_slot] = true; message("Homed", 1500); }
      else message("Home failed");
    }
    return;
  }
  if (_running) {
    if (!held) { _running = false; _ptArmed = false; }
    return;
  }
  // Changed gains / profile go to the motor now, while it sits idle: written
  // at the push instead, they delay the move ~0.2 s (and make it score worse).
  if (dev >= 0 && !d.up && now - _ptIdleWrMs > 1000 &&
      (_ptCfgDev != dev || _gainsDev[_slot][1] != dev || fabsf(ptCruise() - _ptCruiseW) > 1e-3f || fabsf(ptAccel() - _ptAccelW) > 1e-3f)) {
    _ptIdleWrMs = now;
    ptWriteMotion();                     // a failure retries in 1 s, and again at the push
  }
  if (!d.up) _ptArmed = true;
  // Up pushed but not taken: say why, never just sit there.
  if (d.up && !(held && _ptArmed && onPoint) && now - _ptIgnMs > 1500) {
    _ptIgnMs = now;
    const char *why = !onPoint ? "Pick A or B to go" : !_j.neutralSeen() ? "Center the stick" : _j.buttonHeld() ? "Let go of the click"
                    : (d.leftEdge || d.rightEdge) ? "Straight up to go" : !_ptArmed ? "Let go, then ^" : nullptr;
    if (why) { message(why, 1500); Serial.printf("#ign %s\n", why); }
  }
  if (held && _ptArmed && onPoint) {
    _ptArmed = false;
    if (dev < 0) { message("No motor"); return; }
    if ((_ptCfgDev != dev || (fabsf(ptCruise() - _ptCruiseW) > 1e-3f || fabsf(ptAccel() - _ptAccelW) > 1e-3f)) && !ptWriteMotion()) { message("Write failed"); return; }
    if (!ptStartMove(q.pt[_ptSel])) return;
    _mvPt = _ptSel;
    _ptArmed = true;
    _running = true;
    return;
  }
  int e = lrEdge(d);
  if (e) { int s = _ptSel + e; _ptSel = (uint8_t)(s < 0 ? 0 : s >= nChips ? nChips - 1 : s); _ptDelMs = 0; }
  { static bool dn = false;                        // down: on the suggestion chip = Auto on, on a point = delete?
    const bool edge = d.down && !dn; dn = d.down;
    if (edge && onFix && !_sgAuto) { const uint8_t at = _mvPt < q.n ? _mvPt : 0; mvAuto(true); _ptSel = (uint8_t)((at + 1) % q.n); return; }
    if (edge && onPoint && !_ptDelMs) { _ptDelMs = now; message("Click: delete", 3000); }
  }
  if (_ptDelMs && now - _ptDelMs > 3000) _ptDelMs = 0;
  if (!clicked()) return;
  if (_ptDelMs && onPoint) {
    _ptDelMs = 0;
    if (q.n <= 2) { message("Keep 2 points"); return; }
    for (int i = _ptSel; i + 1 < q.n; i++) q.pt[i] = q.pt[i + 1];
    q.n--;
    if (_ptSel >= q.n) _ptSel = q.n - 1;
    markDirty();
    message("Deleted");
    return;
  }
  if (chip == CK_SET) { openPtLim(0); return; }
  if (chip == CK_PID) { openPid(PIDC_PTS); return; }
  if (onFix && _sgAuto) { mvAuto(false); _ptSel = _mvPt < q.n ? _mvPt : 0; return; }
  if (onFix && !_sgKnob) {   // nothing to suggest: the chip is Auto
    const uint8_t at = _mvPt < q.n ? _mvPt : 0; mvAuto(true); _ptSel = (uint8_t)((at + 1) % q.n); return;
  }
  if (onFix) {                           // apply the suggestion, then point at the next move
    const uint8_t at = _mvPt < q.n ? _mvPt : 0;
    mvApply();
    _ptSel = q.n == 2 ? (uint8_t)(1 - at) : at;
    return;
  }
  if (onPoint) { _ptTeach = true; _lastLR = true; return; }
  if (chip == CK_ADD) {                  // "+"
    if (q.n >= 4) { message("4 points max"); return; }
    if (dev < 0) { message("No motor"); return; }
    q.pt[q.n] = Can::slotPosition(_slot);
    _ptSel = q.n;
    q.n++;
    markDirty();
    _ptTeach = true;
    message("Jog, click = set", 2000);
    return;
  }
  // "Tune"
  if (dev < 0) { message("No motor"); return; }
  ptWizStart();
}

// The Tune wizard: mechanism, zero, level, ends, points, model, profile,
// Auto at rising speeds, result. Also the second half of Setup's bring-up.
void Tuner::ptWizStart() {
  _ptWiz = true;
  _ptLim = _ptOff = _ptTeach = false;
  _ptEndTeach = -1;
  _pwPhase = W_MECH;
  _pwCol = _pts[_slot].mech;
  _lastLR = _lastUD = true;
}

void Tuner::pointsHeader(U8G2 &d) {
  char b[20], a[12];
  const PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  // Far from the points (also mid-wizard): that screen first; the wizard
  // carries on once the motor is back in range.
  if (_ptOff && dev >= 0) {
    float by; ptFarOff(by);
    if (_ptOffGo && _running) { snprintf(b, sizeof(b), "%c in %.1fr", 'A' + _ptSel, fabsf(_ptGoal - Can::slotPosition(_slot))); gfxHeader(d, "Going back", b); }
    else if (ptRestarted()) gfxHeader(d, "Motor restarted?", "");
    else { fmtNum(a, sizeof(a), by); snprintf(b, sizeof(b), "%sr off", a); gfxHeader(d, "Points", b); }
    return;
  }
  if (_ptWiz) {
    static const char *const T[W_COUNT] = {"Mechanism", "Zero", "Arm level", "Ends", "Points", "Model", "Profile", "Refine", "Result"};
    // Step k of n, skipping the phases this mechanism doesn't have.
    int k = 0, n = 0;
    for (int ph = 0; ph < W_COUNT; ph++) {
      const bool has = !((ph == W_REF && q.mech == 0) || (ph == W_LEVEL && q.mech != 2));
      if (has) { n++; if (ph <= _pwPhase) k++; }
    }
    snprintf(a, sizeof(a), "%d/%d", k, n);
    gfxHeader(d, T[_pwPhase], a);
    return;
  }
  if (dev < 0) { gfxHeader(d, "Points", "none"); return; }
  if (_ptLim) { ptLimHeader(d); return; }
  if (ptNeedsHome() && !_ptTeach) { gfxHeader(d, "Points", "home?"); return; }
  const float pos = Can::slotPosition(_slot);
  if (!_running && !_ptTeach) {             // after a move: the suggestion, or how it went
    if (ptChip() == CK_FIX) {             // the chip: what a click / down does
      if (_sgAuto) gfxHeader(d, "Auto: click=off", "");
      else if (!_sgKnob) gfxHeader(d, "click: auto tune", "");
      else gfxHeader(d, (millis() / 2000) % 2 ? "click=set v=auto" : _sgText, "");
      return;
    }
    if (_mvLine[0] && millis() - _mvLineMs < 20000) { gfxHeader(d, _mvLine, ""); return; }
  }
  if (_running && !_ptJog) {
    const float amps = statorNow();
    if (amps >= 0) snprintf(b, sizeof(b), "%c %.2f %.0fA", 'A' + _ptSel, fabsf(_ptGoal - pos), amps);
    else snprintf(b, sizeof(b), "%c in %.2f", 'A' + _ptSel, fabsf(_ptGoal - pos));
  }
  else { fmtNum(a, sizeof(a), pos); snprintf(b, sizeof(b), "%sr", a); }
  gfxHeader(d, _ptTeach ? "Teach" : "Points", b);
}

void Tuner::drawPoints(U8G2 &d) {
  if (_ptOff) { drawPtOff(d); return; }
  if (_ptWiz) { drawPointsWiz(d); return; }
  if (_ptLim) { drawPtLim(d); return; }
  const PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  const float pos = dev >= 0 ? Can::slotPosition(_slot) : q.pt[0];
  float lo = pos, hi = pos;
  for (int i = 0; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
  const LimCfg &L = _lim[_slot];
  if (L.ends) { lo = fminf(lo, L.lo); hi = fmaxf(hi, L.hi); }
  float span = fmaxf(hi - lo, 0.5f), pad = span * 0.08f;
  lo -= pad; hi += pad; span = hi - lo;
  auto X = [&](float p) { return 6 + (int)lroundf((p - lo) / span * 115); };

  TunerGfx::bodyClip(d);
  // Track
  const int ty = 33;
  d.drawHLine(6, ty, 116);
  d.drawVLine(6, ty - 2, 5); d.drawVLine(121, ty - 2, 5);
  for (int i = 0; i < q.n; i++) {
    const int x = X(q.pt[i]);
    const bool sel = i == _ptSel && !_ptWiz;
    char l[2] = {(char)('A' + i), 0};
    d.drawVLine(x, ty - 4, 4);
    if (sel) { d.drawRBox(x - 5, 17, 11, 11, 2); d.setDrawColor(0); }
    d.drawStr(x - d.getStrWidth(l) / 2 + (sel ? 0 : 0), 26, l);
    d.setDrawColor(1);
  }
  if (L.ends) {                                    // the ends: [ ]
    const int a = X(L.lo), b = X(L.hi);
    d.drawVLine(a, ty - 5, 11); d.drawHLine(a, ty - 5, 3); d.drawHLine(a, ty + 5, 3);
    d.drawVLine(b, ty - 5, 11); d.drawHLine(b - 2, ty - 5, 3); d.drawHLine(b - 2, ty + 5, 3);
  }
  // Live position marker
  const int xp = X(pos);
  d.drawTriangle(xp - 4, ty + 7, xp + 4, ty + 7, xp, ty + 2);
  if (_running && !_ptJog) { const int xg = X(_ptGoal); d.drawFrame(xg - 2, ty - 2, 5, 5); }

  if (_ptTeach) {
    d.drawStr(4, 60, _ptJog ? (_ptJog > 0 ? "jogging >>" : "<< jogging") : "</> jog  click = set");
    d.setMaxClipWindow();
    return;
  }
  if (ptNeedsHome()) {
    d.drawStr(4, 50, q.mech == 1 ? "Rest it at the bottom stop," : "Rest it on its stop,");
    d.drawStr(4, 62, "click = home (zero)");
    d.setMaxClipWindow();
    return;
  }
  // Chips: points, [+], Set, Tune, [suggestion], PID
  uint8_t kind[12];
  const int nn = ptChips(kind);
  // Labels; when they don't fit at the normal spacing, tighten it, then
  // shorten Tune, then slide the row so the chosen chip stays on screen.
  char l[12][6]; int lw[12];
  auto widths = [&](int cpad, int gap) { int t = 2; for (int i = 0; i < nn; i++) t += d.getStrWidth(l[i]) + cpad + (i ? gap : 0); return t; };
  int tuneAt = -1;
  for (int i = 0; i < nn; i++) {
    const uint8_t k = kind[i];
    if (k < q.n) snprintf(l[i], sizeof(l[i]), "%c", 'A' + k);
    else if (k == CK_ADD) snprintf(l[i], sizeof(l[i]), "+");
    else if (k == CK_SET) snprintf(l[i], sizeof(l[i]), "Set");
    else if (k == CK_TUNE) { snprintf(l[i], sizeof(l[i]), "Tune"); tuneAt = i; }
    else if (k == CK_FIX) snprintf(l[i], sizeof(l[i]), "%s", (_sgAuto || !_sgKnob) ? "Auto" : _sgChip);
    else snprintf(l[i], sizeof(l[i]), "PID");
  }
  int cpad = 8, gap = 3;
  if (widths(cpad, gap) > 126) { cpad = 5; gap = 1; }
  if (widths(cpad, gap) > 126 && tuneAt >= 0) snprintf(l[tuneAt], sizeof(l[0]), "Tn");
  int x = 2, selEnd = 0;
  for (int i = 0; i < nn; i++) { lw[i] = d.getStrWidth(l[i]) + cpad; if (i <= _ptSel) selEnd = x + lw[i]; x += lw[i] + gap; }
  x = 2 - (selEnd > 126 ? selEnd - 126 : 0);
  for (int i = 0; i < nn; i++) {
    const int w = lw[i];
    if (i == _ptSel) { d.drawRBox(x, 49, w, 14, 3); d.setDrawColor(0); }
    else d.drawRFrame(x, 49, w, 14, 3);
    d.drawStr(x + cpad / 2, 60, l[i]);
    d.setDrawColor(1);
    x += w + gap;
  }
  // Hint for the chosen chip, right of the chips
  const uint8_t ck = _ptSel < nn ? kind[_ptSel] : 0;
  const char *hint = ck < q.n ? (_ptDelMs ? "click=del" : "^go") : ck == CK_ADD ? "add" : ck == CK_TUNE ? (q.tuned ? "tuned" : "") : "click";
  if (x + d.getStrWidth(hint) < 128) drawRight(d, 126, 60, hint);
  d.setMaxClipWindow();
}

// ---------------------------------------------------------------------------
// Tune wizard
// ---------------------------------------------------------------------------
void Tuner::ptComputeProfile() {
  PointCfg &q = _pts[_slot];
  const MotorSetup &m = _setup[_slot];
  const AutoRun &r = _arun[_slot];
  const float vav = fminf(m.dev >= 0 ? m.limitV : 5.0f, 10.0f);   // keep 2 V for battery sag
  const float kS = r.kS, kV = fmaxf(r.kV, 1e-3f), kA = r.kA, kG = fabsf(q.kG);
  const float head = vav - kS - kG;
  if (head < 0.5f) { const float R = rotR(); q.cruise = 0.5f / R; q.accel = 2 / R; q.jerk = 40 / R; _pwWarn = true; return; }
  _pwWarn = false;
  q.cruise = 0.7f * head / kV;
  float left = fmaxf(vav - kS - kG - kV * q.cruise, 0.3f * head);
  q.accel = kA > 1e-4f ? 0.7f * left / kA : q.cruise / 0.3f;
  q.accel = fminf(fmaxf(q.accel, q.cruise / 1.0f), q.cruise / 0.1f);
  q.jerk = fminf(q.accel / 0.05f, JERK_MAX);
  // round to 2 significant digits (readable in robot code)
  auto r2 = [](float v) { if (v <= 0) return v; float e = powf(10.0f, floorf(log10f(v)) - 1); return roundf(v / e) * e; };
  q.cruise = r2(q.cruise); q.accel = r2(q.accel); q.jerk = fminf(r2(q.jerk), JERK_MAX);
}

// The profile's top speed and accel were sized from the volts limit when it
// was made: Speed 100 % meant that speed for good, and raising Power on Set
// did nothing (Ian, 12-10: "can't get past 15 r/s"). Re-size it for the new
// volts: from the measured model when there is one, else in proportion to
// the volts left over friction and gravity.
void Tuner::ptResizeProfile(float oldV) {
  PointCfg &q = _pts[_slot];
  const float newV = _setup[_slot].limitV;
  if (fabsf(newV - oldV) < 1e-3f) return;
  if (_arun[_slot].valid) ptComputeProfile();
  else {
    const float ks = _cfg[_slot].gains[1][3], kg = fabsf(q.kG);
    const float h0 = fminf(oldV, 10.0f) - ks - kg, h1 = fminf(newV, 10.0f) - ks - kg;
    if (h0 < 0.3f || h1 < 0.3f) return;
    const float k = h1 / h0;
    q.cruise *= k; q.accel *= k; q.jerk = fminf(q.jerk * k, JERK_MAX);
  }
  _ptCfgDev = -1; markDirty();
  char m[22]; snprintf(m, sizeof(m), "Top speed %.3g r/s", ptCruise()); message(m, 2000);
}

void Tuner::ptWizEnter(uint8_t ph) {
  PointCfg &q = _pts[_slot];
  _pwPhase = ph;
  _pwCol = 0;
  _running = false;
  _ptJog = 0;
  if (ph == W_PROFILE) {
    const AutoRun &r = _arun[_slot];
    q.kA = r.kA;
    if (q.mech == 0) q.kG = 0;
    else if (q.mech == 1) q.kG = r.kG;
    else {   // arm: measured kG holds at the middle; scale to level
      float lo = q.pt[0], hi = q.pt[0];
      for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
      const float c = cosf(2.0f * (float)M_PI * ((lo + hi) / 2 - q.level));
      q.kG = fabsf(c) > 0.3f ? r.kG / c : r.kG;
    }
    ptComputeProfile();
    float *g = _cfg[_slot].gains[1];
    _pwKp0 = g[0]; _pwKd0 = g[2];              // to put back if the wizard is canceled
    g[3] = r.kS; g[4] = r.kV;
    ptFeelGains(q.feel, g[0], g[2]);           // the dial's gains for this model
  }
  if (ph == W_REF || ph == W_ENDS || ph == W_POINTS) _pwSub = 0;
  _ptEndTeach = -1;
  if (ph == W_REFINE) {
    _pwMoves = 0; _pwGood = 0; _pwMoving = false; _pwRestMs = 0;
    _pwDir = 1;
    _pwLast[0] = 0;
    _ptFault = false;
    _pwStage = 0;
    ptStageApply();
    mvForget(); mvAuto(true);             // Auto picks the gains; each speed starts a fresh log
    _pwRk = _cfg[_slot].gains[1][0]; _pwRd = _cfg[_slot].gains[1][2]; _pwNoSet = 0;
  }
  if (ph == W_RESULT) { ptRestoreStator(); _sgAuto = false; }
}

void Tuner::stepPointsWiz(const JoyDirs &d) {
  PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  const uint32_t now = millis();
  int e = lrEdge(d);

  switch (_pwPhase) {
    case W_MECH:
      _running = false;
      if (e) { int c = _pwCol + e; _pwCol = (uint8_t)(c < 0 ? 0 : c > 2 ? 2 : c); }
      if (clicked()) {
        q.mech = _pwCol;
        if (q.mech == 2 && fabsf(_setup[_slot].ratio - 1.0f) < 0.01f) message("Arm: set gear ratio!", 3000);
        markDirty();
        ptWizEnter(q.mech == 0 ? W_ENDS : W_REF);
      }
      return;
    case W_MODEL:
      _running = false;
      if (e && _arun[_slot].valid) _pwCol = e > 0 ? 1 : 0;
      if (clicked()) {
        if (_pwCol == 1 && _arun[_slot].valid) { ptWizEnter(W_PROFILE); return; }
        // Measure: the auto-tune between the outer points; it comes back here.
        _ptAutoReturn = true;
        openAuto();
        if (_page == AUTO) autoStartEnds(); else _ptAutoReturn = false;
      }
      return;
    case W_REF:                          // where is zero: hard stop or CANcoder
      _running = false;
      if (_pwSub == 1) {                 // rest it on the stop, click
        if (clicked() && dev >= 0) {
          // The stop becomes `home`: elevator 0; arm its known angle (or 0
          // until the level step sets it).
          const float pos = Can::slotPosition(_slot);
          const float target = (q.ref == 1 && q.mech == 2) ? q.home : 0.0f;
          q.ref = 1; q.home = pos;
          ptShift(target - pos);
          _homed[_slot] = true;
          markDirty();
          ptWizEnter(q.mech == 2 ? W_LEVEL : W_ENDS);
        }
        return;
      }
      if (e) _pwCol = e > 0 ? 1 : 0;
      if (clicked()) {
        if (_pwCol == 0) { _pwSub = 1; return; }
        numOpen(NUM_CC_ID, 0, "CANcoder ID", q.ccId, 0.0f, 62.0f, 2, 0, "its CAN ID");
      }
      return;
    case W_LEVEL: {
      const int dir = d.rightEdge ? 1 : d.leftEdge ? -1 : 0;
      if (_ptFault) { _running = false; _ptJog = 0; if (!dir) _ptFault = false; return; }
      if (dir && dev >= 0 && !_j.buttonHeld()) {
        if (dir != _ptJog) { ptSoftLimits(false); _ptJog = (int8_t)dir; _ptJogMs = now; }
        _running = true;
      } else { _ptJog = 0; _running = false; }
      if (d.down && !_running && q.ref == 1) {   // type the stop's angle instead
        _lastUD = true;
        numOpen(NUM_ARM_ANGLE, 0, "Stop angle", q.home * 360.0f, -180.0f, 180.0f, 3, 1, "deg from level, + = >");
        return;
      }
      if (clicked() && dev >= 0) {
        _ptJog = 0; _running = false;
        if (q.ref == 1) { ptShift(-Can::slotPosition(_slot)); q.level = 0; }   // here = 0 = level
        else q.level = Can::slotPosition(_slot);                                // CANcoder: absolute
        markDirty();
        ptWizEnter(W_ENDS);
      }
      return;
    }
    case W_ENDS: {                       // the real ends of travel (an elevator / arm must have them)
      if (_ptEndTeach >= 0) { if (ptEndsJog(d)) ptWizEnter(W_POINTS); return; }
      _running = false;
      const bool have = _lim[_slot].ends, may = q.mech == 0;   // spins: ends optional
      const int n = have || may ? 2 : 1;
      if (e) { int c = _pwCol + e; _pwCol = (uint8_t)(c < 0 ? 0 : c >= n ? n - 1 : c); }
      if (clicked()) {
        const bool teach = have ? _pwCol == 1 : _pwCol == 0;
        if (teach) { if (dev < 0) { message("No motor"); return; } _ptEndTeach = 0; _ptJog = 0; return; }
        if (!have) { _lim[_slot].ends = 0; markDirty(); }
        ptWizEnter(W_POINTS);
      }
      return;
    }
    case W_POINTS: {                     // A and B: where the tuning moves go
      if (_pwSub > 0) {                  // jog to A (1) / B (2), click
        ptJogStick(d);
        if (!clicked() || dev < 0) return;
        float p = Can::slotPosition(_slot);
        if (!ptInEnds(p, 0.05f * (_lim[_slot].hi - _lim[_slot].lo))) { message("Outside the ends", 2000); return; }
        if (_lim[_slot].ends) p = fminf(fmaxf(p, _lim[_slot].lo), _lim[_slot].hi);   // a hair past an end: the end
        if (_pwSub == 2 && fabsf(p - q.pt[0]) < 0.5f / rotR()) { message("Farther from A", 2000); return; }
        q.pt[_pwSub - 1] = p;
        _ptJog = 0; _running = false;
        if (_pwSub == 1) { _pwSub = 2; message("A set", 1200); return; }
        q.n = 2; markDirty();
        ptSortPoints();
        message("B set", 1200);
        ptWizEnter(W_MODEL);
        return;
      }
      _running = false;
      bool ok = q.n >= 2;
      float lo, hi; ptRange(lo, hi);
      ok = ok && hi - lo >= 0.5f / rotR();
      for (int i = 0; i < q.n && ok; i++) ok = ptInEnds(q.pt[i]);
      const int n = ok ? 2 : 1;
      if (e) { int c = _pwCol + e; _pwCol = (uint8_t)(c < 0 ? 0 : c >= n ? n - 1 : c); }
      if (clicked()) {
        if (ok && _pwCol == 0) { ptWizEnter(W_MODEL); return; }
        if (dev < 0) { message("No motor"); return; }
        _pwSub = 1; _ptJog = 0;
      }
      return;
    }
    case W_PROFILE:
      _running = false;
      if (e) {                                   // the dial: Soft < Medium < Stiff
        static const uint8_t ORD[3] = {1, 0, 2}, POS[3] = {1, 0, 2};   // feel -> left-to-right slot and back
        int k = POS[q.feel > 2 ? 0 : q.feel] + e;
        k = k < 0 ? 0 : k > 2 ? 2 : k;
        q.feel = ORD[k];
        float *g = _cfg[_slot].gains[1];
        ptFeelGains(q.feel, g[0], g[2]);
        _gainsDev[_slot][1] = -1; _ptCfgDev = -1; markDirty();
      }
      if (clicked()) ptWizEnter(W_REFINE);
      return;
    case W_REFINE:
      stepRefine(d);
      return;
    case W_RESULT:
      _running = false;
      if (e) _pwCol = e > 0 ? 1 : 0;
      if (clicked()) {
        if (_pwCol == 0) {
          q.tuned = 1;
          q.seq = ++_exportSeq;
          q.when = exportNow();
          markDirty();
          save();
          message(ptWriteMotion() ? "Saved" : "Saved, write failed");
        } else {
          float *g = _cfg[_slot].gains[1];
          g[0] = _pwKp0; g[2] = _pwKd0;
          _ptCfgDev = -1;
          message("Not saved");
        }
        _ptWiz = false;
      }
      return;
  }
}

// Test moves A <-> B while up is held; adjust kP / kD after each.
void Tuner::stepRefine(const JoyDirs &d) {
  PointCfg &q = _pts[_slot];
  float *g = _cfg[_slot].gains[1];
  const int dev = Can::slotDeviceId(_slot);
  const uint32_t now = millis();
  const bool held = d.up && !_j.buttonHeld() && _j.neutralSeen();
  if (clicked()) { _running = false; ptWizEnter(W_RESULT); return; }   // stop: keep what we have
  if (_ptFault) { _running = false; _pwMoving = false; if (!d.up) _ptFault = false; return; }
  if (!held || dev < 0) { _running = false; _pwMoving = false; return; }
  const float a = q.pt[0], b = q.pt[1];
  const float pos = Can::slotPosition(_slot);

  if (!_pwMoving) {
    if (_pwRestMs && now - _pwRestMs < 400) { _running = true; return; }   // hold at the point
    _ptScale = STAGE_SCALE[_pwStage];      // the far-off screen's slow trip back resets it
    if ((_ptCfgDev != dev || (fabsf(ptCruise() - _ptCruiseW) > 1e-3f || fabsf(ptAccel() - _ptAccelW) > 1e-3f)) && !ptWriteMotion()) { message("Write failed"); _running = false; return; }
    // Next goal: the farther of A / B.
    const float goal = fabsf(pos - a) > fabsf(pos - b) ? a : b;
    if (!ptStartMove(goal)) return;
    _pwFrom = pos;
    _pwT0 = now;
    _pwT = profileTime(goal - pos, ptCruise(), ptAccel()) + (q.jerk > 0 ? q.accel / q.jerk : 0);
    _pwOver = 0; _pwArrMs = 0; _pwCross = 0; _pwSign = 0;
    _pwMoving = true;
    _running = true;
    return;
  }
  _running = true;
  // Wait for the move's score (mvScore, once it has settled), or give up on it.
  const bool scored = _mvScoredT0 == _ptT0;
  if (!scored && (now - _pwT0) / 1000.0f < _pwT + 2.5f) return;
  _pwMoves++;
  _pwMoving = false;
  _pwRestMs = now;
  if (!scored) {
    // Never settled (hunting / buzzing on the spot): stop at once, put back
    // the gains Refine started from, and finish; never keep driving it.
    if (++_pwNoSet >= 1) {
      float *g = _cfg[_slot].gains[1];
      g[0] = _pwRk; g[2] = _pwRd; _gainsDev[_slot][1] = -1; _ptCfgDev = -1; markDirty();
      _running = false; _sgAuto = false;
      message("Won't settle: undone", 3000);
      ptWizEnter(W_RESULT);
      return;
    }
    snprintf(_pwLast, sizeof(_pwLast), "no settle: once more");
  } else _pwNoSet = 0;
  // Auto (TunerAdvise.cpp) applied the next change itself; it turns itself
  // off once two moves in a row land clean (or after its change limit): that
  // speed is done, on to the next; after full speed, the result.
  if (!_sgAuto) {
    if (_pwStage >= 2) { _running = false; ptWizEnter(W_RESULT); return; }
    _pwStage++; ptStageApply();
    mvForget(); mvAuto(true);
    char m[22]; snprintf(m, sizeof(m), "Clean: now %d%%", (int)(_ptScale * 100)); message(m, 2000);
    _pwGood = _pwStage;
  }
  if (_pwMoves >= MAX_MOVES) { _running = false; message("Move limit: kept best", 2500); ptWizEnter(W_RESULT); }
}

void Tuner::drawPointsWiz(U8G2 &d) {
  const PointCfg &q = _pts[_slot];
  const float *g = _cfg[_slot].gains[1];
  char b[32];
  TunerGfx::bodyClip(d);
  switch (_pwPhase) {
    case W_MECH: {
      for (int i = 0; i < 3; i++) {
        const int x = 2 + i * 42, sel = i == _pwCol;
        if (sel) { d.drawRBox(x, 17, 40, 46, 3); d.setDrawColor(0); } else d.drawRFrame(x, 17, 40, 46, 3);
        if (i == 0) TunerGfx::drawIcon(d, TunerGfx::IC_VEL, x + 20, 34, 10);
        else if (i == 1) {   // elevator: carriage on a rail
          d.drawVLine(x + 13, 22, 24); d.drawVLine(x + 27, 22, 24);
          d.drawBox(x + 15, 28, 11, 8); d.drawLine(x + 20, 24, x + 20, 28);
        } else {             // arm: pivot and a beam
          d.drawDisc(x + 12, 40, 3); d.drawLine(x + 12, 40, x + 32, 27); d.drawLine(x + 12, 39, x + 32, 26);
          d.drawDisc(x + 32, 26, 3);
        }
        d.drawStr(x + (40 - d.getStrWidth(MECH[i])) / 2, 59, MECH[i]);
        d.setDrawColor(1);
      }
      break;
    }
    case W_MODEL: {
      textRow(d, 0, "Measure friction, gravity,");
      textRow(d, 1, "speed + inertia between");
      snprintf(b, sizeof(b), "the outer points (^ hold).");
      textRow(d, 2, b);
      static const char *const C2[2] = {"Measure", "Use last"};
      cells(d, 3, C2, _arun[_slot].valid ? 2 : 1, _pwCol, true);
      break;
    }
    case W_REF:
      if (_pwSub == 1) {
        textRow(d, 0, q.mech == 1 ? "Rest it at the bottom" : "Rest the arm on its");
        textRow(d, 1, q.mech == 1 ? "(hard stop), then click." : "hard stop, then click.");
        textRow(d, 2, "Each power-up: home here.");
        break;
      }
      textRow(d, 0, "Where is zero? Hard stop:");
      textRow(d, 1, "home it each power-up.");
      textRow(d, 2, "CANcoder: absolute.");
      { static const char *const C2[2] = {"Hard stop", "CANcoder"}; cells(d, 3, C2, 2, _pwCol, true); }
      break;
    case W_LEVEL:
      textRow(d, 0, "Jog the arm LEVEL");
      textRow(d, 1, "(straight out), click.");
      textRow(d, 2, _ptJog ? (_ptJog > 0 ? "jogging >>" : "<< jogging") : "</> jog");
      if (q.ref == 1) textRow(d, 3, "v: type the stop's angle");
      break;
    case W_PROFILE:
      snprintf(b, sizeof(b), "cruise %.3g r/s", q.cruise); textRow(d, 0, b);
      snprintf(b, sizeof(b), "accel %.0f  jerk %.0f", q.accel, q.jerk); textRow(d, 1, b);
      {
        static const char *const F[3] = {"Medium", "Soft", "Stiff"};
        float kp, kd; ptFeelGains(q.feel, kp, kd);
        const bool custom = fabsf(kp - g[0]) > 1e-4f * kp || fabsf(kd - g[2]) > 1e-4f * fmaxf(kd, 1e-3f);
        snprintf(b, sizeof(b), "< %s >  kP%.3g kD%.2g", custom ? "Custom" : F[q.feel > 2 ? 0 : q.feel], g[0], g[2]);
        textRow(d, 2, b);
      }
      textRow(d, 3, _pwWarn ? "Limit low! click: go on" : "click: test moves");
      break;
    case W_REFINE: {
      if (_pwStage < 2) snprintf(b, sizeof(b), "Hold ^  %d%% speed %.0fA", (int)(STAGE_SCALE[_pwStage] * 100), _pwCurA);
      else snprintf(b, sizeof(b), "Hold ^  full speed");
      textRow(d, 0, b);
      snprintf(b, sizeof(b), "speed %d/3  move %d", _pwStage + 1, _pwMoves); textRow(d, 1, b);
      textRow(d, 2, _mvLine[0] ? _mvLine : "Auto tunes each move");
      textRow(d, 3, _pwLast[0] ? _pwLast : "click: stop + result");
      break;
    }
    case W_ENDS:
      if (_ptEndTeach >= 0) { drawEndsJog(d); break; }
      textRow(d, 0, "Ends of travel: moves");
      textRow(d, 1, "never go past them.");
      if (_lim[_slot].ends) { char x[10], y[10]; fmtNum(x, sizeof(x), _lim[_slot].lo); fmtNum(y, sizeof(y), _lim[_slot].hi); snprintf(b, sizeof(b), "now %s .. %sr", x, y); }
      else snprintf(b, sizeof(b), q.mech == 0 ? "none (optional)" : "none yet");
      textRow(d, 2, b);
      {
        static const char *const K[2] = {"Keep >", "Teach"}, *const T1[1] = {"Teach"}, *const T2[2] = {"Teach", "Skip >"};
        if (_lim[_slot].ends) cells(d, 3, K, 2, _pwCol, true);
        else if (q.mech == 0) cells(d, 3, T2, 2, _pwCol, true);
        else cells(d, 3, T1, 1, 0, true);
      }
      break;
    case W_POINTS: {
      char x[10];
      if (_pwSub > 0) {
        snprintf(b, sizeof(b), "Jog to %s, click.", _pwSub == 1 ? "A (one spot)" : "B (another)");
        textRow(d, 0, b);
        textRow(d, 1, "Tuning moves A <-> B.");
        fmtNum(x, sizeof(x), Can::slotPosition(_slot));
        snprintf(b, sizeof(b), "%s  %sr", _ptJog ? (_ptJog > 0 ? "jog >>" : "<< jog") : "</> jog", x);
        textRow(d, 2, b);
        textRow(d, 3, _pwSub == 1 ? "click = A here" : "click = B here");
        break;
      }
      textRow(d, 0, "Tuning moves go");
      textRow(d, 1, "between A and B.");
      bool ok = q.n >= 2;
      float lo, hi; ptRange(lo, hi);
      ok = ok && hi - lo >= 0.5f / rotR();
      for (int i = 0; i < q.n && ok; i++) ok = ptInEnds(q.pt[i]);
      if (ok) { char y[10]; fmtNum(x, sizeof(x), q.pt[0]); fmtNum(y, sizeof(y), q.pt[1]); snprintf(b, sizeof(b), "A %s  B %s", x, y); }
      else snprintf(b, sizeof(b), "teach them (in the ends)");
      textRow(d, 2, b);
      static const char *const K[2] = {"Keep >", "Teach"}, *const T1[1] = {"Teach"};
      if (ok) cells(d, 3, K, 2, _pwCol, true); else cells(d, 3, T1, 1, 0, true);
      break;
    }
    case W_RESULT: {
      char x1[10], x2[10], x3[10];
      g3(x1, sizeof(x1), g[0]); g3(x2, sizeof(x2), g[2]); g3(x3, sizeof(x3), g[3]);
      snprintf(b, sizeof(b), "kP %s kD %s kS %s", x1, x2, x3); textRow(d, 0, b);
      g3(x1, sizeof(x1), g[4], 2); g3(x2, sizeof(x2), q.kA, 1); g3(x3, sizeof(x3), q.kG, 2);   // 2 sig: fits the row
      snprintf(b, sizeof(b), "kV %s kA %s kG %s", x1, x2, x3); textRow(d, 1, b);
      snprintf(b, sizeof(b), "%.0f r/s %.0f r/s2 j%.0f", q.cruise, q.accel, q.jerk); textRow(d, 2, b);
      static const char *const SD[2] = {"Save", "Discard"};
      cells(d, 3, SD, 2, _pwCol, true);
      break;
    }
  }
  d.setMaxClipWindow();
}

// ---------------------------------------------------------------------------
// Off the points
// ---------------------------------------------------------------------------
// Rows: 0 "This spot is X" (lost zero: the mechanism sits at X, set the count
// to match), 1 "Go to X slowly" (hold up: 20 % speed, release stops), 2 "On
// its stop" (hard-stop zero: rest it there, click). X = the chosen point.
void Tuner::stepPtOff(const JoyDirs &d) {
  PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  const uint8_t nRows = q.ref == 1 ? 3 : 2;
  if (_ptOffRow >= nRows) _ptOffRow = 0;
  if (_running) {                                // going back: deadman on up
    const bool held = d.up && !_j.buttonHeld();
    if (!held || _ptFault) {
      _running = false; _ptArmed = false; _ptScale = 1.0f; _ptOffGo = false;
      float by; if (!ptFarOff(by)) { _ptOff = false; message("Back in range", 1500); }
    }
    return;
  }
  if (_ptFault) { if (!d.up) _ptFault = false; return; }
  if (!d.up) _ptArmed = true;
  const int e = lrEdge(d);                       // left/right: which point
  if (e) { int s = _ptSel + e; _ptSel = (uint8_t)(s < 0 ? 0 : s >= q.n ? q.n - 1 : s); }
  if (_ptOffRow == 1) {                          // hold up = go
    if (d.up && _ptArmed && !_j.buttonHeld() && _j.neutralSeen() && dev >= 0) {
      _ptArmed = false;
      _ptScale = 0.2f;                           // slow; ptCruise/ptAccel follow it
      if ((_ptCfgDev != dev || fabsf(ptCruise() - _ptCruiseW) > 1e-3f || fabsf(ptAccel() - _ptAccelW) > 1e-3f) && !ptWriteMotion()) {
        _ptScale = 1.0f; message("Write failed"); return;
      }
      if (!ptStartMove(q.pt[_ptSel], true)) { _ptScale = 1.0f; return; }
      _mvPt = _ptSel; _ptOffGo = true; _running = true;
      return;
    }
  }
  if (d.down && !_lastUD) { _ptOffRow = (uint8_t)((_ptOffRow + 1) % nRows); }
  _lastUD = d.down;
  if (!clicked()) return;
  if (dev < 0) { message("No motor"); return; }
  if (_ptOffRow == 0) {                          // this spot is X
    if (Can::setPosition(_slot, q.pt[_ptSel]) == 0) {
      char m[20]; snprintf(m, sizeof(m), "Now at %c", 'A' + _ptSel);
      _ptOff = false; message(m, 2000);
    } else message("Set failed");
  } else if (_ptOffRow == 2) {                   // on its stop
    if (Can::setPosition(_slot, q.home) == 0) { _homed[_slot] = true; _ptOff = false; message("Homed", 1500); }
    else message("Home failed");
  } else message("Hold ^ to go", 1500);
}

void Tuner::drawPtOff(U8G2 &d) {
  const PointCfg &q = _pts[_slot];
  TunerGfx::bodyClip(d);
  const char x = 'A' + _ptSel;
  char r[3][24];
  snprintf(r[0], sizeof(r[0]), "This spot is %c", x);
  snprintf(r[1], sizeof(r[1]), _running ? "Going to %c (hold ^)" : "Go to %c slowly (^)", x);
  snprintf(r[2], sizeof(r[2]), "%s", q.mech == 1 ? "At the bottom stop" : "On its stop");
  const uint8_t nRows = q.ref == 1 ? 3 : 2;
  for (uint8_t i = 0; i < nRows; i++) {
    const int y = 18 + i * 14;
    if (i == _ptOffRow) { d.drawRBox(0, y, 128, 13, 2); d.setDrawColor(0); }
    d.drawStr(4, y + 10, r[i]);
    d.setDrawColor(1);
  }
  if (nRows < 3) d.drawStr(4, 62, "</> point  v row  click");
  d.setMaxClipWindow();
}

#endif // MOTOR_BUS_CAN
