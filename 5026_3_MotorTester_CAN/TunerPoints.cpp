#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Points mode (replaces A <-> B; mode value AB): teach set points, then move
// between them with Motion Magic, and tune it.
//
// Page: a track with the points (A, B, C ...) and the live position; chips
//   [A][B]..[+][Tune] along the bottom. Left/right picks a chip.
//   On a point: hold UP = go there (release = stop), click = teach it
//   (left/right jogs, click sets it here, long press cancels), down then
//   click = delete it (2 points stay).  "+" = add a point here.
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
  constexpr int MAX_MOVES = 14;
  constexpr float AMPS_PER_VOLT = 30.5f;   // Kraken X60: 366 A stall at 12 V (winding ~0.033 ohm)
  const float STAGE_SCALE[3] = {0.25f, 0.5f, 1.0f};

  float sgn(float x) { return x > 0 ? 1.0f : x < 0 ? -1.0f : 0.0f; }
  // 3 significant digits, no leading zero (0.0848 -> ".0848"): tight rows.
  void g3(char *b, size_t n, float v) {
    char t[16]; snprintf(t, sizeof(t), "%.3g", v);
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

void Tuner::ptRange(float &lo, float &hi) const {
  const PointCfg &q = _pts[_slot];
  lo = hi = q.pt[0];
  for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
}

float Tuner::ptTol() const {
  float lo, hi; ptRange(lo, hi);
  return fmaxf(0.01f * (hi - lo), 0.01f);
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
  const float m = fmaxf(0.05f * (hi - lo), 0.02f);
  Can::setTravelLimits(_slot, true, lo - m, hi + m);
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
bool Tuner::ptWatch(float pos) {
  float lo, hi; ptRange(lo, hi);
  const float span = fmaxf(hi - lo, 0.05f);
  const uint32_t now = millis();
  const char *why = nullptr;
  // Heading out past the points (farther from the goal than where it started).
  if ((pos > hi + 0.15f * span || pos < lo - 0.15f * span) &&
      fabsf(pos - _ptGoal) > fabsf(_ptFrom - _ptGoal) + 0.05f * span) why = "Past the end: stop";
  // Far behind (or ahead of) the profile for 0.4 s: blocked, binding, too heavy.
  const PointCfg &q = _pts[_slot];
  const float v = fmaxf(q.cruise * _ptScale, 0.05f), a = fmaxf(q.accel * _ptScale, 0.25f);
  const float t = (now - _ptT0) / 1000.0f - (q.jerk > 0 ? 0.5f * a / fminf(q.jerk * _ptScale, JERK_MAX) : 0.0f);
  const float ref = trapPos(_ptFrom, _ptGoal, t, v, a);
  const float lim = fmaxf(0.3f * fabsf(_ptGoal - _ptFrom), fmaxf(5.0f * ptTol(), 0.05f));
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
  ptWizEnter(q.mech == 2 ? W_LEVEL : W_MODEL);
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
    Can::ConfigParam p[3] = {Can::cfgFloat(Kraken::Cfg::MM_CRUISE, q.cruise * s), Can::cfgFloat(Kraken::Cfg::MM_ACCEL, q.accel * s),
                             Can::cfgFloat(Kraken::Cfg::MM_JERK, fminf(q.jerk * s, JERK_MAX))};
    if (Can::configWrite(_slot, p, 3) != 0) return false;
  }
  _ptCfgDev = (int8_t)Can::slotDeviceId(_slot);
  return true;
}

// Trapezoid toward `goal` (2025 fallback; also our reference for timing).
void Tuner::ptProfile(float goal, float dt) {
  const PointCfg &q = _pts[_slot];
  const float vmax = fmaxf(q.cruise * _ptScale, 0.05f), acc = fmaxf(q.accel * _ptScale, 0.25f);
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
bool Tuner::ptStartMove(float goal) {
  {
    float lo, hi; ptRange(lo, hi);
    const float far = fmaxf(hi - lo, 0.5f), pos = Can::slotPosition(_slot);
    if (pos < lo - far || pos > hi + far) {
      char m[28]; snprintf(m, sizeof(m), "%.0f rot off points!", pos < lo ? lo - pos : pos - hi);
      message(m, 2500);
      _running = false;
      return false;
    }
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
  return true;
}

// Called from drive() while running on the Points page.
void Tuner::pointsDrive() {
  const float pos = Can::slotPosition(_slot);
  const bool jogging = _ptTeach || (_ptWiz && _pwPhase == W_LEVEL);
  if (!jogging) _ptJog = 0;
  if (_ptJog) {   // teaching: voltage jog, gravity held
    const MotorSetup &m = _setup[_slot];
    const float t = (millis() - _ptJogMs) / 1000.0f;
    const float ks = _arun[_slot].valid ? _arun[_slot].kS : 0.2f;
    float v = ptGravity(pos) + _ptJog * (ks + fminf(0.3f + 0.6f * t, 2.0f));
    const float lim = m.dev >= 0 ? m.limitV : 4.0f;
    v = fmaxf(-lim, fminf(lim, v));
    // A remote sensor that counts the wrong way would run away under
    // position control: check it on every jog (motor pushes +, sensor -).
    if (m.fbSrc == 1 && t > 0.15f && Can::slotVelocity(_slot) * _ptJog < -0.02f) {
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
  const float ff = ptGravity(pos);
  float dt = (millis() - _qMs) / 1000.0f;   // our profile: the 2025 setpoint, and the watchdog's reference
  if (dt > 0.05f) dt = 0.05f;
  _qMs = millis();
  ptProfile(_ptGoal, dt);
  if (!ptWatch(pos)) return;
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
  if (_ptSel > _pts[_slot].n + 1) _ptSel = 0;
  _lastUD = _lastLR = true;
}

void Tuner::stepPoints(const JoyDirs &d) {
  if (_ptWiz) { stepPointsWiz(d); return; }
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
      q.pt[_ptSel] = Can::slotPosition(_slot);
      markDirty();
      char b[22]; snprintf(b, sizeof(b), "%c set", 'A' + _ptSel);
      message(b);
      _ptTeach = false; _ptJog = 0; _running = false;
    }
    return;
  }

  const int nChips = q.n + 2;            // points, "+", "Tune"
  if (_ptSel >= nChips) _ptSel = 0;
  const bool onPoint = _ptSel < q.n;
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
  if (!d.up) _ptArmed = true;
  if (held && _ptArmed && onPoint) {
    _ptArmed = false;
    if (dev < 0) { message("No motor"); return; }
    if (_ptCfgDev != dev && !ptWriteMotion()) { message("Write failed"); return; }
    if (!ptStartMove(q.pt[_ptSel])) return;
    _ptArmed = true;
    _running = true;
    return;
  }
  int e = lrEdge(d);
  if (e) { int s = _ptSel + e; _ptSel = (uint8_t)(s < 0 ? 0 : s >= nChips ? nChips - 1 : s); _ptDelMs = 0; }
  if (d.down && onPoint && !_ptDelMs) { _ptDelMs = now; message("Click: delete", 3000); }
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
  if (onPoint) { _ptTeach = true; _lastLR = true; return; }
  if (_ptSel == q.n) {                   // "+"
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
  float lo = q.pt[0], hi = q.pt[0];
  for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
  if (hi - lo < 0.2f) { message("Points too close"); return; }
  _ptWiz = true;
  _pwPhase = W_MECH;
  _pwCol = q.mech;
  _lastLR = _lastUD = true;
}

void Tuner::pointsHeader(U8G2 &d) {
  char b[20], a[12];
  const PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  if (_ptWiz) {
    static const char *const T[7] = {"Mechanism", "Zero", "Arm level", "Model", "Profile", "Refine", "Result"};
    // Step k of n, skipping the phases this mechanism doesn't have.
    int k = 0, n = 0;
    for (int ph = 0; ph < 7; ph++) {
      const bool has = !((ph == W_REF && q.mech == 0) || (ph == W_LEVEL && q.mech != 2));
      if (has) { n++; if (ph <= _pwPhase) k++; }
    }
    snprintf(a, sizeof(a), "%d/%d", k, n);
    gfxHeader(d, T[_pwPhase], a);
    return;
  }
  if (dev < 0) { gfxHeader(d, "Points", "none"); return; }
  if (ptNeedsHome() && !_ptTeach) { gfxHeader(d, "Points", "home?"); return; }
  const float pos = Can::slotPosition(_slot);
  if (_running && !_ptJog) {
    const float amps = statorNow();
    if (amps >= 0) snprintf(b, sizeof(b), "%c %.2f %.0fA", 'A' + _ptSel, fabsf(_ptGoal - pos), amps);
    else snprintf(b, sizeof(b), "%c in %.2f", 'A' + _ptSel, fabsf(_ptGoal - pos));
  }
  else { fmtNum(a, sizeof(a), pos); snprintf(b, sizeof(b), "%sr", a); }
  gfxHeader(d, _ptTeach ? "Teach" : "Points", b);
}

void Tuner::drawPoints(U8G2 &d) {
  if (_ptWiz) { drawPointsWiz(d); return; }
  const PointCfg &q = _pts[_slot];
  const int dev = Can::slotDeviceId(_slot);
  const float pos = dev >= 0 ? Can::slotPosition(_slot) : q.pt[0];
  float lo = pos, hi = pos;
  for (int i = 0; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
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
  // Chips: points, +, Tune
  const int n = q.n + 2;
  int x = 2;
  for (int i = 0; i < n; i++) {
    char l[6];
    if (i < q.n) snprintf(l, sizeof(l), "%c", 'A' + i);
    else snprintf(l, sizeof(l), "%s", i == q.n ? "+" : "Tune");
    const int w = d.getStrWidth(l) + 8;
    if (i == _ptSel) { d.drawRBox(x, 49, w, 14, 3); d.setDrawColor(0); }
    else d.drawRFrame(x, 49, w, 14, 3);
    d.drawStr(x + 4, 60, l);
    d.setDrawColor(1);
    x += w + 3;
  }
  // Hint for the chosen chip, right of the chips
  const char *hint = _ptSel < q.n ? (_ptDelMs ? "click=del" : "^go") : _ptSel == q.n ? "add" : (q.tuned ? "tuned" : "");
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
  if (head < 0.5f) { q.cruise = 0.5f; q.accel = 2; q.jerk = 40; _pwWarn = true; return; }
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
    g[3] = r.kS; g[4] = r.kV;
    if (!(g[0] > 0)) g[0] = 10.0f * r.kV;
    _pwKp0 = g[0]; _pwKd0 = g[2];
  }
  if (ph == W_REF) _pwSub = 0;
  if (ph == W_REFINE) {
    _pwMoves = 0; _pwGood = 0; _pwMoving = false; _pwRestMs = 0;
    _pwDir = 1;
    _pwLast[0] = 0;
    _ptFault = false;
    _pwStage = 0;
    ptStageApply();
  }
  if (ph == W_RESULT) ptRestoreStator();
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
        ptWizEnter(q.mech == 0 ? W_MODEL : W_REF);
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
          ptWizEnter(q.mech == 2 ? W_LEVEL : W_MODEL);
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
        ptWizEnter(W_MODEL);
      }
      return;
    }
    case W_PROFILE:
      _running = false;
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
    if (_ptCfgDev != dev && !ptWriteMotion()) { message("Write failed"); _running = false; return; }
    // Next goal: the farther of A / B.
    const float goal = fabsf(pos - a) > fabsf(pos - b) ? a : b;
    if (!ptStartMove(goal)) return;
    _pwFrom = pos;
    _pwT0 = now;
    _pwT = profileTime(goal - pos, q.cruise * _ptScale, q.accel * _ptScale) + (q.jerk > 0 ? q.accel / q.jerk : 0);
    _pwOver = 0; _pwArrMs = 0; _pwCross = 0; _pwSign = 0;
    _pwMoving = true;
    _running = true;
    return;
  }
  _running = true;
  const float dist = _ptGoal - _pwFrom, dir = sgn(dist);
  const float err = pos - _ptGoal, tol = fmaxf(0.01f * fabsf(dist), 0.01f);
  const float t = (now - _pwT0) / 1000.0f;
  _pwOver = fmaxf(_pwOver, err * dir);
  if (fabsf(err) < tol) { if (!_pwArrMs) _pwArrMs = now; } else _pwArrMs = 0;
  if (t > 0.8f * _pwT) {
    int s = err > tol * 0.5f ? 1 : err < -tol * 0.5f ? -1 : 0;
    if (s && _pwSign && s != _pwSign) _pwCross++;
    if (s) _pwSign = (int8_t)s;
  }
  const bool settled = _pwArrMs && now - _pwArrMs > 250 && t > _pwT;
  if (!settled && t < _pwT + 2.5f) return;

  // Evaluate this move.
  const float osPct = fabsf(dist) > 1e-3f ? 100.0f * _pwOver / fabsf(dist) : 0;
  const float lag = settled ? (_pwArrMs - _pwT0) / 1000.0f - _pwT : 99.0f;
  _pwMoves++;
  _pwLastOs = osPct; _pwLastLag = lag; _pwLastCross = _pwCross;
  bool good = false;
  const bool full = _pwStage >= 2;
  if (osPct > 2.0f || _pwCross >= 2) {
    g[0] *= 0.7f;
    g[2] = g[2] > 0 ? g[2] * 1.3f : 0.02f * g[0];
    snprintf(_pwLast, sizeof(_pwLast), "%s: kP %.3g", osPct > 2 ? "overshoot" : "ringing", g[0]);
  } else if (full && lag > fmaxf(0.15f, 0.15f * _pwT)) {   // slow only counts at full speed + current
    g[0] *= 1.4f;
    snprintf(_pwLast, sizeof(_pwLast), "slow: kP %.3g", g[0]);
  } else {
    good = true;
    snprintf(_pwLast, sizeof(_pwLast), full ? "clean" : "ok: faster next");
  }
  if (!good) _ptCfgDev = -1;               // rewrite gains before the next move
  _pwMoving = false;
  _pwRestMs = now;
  if (!full) {                             // gentle stage passed: next stage
    if (good) { _pwStage++; ptStageApply(); }
    _pwGood = 0;
  } else _pwGood = good ? _pwGood + 1 : 0;
  if (_pwGood >= 2 || _pwMoves >= MAX_MOVES) { _running = false; ptWizEnter(W_RESULT); }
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
      snprintf(b, sizeof(b), "kG %.3g %s  kP %.3g", q.kG, q.mech == 2 ? "cos" : "", g[0]); textRow(d, 2, b);
      textRow(d, 3, _pwWarn ? "Limit low! click: go on" : "click: test moves");
      break;
    case W_REFINE: {
      if (_pwStage < 2) snprintf(b, sizeof(b), "Hold ^  gentle %d%% %.0fA", (int)(STAGE_SCALE[_pwStage] * 100), _pwCurA);
      else snprintf(b, sizeof(b), "Hold ^  full speed");
      textRow(d, 0, b);
      snprintf(b, sizeof(b), "move %d  clean %d/2", _pwMoves, _pwGood); textRow(d, 1, b);
      if (_pwMoves) { snprintf(b, sizeof(b), "os %.1f%% lag %.2fs", _pwLastOs, _pwLastLag); textRow(d, 2, b); }
      textRow(d, 3, _pwLast[0] ? _pwLast : "click: stop + result");
      break;
    }
    case W_RESULT: {
      char x1[10], x2[10], x3[10];
      g3(x1, sizeof(x1), g[0]); g3(x2, sizeof(x2), g[2]); g3(x3, sizeof(x3), g[3]);
      snprintf(b, sizeof(b), "kP %s kD %s kS %s", x1, x2, x3); textRow(d, 0, b);
      g3(x1, sizeof(x1), g[4]); g3(x2, sizeof(x2), q.kA); g3(x3, sizeof(x3), q.kG);
      snprintf(b, sizeof(b), "kV %s kA %s kG %s", x1, x2, x3); textRow(d, 1, b);
      snprintf(b, sizeof(b), "%.0f r/s %.0f r/s2 j%.0f", q.cruise, q.accel, q.jerk); textRow(d, 2, b);
      static const char *const SD[2] = {"Save", "Discard"};
      cells(d, 3, SD, 2, _pwCol, true);
      break;
    }
  }
  d.setMaxClipWindow();
}

#endif // MOTOR_BUS_CAN
