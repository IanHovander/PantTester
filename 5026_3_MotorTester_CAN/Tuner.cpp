#include "DebugConfig.h"
#if MOTOR_BUS_CAN

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "uiAssets.h"
#include "TunerUi.h"
#include "TunerGfx.h"
#include <Preferences.h>
#include <math.h>

using namespace TunerUi;

namespace {
  const char *const MODE_NAMES[Tuner::MODE_COUNT] = {"Duty", "Voltage", "Velocity", "Position", "Shooter", "Points", "Shot"};
  const char *const GAIN_NAMES[Tuner::GAIN_COUNT] = {"kP", "kI", "kD", "kS", "kV"};
  // Plain names first; the real term (what robot code calls it) small at the right.
  const char *const ITEM_NAMES[] = {"Power", "Voltage", "Steady speed", "Position", "Shooter", "Go to a spot",
                                    "Shot", "Gains", "Auto-tune", "Setup", "Motors"};
  const char *const ITEM_TERM[] = {"duty", "", "velocity", "", "", "Motion Magic",
                                   "", "PID", "", "", "CAN"};
  // Carousel order = the learning route: spin, steady speed, go to a spot,
  // then robot-ready (setup, auto-tune), then the specials. PID gains live
  // on each tuning screen now, the motors in the bar above the ring (12-10).
  const uint8_t ORDER[] = {Tuner::DUTY, Tuner::VOLTAGE, Tuner::VELOCITY, Tuner::AB, Tuner::POSITION,
                           Tuner::IT_SETUP, Tuner::IT_AUTO, Tuner::SHOOTER, Tuner::SHOT};
  constexpr int RING_N = sizeof(ORDER);
  static_assert(RING_N <= Tuner::ITEM_COUNT, "items once");

  // Per-mode target step, fast step (after holding a while) and limit.
  struct TargetSpec { float step, fastStep, limit; };
  const TargetSpec TARGET[Tuner::BASIC_MODES] = {
    {0.05f, 0.10f, 1.0f},     // duty (fraction)
    {0.5f,  1.0f,  12.0f},    // volts
    {1.0f,  5.0f,  100.0f},   // rot/s
    {0.25f, 1.0f,  500.0f},   // rotations
  };

  constexpr uint32_t REPEAT_DELAY_MS = 400;
  constexpr uint32_t REPEAT_MS       = 110;
  constexpr uint32_t REPEAT_FAST_MS  = 1500;   // held this long -> fast steps
  constexpr uint32_t RUN_REFRESH_MS  = 300;    // CAN deadman for the Tuner's command

  // Gain values: 0, then 1-1.2-1.5-2-2.5-3-4-5-6-8 per decade, 0.001 .. 800.
  const float MANTISSA[] = {1.0f, 1.2f, 1.5f, 2.0f, 2.5f, 3.0f, 4.0f, 5.0f, 6.0f, 8.0f};
  constexpr int MANT_N = sizeof(MANTISSA) / sizeof(MANTISSA[0]);
  constexpr int DECADE_LO = -3, DECADE_HI = 4;   // to 80000: a 100:1 arm's kP is in V per arm turn
  constexpr int LADDER_N = 1 + (DECADE_HI - DECADE_LO + 1) * MANT_N;

  float ladder(int i) {
    if (i <= 0) return 0.0f;
    i -= 1;
    return MANTISSA[i % MANT_N] * powf(10.0f, (float)(DECADE_LO + i / MANT_N));
  }
  int ladderIndex(float v) {   // nearest step
    int best = 0;
    float bestErr = fabsf(v);
    for (int i = 1; i < LADDER_N; i++) {
      float e = fabsf(ladder(i) - v);
      if (e < bestErr) { bestErr = e; best = i; }
    }
    return best;
  }

  // Tuner font: helvB08 (picked 12-09 from 8 candidates: same bold feel as
  // silom, cleaner). Dev: "!ui 1 M 1" shows the old silom font to compare.
  const uint8_t *const FONTS[] = {u8g2_font_helvB08_tr, silom_8px};
  int s_font = 0;

}

// ---------------------------------------------------------------------------
// Settings (Preferences namespace "tuner")
// ---------------------------------------------------------------------------
void Tuner::begin() { load(); }
const uint8_t *Tuner::uiFont() { return FONTS[s_font]; }
void Tuner::setTrialFont(int i) { if (i >= 0 && i < (int)(sizeof(FONTS) / sizeof(FONTS[0]))) s_font = i; }

void Tuner::load() {
  Preferences p;
  if (!p.begin("tuner", true)) return;
  for (int m = 0; m < (int)MOTOR_COUNT; m++) {
    char key[8];
    snprintf(key, sizeof(key), "m%d", m);
    if (p.getBytesLength(key) == sizeof(MotorCfg)) p.getBytes(key, &_cfg[m], sizeof(MotorCfg));
    if (_cfg[m].mode >= MODE_COUNT) _cfg[m] = MotorCfg();
    snprintf(key, sizeof(key), "x%d", m);
    {
      const size_t n = p.getBytesLength(key);   // older blobs: no spinUpS yet
      if (n == sizeof(ModeCfg) || n == offsetof(ModeCfg, spinUpS)) p.getBytes(key, &_mcfg[m], n);
    }
    ModeCfg &x = _mcfg[m];
    if (x.feedSlot < -1 || x.feedSlot > 2 || x.feedSlot == m) x.feedSlot = -1;
    if (!(x.abVel > 0.0f)) x.abVel = 5.0f;
    if (!(x.spinUpS >= 0.0f && x.spinUpS <= 5.0f)) x.spinUpS = 0.0f;
    snprintf(key, sizeof(key), "a%d", m);
    if (p.getBytesLength(key) == sizeof(AutoRun)) p.getBytes(key, &_arun[m], sizeof(AutoRun));
    snprintf(key, sizeof(key), "p%d", m);
    PointCfg &q = _pts[m];
    const size_t len = p.getBytesLength(key), V1 = offsetof(PointCfg, ref);
    if (len == sizeof(PointCfg)) p.getBytes(key, &q, sizeof(PointCfg));
    else if (len == V1) p.getBytes(key, &q, V1);    // before homing / CANcoder (12-09)
    else { q.pt[0] = x.a; q.pt[1] = x.b; }          // from the old A <-> B page
    if (q.ref > 2) q.ref = 0;
    snprintf(key, sizeof(key), "l%d", m);
    if (p.getBytesLength(key) == sizeof(LimCfg)) p.getBytes(key, &_lim[m], sizeof(LimCfg));
    if (_lim[m].speed < 10 || _lim[m].speed > 100) _lim[m].speed = 100;
    if (!(_lim[m].hi > _lim[m].lo)) _lim[m].ends = 0;
    snprintf(key, sizeof(key), "g%d", m);
    if (p.getBytesLength(key) == sizeof(GearCfg)) p.getBytes(key, &_gear[m], sizeof(GearCfg));
    if (_gear[m].n > 4) _gear[m] = GearCfg();
    if (q.n < 2 || q.n > 4 || q.mech > 2) q = PointCfg();
    for (int i = 1; i < q.n; i++)                   // letters follow the track (12-10)
      for (int j = i; j > 0 && q.pt[j] < q.pt[j - 1]; j--) { float t = q.pt[j]; q.pt[j] = q.pt[j - 1]; q.pt[j - 1] = t; }
  }
  _exportSeq = p.getUInt("eseq", 0);
  _seen = p.getUShort("seen", 0);
  loadStamps(p);
  if (p.getBytesLength("shot") == sizeof(ShotCfg)) p.getBytes("shot", &_shot, sizeof(ShotCfg));
  if (_shot.tmpl > 2 || _shot.roles > 5 || !(_shot.feedS > 0)) _shot = ShotCfg();
  p.end();
  countBoot();
}

void Tuner::save() {
  if (!_dirty) return;
  Preferences p;
  if (!p.begin("tuner", false)) return;
  for (int m = 0; m < (int)MOTOR_COUNT; m++) {
    char key[8];
    snprintf(key, sizeof(key), "m%d", m);
    p.putBytes(key, &_cfg[m], sizeof(MotorCfg));
    snprintf(key, sizeof(key), "x%d", m);
    p.putBytes(key, &_mcfg[m], sizeof(ModeCfg));
    snprintf(key, sizeof(key), "a%d", m);
    p.putBytes(key, &_arun[m], sizeof(AutoRun));
    snprintf(key, sizeof(key), "p%d", m);
    p.putBytes(key, &_pts[m], sizeof(PointCfg));
    snprintf(key, sizeof(key), "g%d", m);
    p.putBytes(key, &_gear[m], sizeof(GearCfg));
    snprintf(key, sizeof(key), "l%d", m);
    p.putBytes(key, &_lim[m], sizeof(LimCfg));
  }
  p.putUInt("eseq", _exportSeq);
  p.putUShort("seen", _seen);
  saveStamps(p);
  p.putBytes("shot", &_shot, sizeof(ShotCfg));
  p.end();
  _dirty = false;
}

void Tuner::message(const char *m, uint32_t ms) {
  strncpy(_msg, m, sizeof(_msg) - 1);
  _msg[sizeof(_msg) - 1] = 0;
  _msgUntilMs = millis() + ms;
}

// ---------------------------------------------------------------------------
// Input helpers
// ---------------------------------------------------------------------------
int Tuner::repeatStep() {
  const JoyDirs &d = _j.dirs();
  int dir = d.rightEdge ? 1 : d.leftEdge ? -1 : 0;
  uint32_t now = millis();
  if (dir == 0) { _repDir = 0; return 0; }
  if (dir != _repDir) {
    _repDir = (int8_t)dir;
    _repStartMs = now;
    _repNextMs = now + REPEAT_DELAY_MS;
    return dir;
  }
  if ((int32_t)(now - _repNextMs) >= 0) {
    _repNextMs = now + REPEAT_MS;
    return dir;
  }
  return 0;
}

int Tuner::lrEdge(const JoyDirs &d) {
  if (d.xMid) { _lastLR = false; return 0; }
  if (_lastLR || !(d.leftEdge || d.rightEdge)) return 0;
  _lastLR = true;
  return d.rightEdge ? 1 : -1;
}

bool Tuner::udMove(const JoyDirs &d, uint8_t &row, uint8_t n) {
  if (!d.up && !d.down) { _lastUD = false; return false; }
  if (_lastUD) return false;
  if (d.down && row + 1 < n) { row++; _lastUD = true; return true; }
  if (d.up && row > 0)       { row--; _lastUD = true; return true; }
  return false;
}

float Tuner::rotR() const {
  const MotorSetup &m = _setup[_slot];
  return (m.dev >= 0 && m.ratio > 0.001f) ? m.ratio : 1.0f;
}

// The motor now reports positions in a new unit (its SensorToMechanismRatio
// changed): new = old * k. Everything stored in position units follows, so
// points, targets, gains and the profile mean the same physical thing.
// Volts (kS, kG) don't change; per-rotation gains scale by 1/k.
void Tuner::rescaleUnits(float k) {
  if (!(k > 0) || fabsf(k - 1.0f) < 1e-6f) return;
  _lim[_slot].lo *= k; _lim[_slot].hi *= k;   // ends follow the units
  MotorCfg &c = _cfg[_slot];
  c.target[VELOCITY] *= k; c.target[POSITION] *= k;
  for (int p = 0; p < 2; p++) {
    float *g = c.gains[p];
    g[0] /= k; g[1] /= k; g[2] /= k; g[4] /= k;   // kP kI kD kV (kS: volts)
  }
  PointCfg &q = _pts[_slot];
  for (float &x : q.pt) x *= k;
  q.level *= k; q.home *= k;
  q.kA /= k;
  q.cruise *= k; q.accel *= k; q.jerk *= k;
  ModeCfg &x = _mcfg[_slot];
  x.shootRps *= k; x.a *= k; x.b *= k; x.abVel *= k;
  AutoRun &r = _arun[_slot];
  r.kV /= k; r.kA /= k;
  _gainsDev[_slot][0] = _gainsDev[_slot][1] = -1;   // rewrite them before the next run
  _ptCfgDev = -1;
  mvForget();                                    // old scores were in the old units
  markDirty();
  save();
}

// While a Steady speed / Position run holds still, say what to change when it
// misses (header message). Steady speed: kV is the volts per rot/s; if it runs
// slow, the volts it needed / the speed it reached is the kV that hits the
// target. Position: stopping short means kP can't beat friction that close.
void Tuner::advise(const MotorCfg &c) {
  const uint32_t now = millis();
  const float t = c.target[c.mode];
  const float x = c.mode == VELOCITY ? Can::slotVelocity(_slot) : Can::slotPosition(_slot);
  static float last = 0; static uint32_t calmMs = 0, saidMs = 0, runMs = 0;
  if (now - runMs > 200) { calmMs = now; saidMs = 0; }   // a new run
  runMs = now;
  const float tol = c.mode == VELOCITY ? fmaxf(0.03f * fabsf(t), 0.3f / rotR()) : fmaxf(0.01f / rotR(), 0.0f);
  if (fabsf(x - last) > (c.mode == VELOCITY ? 0.01f * fabsf(t) + 0.05f / rotR() : 0.002f / rotR())) calmMs = now;
  last = x;
  if (now - calmMs < 1000 || (saidMs && now - saidMs < 3000)) return;
  const float err = x - t;
  if (fabsf(err) <= tol || fabsf(t) < 1e-3f) return;
  char m[24];
  const float *g = c.gains[pidSlot()];
  if (c.mode == VELOCITY) {
    Kraken::Elec e;
    const bool slow = fabsf(x) < fabsf(t);
    const bool got = Can::slotElec(_slot, e) && e.outMs;
    if (got && slow && _setup[_slot].dev >= 0 && fabsf(e.motorV) > 0.97f * _setup[_slot].limitV)
      snprintf(m, sizeof(m), "Slow: at %.0fV limit", _setup[_slot].limitV);   // no gain fixes that
    else if (got && fabsf(x) > 0.1f / rotR()) {
      const float kv = (fabsf(e.motorV) - g[3]) / fabsf(x);   // what it really takes
      snprintf(m, sizeof(m), "%s %.0f%%: kV %.3g", slow ? "Slow" : "Fast", 100.0f * fabsf(err) / fabsf(t), kv);
    } else snprintf(m, sizeof(m), "%s: %s kV", slow ? "Slow" : "Fast", slow ? "raise" : "lower");
  } else {
    snprintf(m, sizeof(m), "%.3gr off: raise kP", fabsf(err));
  }
  message(m, 2900);
  saidMs = now;
}

void Tuner::adjustTarget(int dir, uint32_t heldMs) {
  MotorCfg &c = _cfg[_slot];
  if (c.mode >= BASIC_MODES) { modeAdjust(dir); return; }
  TargetSpec t = TARGET[c.mode];
  if (c.mode == VELOCITY || c.mode == POSITION) {   // mechanism units: scale to the gearing
    const float R = rotR();
    auto nice = [](float x) {                        // down to 1 / 2 / 5 x 10^n
      const float e = powf(10.0f, floorf(log10f(x))), m = x / e;
      return (m >= 5 ? 5 : m >= 2 ? 2 : 1) * e;
    };
    t.step = nice(t.step / R); t.fastStep = nice(t.fastStep / R); t.limit = t.limit / R;
  }
  float step = heldMs >= REPEAT_FAST_MS ? t.fastStep : t.step;
  float v = c.target[c.mode] + dir * step;
  v = roundf(v / t.step) * t.step;            // stay on the grid
  if (v > t.limit) v = t.limit;
  if (v < -t.limit) v = -t.limit;
  if (fabsf(v) < t.step * 0.5f) v = 0.0f;
  c.target[c.mode] = v;
  markDirty();
}

// Write this mode's gains to the motor if it hasn't had them yet (new motor,
// or edited since). Returns false if the motor didn't take them.
bool Tuner::ensureGains() { return ensureGainsFor(_slot, pidSlot()); }

bool Tuner::ensureGainsFor(uint8_t slot, uint8_t pid) {
  int dev = Can::slotDeviceId(slot);
  if (dev < 0) return false;
  if (_gainsDev[slot][pid] == dev) return true;
  int r = Can::writeGains(slot, pid, _cfg[slot].gains[pid], GAIN_COUNT);
  if (r != 0) { message("Gains write failed"); return false; }
  _gainsDev[slot][pid] = (int8_t)dev;
  return true;
}

void Tuner::drive() {
  // Saved soft limits (left by older firmware) must not hold back any mode.
  if (_softDev[_slot] >= 0) {
    if (_softDev[_slot] == Can::slotDeviceId(_slot)) {
      Can::ConfigParam p[2] = {Can::cfgInt(Kraken::Cfg::FWD_SOFT_EN, 0), Can::cfgInt(Kraken::Cfg::REV_SOFT_EN, 0)};
      if (Can::configWrite(_slot, p, 2) != 0) message("Soft limit off failed");
    }
    _softDev[_slot] = -1;
  }
  if (safetyHot()) return;               // no command: the run lease lapses, it stops
  if (_page == SHOTP) { shotDrive(); return; }
  if (_page == PTS) { pointsDrive(); return; }
  if (_page == LEARN) { learnDrive(); return; }
  if (_page == GUIDE || _page == AUTO) { Can::setTestControl(_slot, _gCtl, _gCmd, _gPid, RUN_REFRESH_MS); return; }
  const MotorCfg &c = _cfg[_slot];
  if (c.mode == SHOOTER) {
    const ModeCfg &m = _mcfg[_slot];
    if (m.spinUpS > 0.0f)
      Can::setTestControl(_slot, Can::Ctl::MMVelocity, m.shootRps, 0, RUN_REFRESH_MS, fabsf(m.shootRps) / m.spinUpS);
    else
      Can::setTestControl(_slot, Can::Ctl::Velocity, m.shootRps, 0, RUN_REFRESH_MS);
    if (_feedOn && m.feedSlot >= 0 && m.feedSlot != _slot)
      Can::setTestControl((uint8_t)m.feedSlot, Can::Ctl::Duty, m.feedDuty, 0, RUN_REFRESH_MS);
    return;
  }
  if (c.mode == AB) { Can::setTestControl(_slot, Can::Ctl::Position, _pSet, 1, RUN_REFRESH_MS, _pVel); return; }
  if (c.mode == VELOCITY || c.mode == POSITION) advise(c);
  Can::Ctl ctl = c.mode == VOLTAGE  ? Can::Ctl::Voltage
               : c.mode == VELOCITY ? Can::Ctl::Velocity
               : c.mode == POSITION ? Can::Ctl::Position : Can::Ctl::Duty;
  Can::setTestControl(_slot, ctl, c.target[c.mode], pidSlot(), RUN_REFRESH_MS);
}

// ---------------------------------------------------------------------------
// Motor settings (read from the motor; written as soon as they change)
// ---------------------------------------------------------------------------
int Tuner::writeCfgF(uint16_t id, float v) {
  Can::ConfigParam p = Can::cfgFloat(id, v);
  return Can::configWrite(_slot, &p, 1);
}
int Tuner::writeCfgI(uint16_t id, int32_t v) {
  Can::ConfigParam p = Can::cfgInt(id, v);
  return Can::configWrite(_slot, &p, 1);
}

// Peak volts both ways, and peak duty to match (duty isn't volt-limited).
int Tuner::writeLimit(float volts) {
  if (volts > 16.0f) volts = 16.0f;
  float duty = volts >= 15.9f ? 1.0f : volts / 12.0f;
  if (duty > 1.0f) duty = 1.0f;
  Can::ConfigParam p[4] = {Can::cfgFloat(Kraken::Cfg::PEAK_FWD_V, volts), Can::cfgFloat(Kraken::Cfg::PEAK_REV_V, -volts),
                           Can::cfgFloat(Kraken::Cfg::PEAK_FWD_DUTY, duty), Can::cfgFloat(Kraken::Cfg::PEAK_REV_DUTY, -duty)};
  int r = Can::configWrite(_slot, p, 4);
  if (r == 0) _setup[_slot].limitV = volts;
  return r;
}

// Read this slot's motor settings once per device (force = again). A motor
// still at the factory peak gets the +-5 V bring-up limit. Only 2026 firmware
// config IDs are known; other years are left alone.
bool Tuner::loadSetup(bool force) {
  MotorSetup &m = _setup[_slot];
  const int dev = Can::slotDeviceId(_slot);
  if (dev < 0) return false;
  if (m.dev == dev && !force) return true;
  if (m.tried == dev && !force) return false;
  const Kraken::Proto pr = Can::deviceProto(dev);
  if (pr == Kraken::Proto::Unknown) return false;    // year not known yet: next time
  m = MotorSetup();
  m.tried = (int8_t)dev;
  if (pr != Kraken::Proto::Y2026) return false;
  const uint16_t ids[] = {Kraken::Cfg::PEAK_FWD_V, Kraken::Cfg::SENSOR_TO_MECH, Kraken::Cfg::INVERTED, Kraken::Cfg::NEUTRAL_MODE,
                          Kraken::Cfg::FB_SOURCE, Kraken::Cfg::FB_REMOTE_ID, Kraken::Cfg::ROTOR_TO_SENSOR,
                          Kraken::Cfg::STATOR_LIMIT, Kraken::Cfg::STATOR_LIMIT_EN, Kraken::Cfg::FWD_SOFT_EN, Kraken::Cfg::REV_SOFT_EN};
  constexpr int N = sizeof(ids) / sizeof(ids[0]);
  uint32_t raw[N]; bool found[N] = {false};
  if (Can::readConfigs(dev, ids, raw, found, N) < 0 || !(found[0] && found[1] && found[2] && found[3])) {
    message("Can't read settings"); return false;
  }
  m.dev = (int8_t)dev;
  m.limitV = Can::rawToFloat(raw[0]);
  m.s2m = Can::rawToFloat(raw[1]);
  m.inverted = raw[2] != 0;
  m.brake = raw[3] != 0;
  m.fbSrc = found[4] ? (uint8_t)raw[4] : 0;
  m.fbId = found[5] ? (uint8_t)raw[5] : 0;
  const float rts = found[6] ? Can::rawToFloat(raw[6]) : 1.0f;
  m.ratio = m.fbSrc == 1 ? m.s2m * rts : m.s2m;
  m.stator = found[7] && found[8] && raw[8] ? Can::rawToFloat(raw[7]) : 0.0f;
  // Soft limits left on (by Points, before a restart): clear them before
  // any other mode runs.
  if ((found[9] && raw[9]) || (found[10] && raw[10])) _softDev[_slot] = (int8_t)dev;
  // A tune that was cut off (restart) left a low current limit: put it back.
  {
    Preferences p; char key[8]; snprintf(key, sizeof(key), "sr%d", _slot);
    if (p.begin("tuner", false)) {
      if (p.isKey(key)) {
        const float a = p.getFloat(key, 0);
        Can::ConfigParam c[2] = {Can::cfgFloat(Kraken::Cfg::STATOR_LIMIT, a > 0 ? a : 120.0f), Can::cfgInt(Kraken::Cfg::STATOR_LIMIT_EN, a > 0 ? 1 : 0)};
        if (Can::configWrite(_slot, c, 2) == 0) { p.remove(key); m.stator = a; }
      }
      p.end();
    }
  }
  if (m.limitV >= 15.9f) {
    if (writeLimit(5.0f) == 0) message("New motor: max 5 V", 2500);
  }
  return true;
}

// Current/temp frames come at 4 Hz by default: ask for 20 Hz (the motor
// forgets at power-up, so ask again whenever they arrive slowly). And say so
// when a new fault appears (CANcoder missing, brownout, ...).
void Tuner::elecCheck() {
  const int dev = Can::slotDeviceId(_slot);
  Kraken::Elec e;
  if (dev < 0 || !Can::slotElec(_slot, e)) { _elecDev = -1; _lastFaults = 0; return; }
  const uint32_t now = millis();
  if (dev != _elecDev) { _elecDev = (int8_t)dev; _elecLastMs = e.elecMs; _lastFaults = e.faults; _rateTryMs = 0; return; }
  if (e.elecMs && e.elecMs != _elecLastMs) {
    const uint32_t gap = e.elecMs - _elecLastMs;
    _elecLastMs = e.elecMs;
    if (gap > 150 && gap < 1000 && !_running && (!_rateTryMs || now - _rateTryMs > 3000)) {
      _rateTryMs = now;
      Can::setStatusRates(_slot, 50, 100);
    }
  }
  if (e.faultMs) {
    const uint32_t fresh = e.faults & ~_lastFaults & ~Kraken::Fault::QUIET;
    _lastFaults = e.faults;
    if (fresh & Kraken::Fault::REMOTE_SENSOR) message("Motor: CANcoder missing", 3000);
    else if (fresh & Kraken::Fault::BROWNOUT) message("Brownout: weak supply", 3000);
    else if (fresh) {
      char b[24]; snprintf(b, sizeof(b), "Motor fault bit %d", __builtin_ctz(fresh));
      message(b, 3000);
    }
  }
}

float Tuner::statorNow() const {
  Kraken::Elec e;
  if (!Can::slotElec(_slot, e) || !e.elecMs) return -1.0f;
  return fabsf(e.statorA);
}

// ---------------------------------------------------------------------------
// Step
// ---------------------------------------------------------------------------
void Tuner::step() {
  stampCheck();
  // A motor that left the bus may have restarted (position from 0): home again.
  for (int i = 0; i < (int)MOTOR_COUNT; i++) if (Can::slotDeviceId(i) < 0) _homed[i] = false;
  if (_s.tunerOpen) elecCheck();
  // Points' travel window only while Points is open on that slot.
  for (int i = 0; i < (int)MOTOR_COUNT; i++)
    if (_travelOn[i] && !(_s.tunerOpen && _page == PTS && i == _slot)) { Can::setTravelLimits(i, false); _travelOn[i] = false; }
  newMotorCheck();                // may open the Tuner on the new-motor popup
  if (!_s.tunerOpen) {
    if (_wasOpen) {
      _wasOpen = false; _running = false; _s.tunerRun = false; save();
      if (_wasRunning) { _wasRunning = false; onStop(); }
      closeRobot();
    }
    if (_dirty && millis() - _dirtyMs > 3000) save();   // e.g. stamps, clock
    return;
  }
  if (!_wasOpen) {   // just opened
    _wasOpen = true;
    _slot = (uint8_t)_s.motor;
    _page = HOME;
    _row = ROW_TARGET;
    jumpToItem(_cfg[_slot].mode < MODE_COUNT ? _cfg[_slot].mode : 0);
    _homeBar = false;
    _runArmed = false;
    _lastUD = _lastLR = true;     // stick must return to neutral first
    _running = false;
    return;                       // the long press that opened us is still this step's event
  }
  if (_dirty && !_running && millis() - _dirtyMs > 3000) save();   // survive a power-off
  if (_devHome) {                 // dev/test: known starting screen
    closeRobot();
    _slot = (uint8_t)_s.motor;    // the motor the command named, even if already open
    _page = HOME; _homeBar = false; _running = false; _runArmed = false; _lastUD = _lastLR = true;
    jumpToItem(_devHome - 1 < ITEM_COUNT ? _devHome - 1 : 0);
    _devHome = 0;
    return;
  }

  const JoyDirs &d = _j.dirs();

  if (_j.longPress()) {
    _running = false;
    _lastUD = _lastLR = true;
    _clickPendMs = 0;
    if (_page == QR) { _page = _qrBack; return; }
    if (_page == LEARN) { closeLearn(false); return; }
    if (_page == NEWM) { if (_nmDev >= 0) _nmIgnore |= 1ULL << _nmDev; closeNewMotor(); return; }
    if (_page == BUS) { openMotors(); _barSel = 3; return; }
    if (_page == HOME && _homeBar) { _homeBar = false; return; }
    if (_page == GAINS) {
      if (_pidAdj) {                       // adjusting: put the value back
        float *v = pidVal(pidCellAt(_pidR, _pidC));
        if (v) { const float now = *v; *v = _pidWas; pidChanged(pidCellAt(_pidR, _pidC), now); }
        _pidAdj = false; message("Undone"); return;
      }
      _page = _pidBack; _lastUD = _lastLR = _dnLatch = true; return;
    }
    if (_page == ROBOT) { closeRobot(); _page = BUS; return; }
    if (_page == NUM) { _page = _num.back; message("Canceled"); return; }
    if (_page == GEAR) { _page = SETUP; return; }
    if (_page == PTS && _ptTeach) { _ptTeach = false; _ptJog = 0; return; }
    if (_page == PTS && _ptLim) {
      if (_ptEndTeach >= 0) { _ptEndTeach = -1; _ptJog = 0; return; }
      _ptLim = false; return;
    }
    if (_page == PTS && _ptOff) { _ptOff = _ptOffGo = false; _ptScale = 1.0f; return; }
    if (_page == PTS && _ptWiz) {
      if (_ptEndTeach >= 0 || (_pwPhase == W_POINTS && _pwSub > 0)) { _ptEndTeach = -1; _pwSub = 0; _ptJog = 0; return; }   // back out of teaching only
      if (_pwPhase >= W_PROFILE) { float *g = _cfg[_slot].gains[1]; g[0] = _pwKp0; g[2] = _pwKd0; _ptCfgDev = -1; }
      _sgAuto = false;
      ptRestoreStator();
      _ptWiz = false; message("Tune canceled"); return;
    }
    if (_page == AUTO && _ptAutoReturn) { save(); Can::watchDevice(-1); autoBackToPoints(false); return; }
    if (_page == DEVICE) { if (_devBack == HOME) openMotors(); else _page = BUS; }
    else if (_page == GUIDE) { _page = SETUP; save(); Can::watchDevice(-1); }
    else if (_page == AUTO)  { _page = HOME; save(); Can::watchDevice(-1); }
    else if (_page != HOME)   { _page = HOME; }
    else { _s.tunerOpen = false; _s.tunerRun = false; _wasOpen = false; save(); return; }
    _s.tunerRun = false;
    return;
  }

  // A click waits DBL_MS for a second one: a double click opens this page's QR.
  constexpr uint32_t DBL_MS = 350;
  const uint32_t nowMs = millis();
  _click = false;
  if (_j.shortClick()) {
    if (_clickPendMs && nowMs - _clickPendMs <= DBL_MS) { _clickPendMs = 0; learnFromPage(); }
    else _clickPendMs = nowMs ? nowMs : 1;
  } else if (_clickPendMs && nowMs - _clickPendMs > DBL_MS) {
    _clickPendMs = 0;
    _click = true;
  }

  switch (_page) {
    case HOME:   stepHome(d); break;
    case GAINS:  stepGains(d); break;
    case BUS:    stepBus(d); break;
    case DEVICE: stepDevice(d); break;
    case SETUP:  stepSetup(d); break;
    case GUIDE:  stepGuide(d); break;
    case SHOOT:  stepShoot(d); break;
    case ABPAGE: stepAB(d); break;
    case PTS:    stepPoints(d); break;
    case NUM:    stepNum(d); break;
    case GEAR:   stepGear(d); break;
    case AUTO:   stepAuto(d); break;
    case QR:     stepQr(); break;
    case ROBOT:  stepRobot(d); break;
    case SHOTP:  stepShot(d); break;
    case RUNP:   stepRun(d); break;
    case NEWM:   stepNewMotor(d); break;
    case MOTORS: stepMotors(d); break;
    case LEARN:  stepLearn(d); break;
  }

  // Stopping a move must stop the mechanism: releasing Run disables the motor
  // at once, and a coast-mode Kraken at speed rolls on far past the point.
  // On pages that move to positions, brake (0 V, brake override) for 0.5 s.
  const uint32_t stepNow = millis();
  if (_wasRunning && !_running) {
    onStop();
    const bool posPage = _page == PTS || _page == AUTO || _page == GUIDE ||
                         (_page == RUNP && _cfg[_slot].mode == POSITION);
    if (posPage) _brakeUntilMs = stepNow + 500;
  }
  _wasRunning = _running;
  const bool braking = !_running && (int32_t)(_brakeUntilMs - stepNow) > 0;
  _s.tunerRun = _running || braking;
  if (_running) { modeTick(); drive(); }
  else if (braking) Can::setTestControl(_slot, Can::Ctl::Voltage, 0.0f, 0, 100);
}

void Tuner::stepHome(const JoyDirs &d) {
  _running = false;
  _car.n = RING_N;
  const int dev = Can::slotDeviceId(_slot);
  if (dev >= 0) loadSetup();   // once per motor: read settings, enforce the limit

  if (_homeBar) { stepHomeBar(d); return; }
  int e = lrEdge(d);
  if (e) _car.move(e);
  // Up: the motor bar (which motor the tools act on).
  if (!d.up && !d.down) _lastUD = false;
  else if (!_lastUD) {
    _lastUD = true;
    if (d.up) { openMotors(); return; }
  }
  if (!clicked()) return;
  const int it = curItem();
  _lastUD = _lastLR = true;
  if (!(_seen & (1u << it))) {          // first time: mark it, and explain it first
    _seen |= 1u << it; markDirty();
    if (learnHas(it)) { openLearn(it, true); return; }
  }
  openItem(it);
}

int Tuner::curItem() const { return ORDER[_car.sel % RING_N]; }

void Tuner::jumpToItem(int it) {
  _car.n = RING_N;
  for (int i = 0; i < RING_N; i++) if (ORDER[i] == it) { _car.jump(i); return; }
  _car.jump(0);
}

void Tuner::openItem(int it) {
  MotorCfg &c = _cfg[_slot];
  const int dev = Can::slotDeviceId(_slot);
  char buf[24];
  _page = HOME;
  jumpToItem(it);
  if (it < MODE_COUNT) {
    if (c.mode != it) { c.mode = (uint8_t)it; markDirty(); }
    _lastUD = _lastLR = true;
    if (it < BASIC_MODES) { _page = RUNP; _runArmed = false; }
    else openModePage();
    return;
  }
  if (it == IT_PID) { openPid(c.mode == AB ? PIDC_PTS : c.mode == POSITION ? PIDC_POS : PIDC_VEL); return; }
  if (it == IT_CAN) { openMotors(); return; }
  if (dev < 0) { emptyMsg(buf, sizeof(buf)); message(buf, 2500); return; }
  loadSetup(true);
  if (it == IT_AUTO) { openAuto(); return; }
  _page = SETUP;
  _sRow = 0; _sCol = 0;
  _lastUD = _lastLR = true;
}

// Run screen (Duty / Voltage / Velocity / Position): hold up = run,
// left/right = target, click = 0 (Position: zero the motor here).
void Tuner::stepRun(const JoyDirs &d) {
  const int dev = Can::slotDeviceId(_slot);
  if (dev >= 0 && !_running) loadSetup();
  if (runRow(d, true)) return;
  int s = repeatStep();
  if (s) adjustTarget(s, millis() - _repStartMs);
  if (!d.down) _dnLatch = false;
  else if (!_dnLatch) {                  // down: this mode's PID page
    _dnLatch = true;
    if (closedLoop()) { openPid(_cfg[_slot].mode == POSITION ? PIDC_POS : PIDC_VEL); return; }
  }
  if (!clicked()) return;
  const MotorCfg &c = _cfg[_slot];
  const float t = c.target[c.mode];
  switch (c.mode) {
    case DUTY:     numOpen(NUM_TARGET, 0, "Duty", t * 100.0f, -100.0f, 100.0f, 3, 1, "% of battery"); break;
    case VOLTAGE:  numOpen(NUM_TARGET, 0, "Voltage", t, -16.0f, 16.0f, 2, 2, "volts"); break;
    case VELOCITY: numOpen(NUM_TARGET, 0, "Velocity", t, -512.0f, 512.0f, 3, 2, "rot/s"); break;
    default:       numOpen(NUM_TARGET, 0, "Position", t, -8000.0f, 8000.0f, 4, 3, "rot", "Zero here"); break;
  }
}

// ---------------------------------------------------------------------------
// PID page
// ---------------------------------------------------------------------------
namespace {
  // Grid: left column feedback, right feedforward, last row the profile.
  const uint8_t PID_GRID[4][2] = {{Tuner::PC_KP, Tuner::PC_KS}, {Tuner::PC_KI, Tuner::PC_KV},
                                  {Tuner::PC_KD, Tuner::PC_KG}, {Tuner::PC_CRUISE, Tuner::PC_ACCEL}};
  const char *const PID_NAME[] = {"kP", "kI", "kD", "kS", "kV", "kG", "Speed", "Accel"};
  const char *const PID_UNIT[] = {"V per rot", "V per rot*s", "V per rot/s", "V to move", "V per rot/s",
                                  "V to hold up", "rot/s top", "rot/s/s"};
  void pidFmt(char *b, size_t n, float v) {
    if (v == 0) snprintf(b, n, "0");
    else if (fabsf(v) >= 100) snprintf(b, n, "%.0f", v);
    else snprintf(b, n, "%.3g", v);
  }
}

void Tuner::openPid(uint8_t ctx) {
  _pidCtx = ctx;
  _pidBack = _page == HOME ? (ctx == PIDC_PTS ? PTS : RUNP) : _page;
  _pidR = 0; _pidC = 0; _pidAdj = false;
  _page = GAINS;
  _lastUD = _lastLR = true;
  _udRep = 0;
}

uint8_t Tuner::pidCellAt(int r, int c) const {
  if (r < 0 || r > 3 || c < 0 || c > 1) return PC_NONE;
  const uint8_t k = PID_GRID[r][c];
  if (_pidCtx != PIDC_PTS && (k == PC_KG || k == PC_CRUISE || k == PC_ACCEL)) return PC_NONE;
  return k;
}

float *Tuner::pidVal(uint8_t cell) {
  float *g = _cfg[_slot].gains[_pidCtx == PIDC_VEL ? 0 : 1];
  PointCfg &q = _pts[_slot];
  switch (cell) {
    case PC_KP: return &g[0];
    case PC_KI: return &g[1];
    case PC_KD: return &g[2];
    case PC_KS: return &g[3];
    case PC_KV: return &g[4];
    case PC_KG: return &q.kG;
    case PC_CRUISE: return &q.cruise;
    case PC_ACCEL: return &q.accel;
    default: return nullptr;
  }
}

// A value changed (it was `old`): saved, and sent to the motor before the
// next run / move (Go to a spot writes it while idle).
void Tuner::pidChanged(uint8_t cell, float old) {
  const uint8_t pid = _pidCtx == PIDC_VEL ? 0 : 1;
  if (cell == PC_ACCEL && old > 0) _pts[_slot].jerk *= _pts[_slot].accel / old;   // same S-curve time
  _gainsDev[_slot][pid] = -1;
  if (_pidCtx == PIDC_PTS) _ptCfgDev = -1;
  markDirty();
}

void Tuner::stepGains(const JoyDirs &d) {
  _running = false;
  const uint32_t now = millis();
  if (!_pidAdj) {                          // move around the grid
    int e = lrEdge(d);
    if (e) { const int c = _pidC + e; if (pidCellAt(_pidR, c) != PC_NONE) _pidC = (uint8_t)c; }
    if (!d.up && !d.down) _lastUD = false;
    else if (!_lastUD) {
      _lastUD = true;
      int r = _pidR + (d.down ? 1 : -1);
      while (r >= 0 && r <= 3 && pidCellAt(r, _pidC) == PC_NONE && pidCellAt(r, 0) == PC_NONE) r += d.down ? 1 : -1;
      if (r >= 0 && r <= 3) { _pidR = (uint8_t)r; if (pidCellAt(_pidR, _pidC) == PC_NONE) _pidC = 0; }
    }
    if (clicked()) {
      float *v = pidVal(pidCellAt(_pidR, _pidC));
      if (v) { _pidAdj = true; _pidWas = *v; _udRep = 0; _lastLR = true; }
    }
    return;
  }
  // Adjusting: up/down steps the value ladder (hold repeats), left/right =
  // type it exactly, click = done.
  const uint8_t cell = pidCellAt(_pidR, _pidC);
  float *v = pidVal(cell);
  if (!v) { _pidAdj = false; return; }
  const int dir = d.up ? 1 : d.down ? -1 : 0;
  int s = 0;
  if (!dir) _udRep = 0;
  else if (dir != _udRep) { _udRep = (int8_t)dir; _udNextMs = now + REPEAT_DELAY_MS; s = dir; }
  else if ((int32_t)(now - _udNextMs) >= 0) { _udNextMs = now + REPEAT_MS; s = dir; }
  if (s) {
    const float old = *v;
    int i = ladderIndex(old) + s;
    const int lo = (cell == PC_CRUISE || cell == PC_ACCEL) ? 1 : 0;   // a profile is never 0
    if (i < lo) i = lo;
    if (i >= LADDER_N) i = LADDER_N - 1;
    *v = ladder(i);
    pidChanged(cell, old);
  }
  if (lrEdge(d)) {
    static char title[12];
    snprintf(title, sizeof(title), "%s exact", PID_NAME[cell]);
    const bool prof = cell == PC_CRUISE || cell == PC_ACCEL;
    numOpen(NUM_GAIN, cell, title, *v, 0.0f, prof ? 99999.0f : 999.99999f, prof ? 5 : 3, prof ? 1 : 5, PID_UNIT[cell]);
    return;
  }
  if (clicked()) { _pidAdj = false; message("Set"); }
}

void Tuner::pidHeader(U8G2 &d) {
  const uint8_t cell = pidCellAt(_pidR, _pidC);
  if (_pidAdj) { gfxHeader(d, "^v change", "> type"); return; }
  gfxHeader(d, "PID", cell < PC_NONE ? PID_UNIT[cell] : "");
}

// Devices on the CAN bus page: every Talon heard now, plus pinned IDs that
// are missing (so a pinned-but-unplugged motor still shows, as "gone").
int Tuner::busList(int8_t *ids, int max) const {
  uint64_t seen = Can::talonsSeen();
  for (int i = 0; i < 3; i++) {
    int a = Can::slotPinned(i) ? Can::slotAssignedId(i) : -1;
    if (a >= 0) seen |= 1ULL << a;
  }
  int n = 0;
  for (int d = 0; d < 64 && n < max; d++) if (seen & (1ULL << d)) ids[n++] = (int8_t)d;
  return n;
}

void Tuner::stepBus(const JoyDirs &d) {
  _running = false;
  int8_t ids[16];
  int n = busList(ids, 16);
  if (_bRow > n) _bRow = (uint8_t)n;
  udMove(d, _bRow, (uint8_t)(n + 1));
  if (_bRow == n) {                      // last row: Robot CAN check
    _blinkSel = -1;
    if (clicked()) openRobot();
    return;
  }
  const int dev = ids[_bRow];

  // left/right: which slot this device is (none, M1, M2, M3), saved.
  int e = lrEdge(d);
  if (e) {
    int pinned = -1;
    for (int i = 0; i < 3; i++) if (Can::slotPinned(i) && Can::slotAssignedId(i) == dev) pinned = i;
    int next = pinned + e;               // -1 = no slot
    if (next < -1) next = 2;
    if (next > 2) next = -1;
    if (pinned >= 0) Can::pinSlot(pinned, -1);
    if (next >= 0) Can::pinSlot(next, dev);
  }
  // Resting on a row for 0.6 s blinks that motor (once per visit).
  if (dev != _blinkSel) { _blinkSel = (int8_t)dev; _bSelMs = millis(); }
  else if (_bSelMs && millis() - _bSelMs > 600) {
    _bSelMs = 0;
    if (Can::devicePresent(dev)) Can::blink(dev);
  }
  if (clicked()) openDevice(dev);
}

void Tuner::openDevice(int dev) {
  _devId = (int8_t)dev;
  _newId = (int8_t)dev;
  _dRow = 0; _dCol = 0;
  _resetArmMs = 0;
  _page = DEVICE;
  _lastUD = _lastLR = true;
}

// Device page rows: [Blink | Tune >], CAN ID, Factory reset, Bring-up guide.
void Tuner::stepDevice(const JoyDirs &d) {
  _running = false;
  const int dev = _devId;
  udMove(d, _dRow, 4);
  int e = lrEdge(d);
  if (_dRow == 0 && e) { int c = _dCol + e; _dCol = (uint8_t)(c < 0 ? 0 : c > 2 ? 2 : c); }
  if (_dRow == 1) {
    int s = repeatStep();
    if (s) { int v = _newId + s; _newId = (int8_t)(v < 0 ? 0 : v > 62 ? 62 : v); }
  } else {
    _repDir = 0;
  }
  if (_resetArmMs && millis() - _resetArmMs > 3000) _resetArmMs = 0;
  if (!clicked()) return;
  if (!Can::devicePresent(dev)) { message("Not on the bus"); return; }
  const int slot = Can::deviceSlot(dev);
  switch (_dRow) {
    case 0:
      if (_dCol == 0) { message(Can::blink(dev) == 0 ? "Blinking" : "Blink failed"); break; }
      if (_dCol == 2) {           // Move: free its slot; the new-motor popup asks where
        if (slot >= 0) Can::pinSlot((uint8_t)slot, -1);
        _nmIgnore &= ~(1ULL << dev);
        _nmCheckMs = 0;
        break;
      }
      if (slot < 0) { message("Give it a slot first"); break; }
      _slot = (uint8_t)slot; _s.motor = (UiMotor)slot;
      _page = HOME; _homeBar = false; _row = ROW_TARGET; _runArmed = false;
      jumpToItem(_cfg[_slot].mode);
      break;
    case 1: {
      if (_newId == dev) { message("Already that ID"); break; }
      int r = Can::setDeviceId(dev, _newId);
      if (r == 0) {
        char b[22]; snprintf(b, sizeof(b), "Now ID %d", _newId);
        message(b);
        _devId = _newId;
        for (int i = 0; i < 3; i++) _setup[i].dev = _setup[i].tried = -1;
      } else {
        message(r == -6 ? "ID taken on bus" : "ID change failed");
      }
      break;
    }
    case 2:
      if (!_resetArmMs) { _resetArmMs = millis(); message("Click again to reset", 3000); break; }
      _resetArmMs = 0;
      if (Can::factoryDefault(dev) == 0) {
        for (int i = 0; i < 3; i++) if (_setup[i].dev == dev) _setup[i].dev = _setup[i].tried = -1;   // re-read, re-limit
        for (int i = 0; i < 3; i++) for (int p = 0; p < 2; p++) if (_gainsDev[i][p] == dev) _gainsDev[i][p] = -1;
        message("Factory reset done");
      } else {
        message("Reset failed");
      }
      break;
    case 3:
      if (slot < 0) { message("Assign to M1-M3 first"); break; }
      _slot = (uint8_t)slot; _s.motor = (UiMotor)slot;
      openGuide();
      break;
  }
}

// Setup rows: Bring-up guide >, Limit, Ratio, [Invert | Brake | Follow].
void Tuner::stepSetup(const JoyDirs &d) {
  _running = false;
  MotorSetup &m = _setup[_slot];
  udMove(d, _sRow, 4);
  const bool known = m.dev >= 0 && m.dev == Can::slotDeviceId(_slot);
  if (_sRow == 1 || _sRow == 2) {
    int s = repeatStep();
    if (s && !known) { message("Settings not read"); return; }
    if (s && _sRow == 1) {
      float v = listStep(LIMITS, LIMITS_N, m.limitV, s);
      if (writeLimit(v) != 0) message("Write failed");
    } else if (s) {
      float v = listStep(RATIOS, RATIOS_N, m.ratio, s);
      if (writeRatio(v) != 0) message("Write failed");
    }
  } else {
    _repDir = 0;
    int e = lrEdge(d);
    if (e && _sRow == 3) { int c = _sCol + e; _sCol = (uint8_t)(c < 0 ? 0 : c > 2 ? 2 : c); }
    if (e && _sRow == 0) _sTop = e > 0 ? 1 : 0;
  }
  if (!clicked()) return;
  if (_sRow == 0) { if (_sTop) openAuto(); else openGuide(); return; }
  if (_sRow == 1 || _sRow == 2) {
    if (!known) { message("Settings not read"); return; }
    if (_sRow == 1) numOpen(NUM_LIMIT, 0, "Limit", m.limitV, 0.5f, 16.0f, 2, 2, "volts, both ways");
    else            openGear();
    return;
  }
  if (_sRow != 3) return;
  if (_sCol == 2) {   // follower: none -> follows other motor -> opposed -> next motor ...
    bool opp = false;
    int lead = Can::followerOf(_slot, &opp);
    int a = _slot == 0 ? 1 : 0, b = _slot == 2 ? 1 : 2;   // the other two slots
    if (lead < 0)               Can::setFollower(_slot, a, false);
    else if (lead == a && !opp) Can::setFollower(_slot, a, true);
    else if (lead == a)         Can::setFollower(_slot, b, false);
    else if (!opp)              Can::setFollower(_slot, b, true);
    else                        Can::setFollower(_slot, -1, false);
    if (lead < 0 && Can::followerOf(_slot) < 0) message("That one follows too");
    return;
  }
  if (!known) { message("Settings not read"); return; }
  if (_sCol == 0) {
    if (writeCfgI(Kraken::Cfg::INVERTED, m.inverted ? 0 : 1) == 0) m.inverted = !m.inverted;
    else message("Write failed");
  } else {
    if (writeCfgI(Kraken::Cfg::NEUTRAL_MODE, m.brake ? 0 : 1) == 0) m.brake = !m.brake;
    else message("Write failed");
  }
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------
void Tuner::formatTarget(char *buf, size_t n) const {
  const MotorCfg &c = _cfg[_slot];
  if (c.mode == SHOOTER) { snprintf(buf, n, "%+.0f rps", _mcfg[_slot].shootRps); return; }
  if (c.mode == SHOT) { snprintf(buf, n, "profile >"); return; }
  if (c.mode == AB) { snprintf(buf, n, _abArrived ? "at %s" : "to %s", _abGoal ? "B" : "A"); return; }
  float v = c.target[c.mode];
  switch (c.mode) {
    case DUTY:     snprintf(buf, n, "%+d %%", (int)lroundf(v * 100.0f)); break;
    case VOLTAGE:  snprintf(buf, n, "%+.1f V", v); break;
    case VELOCITY: snprintf(buf, n, "%+.0f rps", v); break;
    default:       snprintf(buf, n, "%+.2f rot", v); break;
  }
}

// Yellow band: "M1 #0      +1.23r +32.0/s", or a message. Inverted while running.
void Tuner::drawHeader(U8G2 &d) {
  char buf[32], a[12], b[12];
  if (_running) { d.setDrawColor(1); d.drawBox(0, 0, 128, 15); }
  d.setDrawColor(_running ? 0 : 1);
  if (_msg[0] && (int32_t)(_msgUntilMs - millis()) > 0) { d.drawStr(2, 11, _msg); return; }
  _msg[0] = 0;
  if (_page == GUIDE) { guideHeader(d); return; }
  if (_page == AUTO) { autoHeader(d); return; }
  if (_page == ROBOT) { robotHeader(d); return; }
  if (_page == SHOTP) { shotHeader(d); return; }
  if (_page == MOTORS) { motorsHeader(d); return; }
  if (_page == PTS) { pointsHeader(d); return; }
  if (_page == NUM) { numHeader(d); return; }
  if (_page == GEAR) { gearHeader(d); return; }
  if (_page == LEARN) { learnHeader(d); return; }
  if (_page == HOME && _homeBar) { homeBarHeader(d); return; }
  if (_page == HOME || _page == RUNP) {
    const int dv = Can::slotDeviceId(_slot);
    if (_page == HOME) {
      const int it = curItem();
      gfxHeader(d, ITEM_NAMES[it], dv >= 0 ? "" : "none");
    } else {
      const MotorCfg &c = _cfg[_slot];
      buf[0] = 0;
      if (dv >= 0) {
        if (c.mode == POSITION) { fmtNum(a, sizeof(a), Can::slotPosition(_slot)); snprintf(buf, sizeof(buf), "%sr", a); }
        else { fmtNum(a, sizeof(a), Can::slotVelocity(_slot)); snprintf(buf, sizeof(buf), "%s/s", a); }
      } else snprintf(buf, sizeof(buf), "none");
      gfxHeader(d, ITEM_NAMES[c.mode], buf);
    }
    return;
  }
  if ((_page == SHOOT || _page == ABPAGE) && modeHeader(d)) return;
  if (_page == GAINS) { pidHeader(d); return; }
  if (_page == DEVICE) {
    const int s = Can::deviceSlot(_devId);
    Kraken::Elec e;
    if (Can::deviceElec(_devId, e) && e.elecMs)
      snprintf(buf, sizeof(buf), "#%d %s %dC %.1fV", _devId, Kraken::protoName(Can::deviceProto(_devId)), e.tempDev, e.supplyV);
    else
      snprintf(buf, sizeof(buf), "#%d %s", _devId,
               Can::devicePresent(_devId) ? Kraken::protoName(Can::deviceProto(_devId)) : "gone");
    d.drawStr(2, 11, buf);
    if (s >= 0) { snprintf(buf, sizeof(buf), "M%d", s + 1); drawRight(d, 126, 11, buf); }
    else drawRight(d, 126, 11, "no slot");
    return;
  }
  if (_page == SETUP) {
    bool opp = false;
    int lead = Can::followerOf(_slot, &opp);
    const char *hint = _sRow == 0 ? "</> click" : _sRow < 3 ? "</> writes" : _sCol == 0 ? "direction"
                     : _sCol == 1 ? "at neutral" : lead < 0 ? "no follower" : opp ? "opposed" : "same way";
    gfxHeader(d, "Setup", hint);
    return;
  }
  if (_page == BUS) {
    int n = 0;
    uint64_t t = Can::talonsSeen();
    for (int i = 0; i < 64; i++) if (t & (1ULL << i)) n++;
    snprintf(buf, sizeof(buf), "CAN bus: %d Talon%s", n, n == 1 ? "" : "s");
    d.drawStr(2, 11, buf);
    return;
  }
  const int dev = Can::slotDeviceId(_slot);
  const int want = Can::slotAssignedId(_slot);
  if (dev >= 0) {
    snprintf(buf, sizeof(buf), "M%u #%d", _slot + 1, dev);
    d.drawStr(2, 11, buf);
    fmtNum(a, sizeof(a), Can::slotPosition(_slot));
    fmtNum(b, sizeof(b), Can::slotVelocity(_slot));
    snprintf(buf, sizeof(buf), "%sr %s/s", a, b);
    drawRight(d, 126, 11, buf);
  } else if (want >= 0) {
    snprintf(buf, sizeof(buf), "M%u #%d not on bus", _slot + 1, want);
    d.drawStr(2, 11, buf);
  } else {
    // Empty slot: say where the motors are, so "no motor" never looks like a
    // dead bus when the motor is simply on another slot.
    int other = -1, otherDev = -1;
    for (int j = 0; j < 3 && other < 0; j++)
      if (j != _slot && Can::slotDeviceId(j) >= 0) { other = j; otherDev = Can::slotDeviceId(j); }
    const int onBus = __builtin_popcountll(Can::talonsSeen());
    if (other >= 0) snprintf(buf, sizeof(buf), "M%u empty: #%d is M%d", _slot + 1, otherDev, other + 1);
    else if (onBus) snprintf(buf, sizeof(buf), "M%u empty, %d on Bus", _slot + 1, onBus);
    else snprintf(buf, sizeof(buf), "M%u  no motor on CAN", _slot + 1);
    d.drawStr(2, 11, buf);
  }
}

void Tuner::draw(U8G2 &d) {
  d.clearBuffer();
  d.setFontMode(1);
  d.setBitmapMode(1);
  d.setFont(FONTS[s_font]);
  if (_page == QR) { drawQr(d); d.sendBuffer(); return; }
  if (_page == NEWM) { drawNewMotor(d); d.sendBuffer(); return; }
  drawHeader(d);
  // The header draws inverted while running (pen = black) and some of its
  // paths return early: reset, or the body is drawn in black (Points' track
  // line and point A vanished during moves when a message was up).
  d.setDrawColor(1);
  d.setMaxClipWindow();
  switch (_page) {
    case HOME:   drawHome(d); break;
    case GAINS:  drawGains(d); break;
    case BUS:    drawBus(d); break;
    case DEVICE: drawDevice(d); break;
    case SETUP:  drawSetup(d); break;
    case GUIDE:  drawGuide(d); break;
    case SHOOT:  drawShoot(d); break;
    case ABPAGE: drawAB(d); break;
    case PTS:    drawPoints(d); break;
    case NUM:    drawNum(d); break;
    case GEAR:   drawGear(d); break;
    case AUTO:   drawAuto(d); break;
    case ROBOT:  drawRobot(d); break;
    case SHOTP:  drawShot(d); break;
    case RUNP:   drawRun(d); break;
    case MOTORS: drawMotors(d); break;
    case LEARN:  drawLearn(d); break;
  }
  d.setDrawColor(1);
  d.sendBuffer();
}

void Tuner::emptyMsg(char *buf, size_t n) const {
  int other = -1, otherDev = -1;
  for (int j = 0; j < 3 && other < 0; j++)
    if (j != _slot && Can::slotDeviceId(j) >= 0) { other = j; otherDev = Can::slotDeviceId(j); }
  const int onBus = __builtin_popcountll(Can::talonsSeen());
  if (other >= 0) snprintf(buf, n, "M%u empty: #%d is M%d", _slot + 1, otherDev, other + 1);
  else if (onBus) snprintf(buf, n, "M%u empty, %d on bus", _slot + 1, onBus);
  else snprintf(buf, n, "No motor on CAN");
}

// Yellow band: motor badge, title, and a value on the right. Inverted while running.
void Tuner::gfxHeader(U8G2 &d, const char *title, const char *right) {
  const bool inv = _running;
  if (inv) { d.setDrawColor(1); d.drawBox(0, 0, 128, 15); }
  char b[4];
  snprintf(b, sizeof(b), "M%u", _slot + 1);
  d.setDrawColor(inv ? 0 : 1);
  d.drawRBox(0, 0, 19, 15, 3);
  d.setDrawColor(inv ? 1 : 0);
  d.drawStr((19 - d.getStrWidth(b)) / 2, 11, b);
  d.setDrawColor(inv ? 0 : 1);
  d.drawStr(23, 11, title);
  if (right && right[0]) drawRight(d, 127, 11, right);
  d.setDrawColor(1);
}

void Tuner::drawHome(U8G2 &d) {
  if (_homeBar) { drawHomeBar(d); return; }
  _car.n = RING_N;
  _car.map = ORDER;
  _car.mark = ~(uint32_t)_seen & ((1UL << ITEM_COUNT) - 1) & ~(1UL << IT_CAN) & ~(1UL << IT_PID);
  _car.tick(millis());
  TunerGfx::bodyClip(d);
  _car.draw(d);
  // Under the ring: the real term robot code uses ("velocity"), else the dots.
  // Until the motor bar has been opened once, how to get to it.
  const char *term = ITEM_TERM[curItem()];
  if (!(_seen & (1u << SEEN_BAR)) && !_car.animating()) {
    d.setFont(silom_8px);
    const char *h = "^ = pick the motor";
    d.drawStr((128 - d.getStrWidth(h)) / 2, 63, h);
    d.setFont(FONTS[s_font]);
  } else if (term[0] && !_car.animating()) {
    d.setFont(silom_8px);
    char b[20];
    snprintf(b, sizeof(b), "= %s", term);
    d.drawStr((128 - d.getStrWidth(b)) / 2, 63, b);
    d.setFont(FONTS[s_font]);
  } else TunerGfx::drawDots(d, RING_N, _car.sel);
  d.setMaxClipWindow();
}

void Tuner::drawRun(U8G2 &d) {
  const MotorCfg &c = _cfg[_slot];
  const MotorSetup &m = _setup[_slot];
  const int dev = Can::slotDeviceId(_slot);
  TunerGfx::bodyClip(d);
  TunerGfx::drawIcon(d, c.mode, 16, 30, 11);
  // Run arrow under the icon: outline idle, filled while running.
  if (_running) d.drawTriangle(10, 50, 22, 50, 16, 43);
  else { d.drawLine(10, 50, 22, 50); d.drawLine(10, 50, 16, 43); d.drawLine(22, 50, 16, 43); }

  // Target: big number, small unit.
  char num[16];
  const float v = c.target[c.mode];
  static const char *const UNIT[BASIC_MODES] = {"%", "V", "rps", "rot"};
  // As many decimals as the value has (typed values can be exact), trimmed.
  auto trimmed = [&](float x, int maxDec) {
    snprintf(num, sizeof(num), "%+.*f", maxDec, x);
    char *e = num + strlen(num) - 1;
    if (strchr(num, '.')) { while (*e == '0') *e-- = 0; if (*e == '.') *e = 0; }
  };
  switch (c.mode) {
    case DUTY:     trimmed(v * 100.0f, 1); break;
    case VOLTAGE:  trimmed(v, 2); break;
    case VELOCITY: trimmed(v, 2); break;
    default:       trimmed(v, fabsf(v) < 100 ? 3 : 1); break;
  }
  d.setFont(u8g2_font_logisoso18_tn);
  const int w = d.getStrWidth(num);
  d.drawStr(103 - w, 44, num);
  d.setFont(FONTS[s_font]);
  d.drawStr(106, 44, UNIT[c.mode]);
  if (m.dev >= 0 && m.limitV < 11.9f) {
    char b[12]; snprintf(b, sizeof(b), "max %gV", m.limitV);
    drawRight(d, 126, 25, b);
  }
  if (_running) {
    const float a = statorNow();
    char r[12];
    if (a >= 0) snprintf(r, sizeof(r), "RUN %.0fA", a); else snprintf(r, sizeof(r), "RUN");
    d.drawStr(40, 25, r);
  }
  else d.drawStr(40, 25, "click=type");

  // Live bar: speed (Duty / Voltage / Velocity) or position, 0 in the middle.
  const bool pos = c.mode == POSITION;
  const float live = dev < 0 ? 0.0f : pos ? Can::slotPosition(_slot) : Can::slotVelocity(_slot);
  float range = pos ? fmaxf(1.0f, fmaxf(fabsf(v), fabsf(live)) * 1.25f)
                    : c.mode == VELOCITY ? fmaxf(10.0f, fabsf(v) * 1.3f) : 100.0f;
  // Steady speed / Position: a "v PID" chip at the bottom right (down opens it).
  const bool pidChip = closedLoop();
  if (pidChip) {
    d.drawRFrame(99, 50, 29, 14, 3);
    d.drawTriangle(102, 54, 108, 54, 105, 58);
    d.drawStr(110, 60, "PID");
  }
  const int x0 = 2, x1 = pidChip ? 95 : 125, xm = (x0 + x1) / 2, y0 = 53;
  d.drawFrame(x0, y0, x1 - x0 + 1, 9);
  d.drawVLine(xm, y0 - 2, 2);
  int xl = xm + (int)lroundf(live / range * (x1 - x0 - 4) / 2);
  if (xl < x0 + 2) xl = x0 + 2;
  if (xl > x1 - 2) xl = x1 - 2;
  if (xl >= xm) d.drawBox(xm, y0 + 2, xl - xm + 1, 5); else d.drawBox(xl, y0 + 2, xm - xl + 1, 5);
  if (c.mode == VELOCITY || pos) {
    int xt = xm + (int)lroundf(v / range * (x1 - x0 - 4) / 2);
    d.drawTriangle(xt - 3, y0 - 3, xt + 3, y0 - 3, xt, y0);
  }
  d.setMaxClipWindow();
}

// PID: the values this screen uses, two columns (feedback | feedforward),
// the profile last (Go to a spot). Chosen cell framed; adjusting = filled.
void Tuner::drawGains(U8G2 &d) {
  char b[12];
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 2; c++) {
      const uint8_t k = pidCellAt(r, c);
      if (k == PC_NONE) continue;
      const int x0 = c * 64, top = LIST_Y + r * ROW_H, y = top + 9;
      const bool sel = r == _pidR && c == _pidC;
      if (sel && _pidAdj) { d.setDrawColor(1); d.drawRBox(x0, top, 64, ROW_H, 2); d.setDrawColor(0); }
      else if (sel) d.drawRFrame(x0, top, 64, ROW_H, 2);
      d.drawStr(x0 + 3, y, PID_NAME[k]);
      float *v = pidVal(k);
      pidFmt(b, sizeof(b), v ? *v : 0);
      drawRight(d, x0 + 61, y, b);
      d.setDrawColor(1);
    }
  }
  if (_pidCtx != PIDC_PTS) {   // which slot robot code puts these in
    d.drawStr(3, LIST_Y + 3 * ROW_H + 9, _pidCtx == PIDC_VEL ? "Slot 0 (velocity)" : "Slot 1 (position)");
  }
  const int rows = _pidCtx == PIDC_PTS ? 4 : 2;   // a dotted line between the columns
  for (int y = LIST_Y + 1; y < LIST_Y + rows * ROW_H - 1; y += 2) d.drawPixel(63, y);
}

void Tuner::drawBus(U8G2 &d) {
  int8_t ids[16];
  const int n = busList(ids, 16);
  if (n == 0) {
    textRow(d, 0, "No Talon FX heard.");
    textRow(d, 1, "Check CAN wiring/power");
    valueRow(d, 3, "Robot CAN check", ">", true, false);
    return;
  }
  if (_bRow > n) _bRow = (uint8_t)n;
  if (_bRow < _bTop) _bTop = _bRow;
  if (_bRow >= _bTop + ROWS) _bTop = _bRow - ROWS + 1;
  char buf[24];
  for (int v = 0; v < ROWS && _bTop + v <= n; v++) {
    const int i = _bTop + v;
    if (i == n) { valueRow(d, v, "Robot CAN check", ">", i == _bRow, false); break; }
    const int dev = ids[i];
    const bool sel = (i == _bRow);
    const int y = cell(d, v, 0, 128, sel);
    const bool here = Can::devicePresent(dev);
    snprintf(buf, sizeof(buf), "#%d %s", dev, here ? Kraken::protoName(Can::deviceProto(dev)) : "gone");
    d.drawStr(2, y, buf);
    int s = Can::deviceSlot(dev);
    if (s < 0) snprintf(buf, sizeof(buf), "no slot");
    else       snprintf(buf, sizeof(buf), "M%d", s + 1);
    if (sel) { char b2[24]; snprintf(b2, sizeof(b2), "< %s >", buf); drawRight(d, TEXT_R, y, b2); }
    else drawRight(d, TEXT_R, y, buf);
  }
}

void Tuner::drawDevice(U8G2 &d) {
  static const char *const TOP[] = {"Blink", "Tune", "Move"};
  char buf[20];
  cells(d, 0, TOP, 3, _dCol, _dRow == 0);
  snprintf(buf, sizeof(buf), "%d", _newId);
  valueRow(d, 1, _newId == _devId ? "CAN ID" : "CAN ID (click=set)", buf, _dRow == 1, true);
  valueRow(d, 2, _resetArmMs ? "Click again: RESET" : "Factory reset", "", _dRow == 2, false);
  valueRow(d, 3, "Bring-up guide", ">", _dRow == 3, false);
}

void Tuner::drawSetup(U8G2 &d) {
  const MotorSetup &m = _setup[_slot];
  const bool known = m.dev >= 0;
  char buf[20];
  static const char *const TOP[] = {"Bring-up", "Auto-tune"};
  cells(d, 0, TOP, 2, _sTop, _sRow == 0);
  if (known) fmtLimit(buf, sizeof(buf), m.limitV); else snprintf(buf, sizeof(buf), "?");
  valueRow(d, 1, "Limit", buf, _sRow == 1, known);
  if (known) snprintf(buf, sizeof(buf), "%g : 1", m.ratio); else snprintf(buf, sizeof(buf), "?");
  valueRow(d, 2, "Gear ratio", buf, _sRow == 2, known);
  bool opp = false;
  int lead = Can::followerOf(_slot, &opp);
  char fol[12];
  if (lead < 0) snprintf(fol, sizeof(fol), "Solo");
  else snprintf(fol, sizeof(fol), "%sM%d", opp ? "-" : "=", lead + 1);
  const char *labels[3] = {!known ? "Inv ?" : m.inverted ? "Inv" : "Fwd",
                           !known ? "?" : m.brake ? "Brake" : "Coast", fol};
  cells(d, 3, labels, 3, _sCol, _sRow == 3);
}

#endif // MOTOR_BUS_CAN
