// Go to a spot: score each move, keep a log of the gains tried, and suggest
// the next change (one click applies it).
//
// Every finished move gets a score from what it did: how far off it ended,
// how far past the goal it went, whether it swung back and forth, whether it
// stalled short and needed the end push, and how long it took against the
// profile. The log keys tries by the gains that ran (kP, kD, kS), so edits
// made by hand count as tries too. A suggestion reads the log:
//   - a try scored clearly worse than the best one: suggest going back;
//   - otherwise pick the gain and direction from the symptom, and step it,
//     halfway (geometric) between the nearest tries on either side when the
//     log has one too low and one too high for this symptom.
#include "DebugConfig.h"
#if MOTOR_BUS_CAN
#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include <math.h>

namespace {
  float sgnf(float x) { return x > 0 ? 1.0f : x < 0 ? -1.0f : 0.0f; }
  float tProfile(float dist, float vc, float a) {
    dist = fabsf(dist);
    if (vc <= 0 || a <= 0) return 1.0f;
    return dist > vc * vc / a ? dist / vc + vc / a : 2.0f * sqrtf(dist / a);
  }
  // Round to 2 significant figures so suggestions read cleanly.
  float r2(float v) {
    if (v <= 0) return v;
    const float e = powf(10.0f, floorf(log10f(v)) - 1);
    return roundf(v / e) * e;
  }
  bool same(float a, float b) { return fabsf(a - b) <= 1e-4f * fmaxf(fabsf(a), fabsf(b)) + 1e-7f; }
  const char *const SYM[] = {"on", "short", "over", "swings", "slow", "coasts"};
}

// Acceleration the motor can really do from a stop within the volt limit
// (70 %): a profile that asks for more can't be followed, and the motor
// overshoots when it can't brake in time.
float Tuner::ptAccel() const {
  const PointCfg &q = _pts[_slot];
  const float *g = _cfg[_slot].gains[1];
  float a = q.accel * _ptScale * ptSpeedK();   // Limits page: speed % slows both
  if (q.kA > 1e-6f && _setup[_slot].dev >= 0) {
    const float room = _setup[_slot].limitV - g[3] - fabsf(q.kG);
    if (room > 0) a = fminf(a, 0.7f * room / q.kA);
  }
  return fmaxf(a, 0.25f / rotR());
}

// The one dial: Soft / Medium / Stiff. kP must beat friction within a stop
// tolerance (kS / tolerance), and be at least the model's kA w^2 for that
// response speed; kD is the model's damping (2 kA w - kV), at least a small
// share of kP (the motor starts late and trails the profile; some damping
// stops the coast past the goal). A starting point: the suggestions refine it.
void Tuner::ptFeelGains(uint8_t feel, float &kp, float &kd) const {
  static const float TOL[3] = {0.02f, 0.04f, 0.01f};   // of the points' span
  static const float W[3]   = {15.0f, 8.0f, 30.0f};    // rad/s
  static const float KD[3]  = {0.03f, 0.05f, 0.02f};   // kD / kP floor
  if (feel > 2) feel = 0;
  const AutoRun &r = _arun[_slot];
  float lo, hi; ptRange(lo, hi);
  const float span = fmaxf(hi - lo, 0.05f / rotR());
  kp = fmaxf(r.kA * W[feel] * W[feel], fmaxf(r.kS, 0.02f) / (TOL[feel] * span));
  kd = fmaxf(2.0f * r.kA * W[feel] - r.kV, KD[feel] * kp);
  auto r2 = [](float v) { if (v <= 0) return v; float e = powf(10.0f, floorf(log10f(v)) - 1); return roundf(v / e) * e; };
  kp = r2(kp); kd = r2(kd);
}

// Called every drive tick while a Points move runs.
void Tuner::mvTrack(float pos) {
  const float dir = sgnf(_ptGoal - _ptFrom);
  const float past = (pos - _ptGoal) * dir;          // > 0 beyond the goal
  _mvOver = fmaxf(_mvOver, past);
  const float band = ptHoldBand();
  const int s = past > band ? 1 : past < -band ? -1 : 0;
  if (_mvOver > band && s && _mvSign && s != _mvSign) _mvCross++;
  if (s) _mvSign = (int8_t)s;
  if (_qSet != _ptGoal) _mvLag = fmaxf(_mvLag, (_qSet - pos) * dir);   // while the profile still runs
}

void Tuner::mvReset() { _mvOver = 0; _mvCross = 0; _mvSign = 0; _mvLag = 0; }

// The move has settled: score it, log it, and work out the next suggestion.
void Tuner::mvScore(float pos, float settleS) {
  const float dist = _ptGoal - _ptFrom, dir = sgnf(dist);
  const float band = ptHoldBand();
  if (fabsf(dist) < 2.0f * band) return;            // already there: nothing to score
  const float tol = fmaxf(band, 0.01f * fabsf(dist));
  const float endErr = (pos - _ptGoal) * dir;        // + over, - short
  const float T = tProfile(dist, ptCruise(), ptAccel());
  const float late = fmaxf(0.0f, settleS - T - fmaxf(0.25f, 0.25f * T));
  uint8_t sym = MV_ON;
  if (_mvCross >= 2) sym = MV_SWING;
  else if (_mvOver > fmaxf(2.0f * band, 0.02f * fabsf(dist)))
    // Coasted past with kP too weak to stop it: at the farthest point kP
    // pulled back with less than ~1.5x friction (kP x over < 1.5 kS), or it
    // trailed the profile well behind first. kP up, not down (bench, 3 V:
    // overshoot fell as kP rose, 0.36 r at kP 0.33 to 0.11 r at 1.7, and the
    // old rule lowered kP 0.69 -> 0.21). Pulled back hard and still went
    // past: too much push for the damping (over).
    sym = (_cfg[_slot].gains[1][0] * _mvOver < 1.5f * fmaxf(_cfg[_slot].gains[1][3], 0.02f) ||
           _mvLag > fmaxf(1.5f * _mvOver, 3.0f * band)) ? MV_LAG : MV_OVER;
  else if (_ptStall > band || -endErr > 2.0f * band) sym = MV_SHORT;
  else if (late > 0) sym = MV_SLOW;
  const float cost = (fabsf(endErr) + _mvOver + fmaxf(_ptStall, 0.0f)) / tol + 2.0f * _mvCross + 2.0f * late / fmaxf(T, 0.2f);

  // Header line: how it ended and how long it took.
  const char c = 'A' + _ptSel;
  if (sym == MV_ON) snprintf(_mvLine, sizeof(_mvLine), "On %c  %.1fs", c, settleS);
  else if (sym == MV_OVER) snprintf(_mvLine, sizeof(_mvLine), "%c %.2fr over", c, _mvOver);
  else if (sym == MV_LAG) snprintf(_mvLine, sizeof(_mvLine), "%c coasts %.2fr", c, _mvOver);
  else if (sym == MV_SWING) snprintf(_mvLine, sizeof(_mvLine), "%c swings %d", c, _mvCross);
  else if (sym == MV_SHORT) snprintf(_mvLine, sizeof(_mvLine), "%c %.2fr short", c, fmaxf(_ptStall, -endErr));
  else snprintf(_mvLine, sizeof(_mvLine), "%c slow %.1fs", c, settleS);
  _mvLineMs = millis();

  // Log it under the gains that ran.
  const float *g = _cfg[_slot].gains[1];
  if (_tySlot != _slot) { _tyN = 0; _tySlot = _slot; }
  int k = -1;
  for (int i = 0; i < _tyN; i++)
    if (same(_ty[i].kp, g[0]) && same(_ty[i].kd, g[2]) && same(_ty[i].ks, g[3])) { k = i; break; }
  if (k < 0) {
    if (_tyN == TRY_MAX) { for (int i = 1; i < TRY_MAX; i++) _ty[i - 1] = _ty[i]; _tyN--; }
    k = _tyN++;
    _ty[k] = Try{g[0], g[2], g[3], 0, 0, MV_ON, {0, 0}, {0, 0}, {MV_ON, MV_ON}};
  }
  // Each direction is scored on its own (gravity, friction and the profile
  // can differ up and down); the try counts as its worse direction.
  Try &t = _ty[k];
  const int di = dist > 0 ? 1 : 0;
  _mvDi = (uint8_t)di;
  t.dc[di] = (t.dc[di] * t.dn[di] + cost) / (t.dn[di] + 1);
  if (t.dn[di] < 250) t.dn[di]++;
  t.ds[di] = sym;
  const int w = !t.dn[0] ? 1 : !t.dn[1] ? 0 : t.dc[1] > t.dc[0] ? 1 : 0;
  t.cost = t.dc[w]; t.sym = t.ds[w];
  if (t.n < 250) t.n++;
  _tyCur = (int8_t)k;
  Serial.printf("#mv %s kP %.3g kD %.3g kS %.3g cost %.2f (mean %.2f n %d) lag %.4f over %.4f end %+.4f stall %.4f t %.2f/%.2f\n",
                SYM[sym], g[0], g[2], g[3], cost, t.cost, t.n, _mvLag, _mvOver, endErr, _ptStall, settleS, T);
  mvSuggest();
  _mvScoredT0 = _ptT0;
  Serial.printf("#sg %s\n", _sgKnob ? _sgText : "none");
  if (!_sgAuto) return;
  // Auto: next point, then this move's suggestion. Two clean moves in a row
  // (both directions with two points) = done.
  if (_ptSel < _pts[_slot].n) _ptSel = (uint8_t)((_ptSel + 1) % _pts[_slot].n);   // next point
  if (_ptWiz) snprintf(_pwLast, sizeof(_pwLast), "%s", sym == MV_ON ? "clean" : _sgKnob ? _sgText : "no change");
  if (sym == MV_ON) {
    if (++_sgAutoOk >= 2) { _sgAuto = false; if (!_ptWiz) message("Tuned! Auto off", 3000); Serial.println("#auto done"); return; }
  } else _sgAutoOk = 0;
  if (_sgKnob == SG_NONE) return;
  if (++_sgAutoN > AUTO_MAX) {                         // not settling: keep the best try
    int b = 0; for (int i = 1; i < _tyN; i++) if (_ty[i].cost < _ty[b].cost) b = i;
    _sgKnob = SG_BEST; _sgKp = _ty[b].kp; _sgKd = _ty[b].kd; _sgKs = _ty[b].ks;
    mvApply(); _sgAuto = false; message("Auto off: kept best", 3000); Serial.println("#auto max");
    return;
  }
  char m[22]; snprintf(m, sizeof(m), "%s", _sgText);
  mvApply();
  message(m, 2500);
  Serial.printf("#auto %s\n", m);
}

void Tuner::mvAuto(bool on) {
  _sgAuto = on; _sgAutoOk = 0; _sgAutoN = 0;
  if (on && _sgKnob != SG_NONE) { char m[22]; snprintf(m, sizeof(m), "%s", _sgText); mvApply(); message(m, 2500); }
  else message(on ? "Auto: keep moving" : "Auto off", 2000);
}

// Work out the next change from the log.
// kD ceiling, as a fraction of kP (Ian's tuned bench motor: 0.034 / 4.2 = 0.008).
static constexpr float KD_PER_KP = 0.05f;

void Tuner::mvSuggest() {
  _sgKnob = SG_NONE;
  if (_tyCur < 0 || _tyCur >= _tyN) return;
  const Try &c = _ty[_tyCur];
  const float *g = _cfg[_slot].gains[1];
  if (c.sym == MV_ON) return;                        // landing clean: nothing to change
  // Back to the best try, judged in the direction just moved (the two can
  // differ a lot), and only when the change turned the problem into another
  // one (short -> over), or the best landed clean both ways (one lucky clean
  // move does not count): still short after a kP step = keep stepping.
  const int di = _mvDi;
  int b = _tyCur;
  for (int i = 0; i < _tyN; i++) if (_ty[i].dn[di] && _ty[i].dc[di] < _ty[b].dc[di]) b = i;
  if (b != _tyCur && c.dn[di] && c.dc[di] > 1.3f * _ty[b].dc[di] + 0.5f &&
      ((_ty[b].ds[di] == MV_ON && _ty[b].sym == MV_ON) || (_ty[b].ds[di] != MV_ON && _ty[b].ds[di] != c.ds[di]))) {
    _sgKnob = SG_BEST; _sgKp = _ty[b].kp; _sgKd = _ty[b].kd; _sgKs = _ty[b].ks;
    snprintf(_sgText, sizeof(_sgText), "Back: kP%.3g kD%.2g", _sgKp, _sgKd);
    snprintf(_sgChip, sizeof(_sgChip), "Undo");
    return;
  }

  // A step for one gain: between the nearest tries that were too low and too
  // high for it (by their symptom), or 1.5x when nothing brackets it yet.
  auto stepKp = [&](bool up) {
    float lo = 0, hi = 0;
    for (int i = 0; i < _tyN; i++) {
      const Try &t = _ty[i];
      if (!same(t.kd, g[2])) continue;
      const bool low = t.sym == MV_SHORT || t.sym == MV_SLOW || t.sym == MV_LAG, high = t.sym == MV_OVER || t.sym == MV_SWING;
      if (low && t.kp > lo && (up ? t.kp >= g[0] : t.kp < g[0])) lo = t.kp;
      if (high && (up ? t.kp > g[0] : t.kp <= g[0]) && (!hi || t.kp < hi)) hi = t.kp;
    }
    if (up && hi > g[0] * 1.02f) return sqrtf(g[0] * hi);
    if (up) {
      // Stopped short by friction: stall ~ kS / kP (bench sweep: stall x kP
      // stayed ~kS from kP 1 to 3), so aim for half the hold band in one step.
      const float k = c.sym == MV_LAG ? 2.0f : _ptStall > 0 ? _ptStall / (0.5f * ptHoldBand()) : 1.5f;
      return g[0] * fminf(fmaxf(k, 1.5f), 4.0f);
    }
    return lo > 0 && lo < g[0] * 0.98f ? sqrtf(g[0] * lo) : g[0] / 1.5f;
  };
  // kD up already tried from here and it didn't help: go to kP instead.
  // Also when the last kD raise (a try at this kP with less kD) bought
  // nothing, and when kD is at its ceiling: more kD on a light load only
  // turns speed noise into buzz (bench: kD 0.03 -> 0.27 in five raises,
  // motor vibrating, moves never settled).
  bool kdTried = false;
  for (int i = 0; i < _tyN; i++) {
    if (!same(_ty[i].kp, g[0])) continue;
    if (_ty[i].kd > g[2] * 1.01f && _ty[i].cost >= c.cost - 0.2f) kdTried = true;
    if (_ty[i].kd < g[2] * 0.99f && c.cost > 0.85f * _ty[i].cost) kdTried = true;
  }
  if (g[2] * 1.5f > KD_PER_KP * g[0]) kdTried = true;

  _sgKp = g[0]; _sgKd = g[2]; _sgKs = g[3];
  if (c.sym == MV_SHORT || c.sym == MV_SLOW || c.sym == MV_LAG) {
    _sgKnob = SG_KP; _sgKp = r2(stepKp(true));
  } else if (c.sym == MV_OVER && !kdTried) {
    _sgKnob = SG_KD; _sgKd = r2(g[2] > 0 ? g[2] * 1.5f : 0.02f * g[0]);
  } else {                                           // over (kD didn't help) or swinging
    _sgKnob = SG_KP; _sgKp = r2(stepKp(false));
  }
  if (_sgKnob == SG_KP) {
    snprintf(_sgText, sizeof(_sgText), "kP %.3g > %.3g", g[0], _sgKp);
    snprintf(_sgChip, sizeof(_sgChip), "kP%s", _sgKp > g[0] ? "+" : "-");
  } else {
    snprintf(_sgText, sizeof(_sgText), "kD %.2g > %.2g", g[2], _sgKd);
    snprintf(_sgChip, sizeof(_sgChip), "kD+");
  }
}

// Click on the suggestion chip.
void Tuner::mvApply() {
  if (_sgKnob == SG_NONE) return;
  float *g = _cfg[_slot].gains[1];
  g[0] = _sgKp; g[2] = _sgKd; g[3] = _sgKs;
  _gainsDev[_slot][1] = -1; _ptCfgDev = -1;
  markDirty();
  char m[24]; snprintf(m, sizeof(m), "%s: go again", _sgKnob == SG_BEST ? "Back to best" : "Set");
  message(m, 2000);
  _sgKnob = SG_NONE;
  _mvLine[0] = 0;
}

// The log no longer applies (new model, new units): forget it.
void Tuner::mvForget() { _tyN = 0; _tyCur = -1; _sgKnob = SG_NONE; _mvLine[0] = 0; _sgAuto = false; }

#endif // MOTOR_BUS_CAN
