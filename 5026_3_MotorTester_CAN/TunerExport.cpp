#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Laptop export (12-09): every tuned record carries a change stamp, and the
// export page (PantTester-export.html, Web Serial) reads them over USB:
//   !time <unix>   sets the clock (the PantTester has none); stamps made this
//                  power-up without a time get theirs back-filled.
//   !export        one line per record, "#X {json}", then "#X {"k":"end"}".
// Records per motor slot: setup (limit, ratio, invert, brake), vel (PID slot
// 0), pos (PID slot 1), mm (Motion Magic + points), shooter. A record is
// stamped when its contents change (checked once a second, by hash), so no
// page has to remember to do it. seq orders them even without a clock.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include <Preferences.h>
#include <sys/time.h>
#include <time.h>

namespace {
  const char *const KIND[Tuner::K_COUNT] = {"setup", "vel", "pos", "mm", "shooter"};

  uint32_t fnv(const void *p, size_t n, uint32_t h = 2166136261u) {
    const uint8_t *b = (const uint8_t *)p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h ? h : 1;   // 0 = never hashed
  }

  // printf to the USB console as one "#X ..." line.
  void xline(const char *fmt, ...) {
    char buf[640];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + 3, sizeof(buf) - 5, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(buf) - 5) n = sizeof(buf) - 5;
    buf[0] = '#'; buf[1] = 'X'; buf[2] = ' ';
    buf[n + 3] = '\r';
    Serial.write((const uint8_t *)buf, n + 4);
  }
}

uint32_t Tuner::stampHash(int m, int k) {
  switch (k) {
    case K_SETUP: {
      const SetupSnap &s = _snap[m];
      float v[4] = {s.limitV, s.ratio, (float)s.inv, (float)s.brake};
      uint32_t h = fnv(&_gear[m], sizeof(GearCfg), fnv(v, sizeof(v)));
      float x[4] = {(float)s.fb, (float)s.fbId, s.s2m, s.stator};
      return fnv(x, sizeof(x), h);
    }
    case K_VEL: return fnv(_cfg[m].gains[0], sizeof(_cfg[m].gains[0]));
    case K_POS: return fnv(_cfg[m].gains[1], sizeof(_cfg[m].gains[1]));
    case K_MM: {
      const PointCfg &q = _pts[m];
      uint32_t h = fnv(&q.n, 4);   // n, mech, tuned, pad
      h = fnv(q.pt, sizeof(float) * q.n, h);
      float v[9] = {q.level, q.kG, q.kA, q.cruise, q.accel, q.jerk, (float)q.ref, q.home, q.ccRatio + 1000.0f * q.ccId};
      return fnv(v, (q.ref ? 9 : 6) * sizeof(float), h);   // old records keep their hash
    }
    case K_SHOOT: {
      const ModeCfg &x = _mcfg[m];
      float v[4] = {x.shootRps, (float)x.feedSlot, x.feedDuty, x.spinUpS};
      return fnv(v, (x.spinUpS > 0 ? 4 : 3) * sizeof(float));   // old records keep their hash
    }
  }
  return 1;
}

// Once a second (not mid-run): stamp what changed.
void Tuner::stampCheck() {
  const uint32_t now = millis();
  if (_running || now - _stampChkMs < 1000) return;
  _stampChkMs = now;
  // Setup comes from the motor: keep the last one read for each slot.
  for (int m = 0; m < (int)MOTOR_COUNT; m++) {
    const MotorSetup &s = _setup[m];
    if (s.dev < 0 || s.dev != Can::slotAssignedId(m)) continue;
    SetupSnap &n = _snap[m];
    n.dev = s.dev; n.limitV = s.limitV; n.ratio = s.ratio; n.inv = s.inverted; n.brake = s.brake;
    n.fb = (int8_t)s.fbSrc; n.fbId = s.fbId; n.s2m = s.s2m; n.stator = s.stator;
  }
  bool any = false;
  for (int m = 0; m < (int)MOTOR_COUNT; m++)
    for (int k = 0; k < K_COUNT; k++) {
      Stamp &st = _stamp[m][k];
      if (k == K_SETUP && _snap[m].dev < 0) continue;   // not read from a motor yet
      const uint32_t h = stampHash(m, k);
      if (h == st.hash) continue;
      const bool first = st.hash == 0;   // first time seen (new firmware, first setup read): not a change
      st.hash = h;
      any = true;
      if (first) continue;
      st.seq = ++_exportSeq;
      st.boot = _boot;
      st.ms = now;
      st.unix = exportNow();
    }
  _stampLive = true;
  if (any) markDirty();
}

void Tuner::loadStamps(Preferences &p) {
  if (p.getBytesLength("stamps") == sizeof(_stamp)) { p.getBytes("stamps", _stamp, sizeof(_stamp)); _stampLive = true; }
  if (p.getBytesLength("snap") == sizeof(_snap)) p.getBytes("snap", _snap, sizeof(_snap));
  else {                                 // v1: dev, inv, brake, pad, limitV, ratio
    struct V1 { int8_t dev, inv, brake, pad; float limitV, ratio; } o[MOTOR_COUNT];
    if (p.getBytesLength("snap") == sizeof(o) && p.getBytes("snap", o, sizeof(o)))
      for (int m = 0; m < (int)MOTOR_COUNT; m++) {
        _snap[m].dev = o[m].dev; _snap[m].inv = o[m].inv; _snap[m].brake = o[m].brake;
        _snap[m].limitV = o[m].limitV; _snap[m].ratio = o[m].ratio; _snap[m].s2m = o[m].ratio;
      }
  }
  _boot = p.getUInt("boot", 0) + 1;
}

void Tuner::saveStamps(Preferences &p) {
  p.putBytes("stamps", _stamp, sizeof(_stamp));
  p.putBytes("snap", _snap, sizeof(_snap));
}

void Tuner::countBoot() {
  Preferences p;
  if (!p.begin("tuner", false)) return;
  p.putUInt("boot", _boot);
  p.end();
}

void Tuner::setClock(uint32_t unix) {
  if (unix < 1700000000u) return;
  timeval tv = {(time_t)unix, 0};
  settimeofday(&tv, nullptr);
  const uint32_t now = millis();
  for (int m = 0; m < (int)MOTOR_COUNT; m++)
    for (int k = 0; k < K_COUNT; k++) {
      Stamp &st = _stamp[m][k];
      if (st.seq && !st.unix && st.boot == _boot) { st.unix = unix - (now - st.ms) / 1000; markDirty(); }
    }
  save();
}

void Tuner::exportAll() {
  stampCheck();
  xline("{\"k\":\"now\",\"boot\":%lu,\"ms\":%lu,\"unix\":%lu,\"seq\":%lu,\"fw\":\"%s %s\"}",
        (unsigned long)_boot, (unsigned long)millis(), (unsigned long)exportNow(), (unsigned long)_exportSeq,
        __DATE__, __TIME__);
  for (int m = 0; m < (int)MOTOR_COUNT; m++) {
    const int id = Can::slotAssignedId(m);
    for (int k = 0; k < K_COUNT; k++) {
      const Stamp &st = _stamp[m][k];
      char v[440];
      switch (k) {
        case K_SETUP: {
          const SetupSnap &s = _snap[m];
          if (s.dev < 0) continue;      // never read from a motor
          const GearCfg &g = _gear[m];
          char st[96]; int o = 0; st[0] = 0;
          for (int i = 0; i < g.n; i++) o += snprintf(st + o, sizeof(st) - o, "%s[%g,%g]", i ? "," : "", g.in[i], g.out[i]);
          char ex[64];
          snprintf(ex, sizeof(ex), ",\"fb\":%d,\"fbId\":%d,\"s2m\":%g,\"stator\":%g", s.fb, s.fbId, s.s2m, s.stator);
          snprintf(v, sizeof(v), "{\"dev\":%d,\"limitV\":%g,\"ratio\":%g,\"inverted\":%d,\"brake\":%d,\"stages\":[%s]%s}",
                   s.dev, s.limitV, s.ratio, s.inv, s.brake, st, ex);
          break;
        }
        case K_VEL:
        case K_POS: {
          const float *g = _cfg[m].gains[k == K_VEL ? 0 : 1];
          snprintf(v, sizeof(v), "{\"kP\":%g,\"kI\":%g,\"kD\":%g,\"kS\":%g,\"kV\":%g}", g[0], g[1], g[2], g[3], g[4]);
          break;
        }
        case K_MM: {
          const PointCfg &q = _pts[m];
          static const char *const MECH[3] = {"spins", "elevator", "arm"};
          char pts[80]; int o = 0;
          for (int i = 0; i < q.n; i++) o += snprintf(pts + o, sizeof(pts) - o, "%s%.4f", i ? "," : "", q.pt[i]);
          float lo = q.pt[0], hi = q.pt[0];
          for (int i = 1; i < q.n; i++) { lo = fminf(lo, q.pt[i]); hi = fmaxf(hi, q.pt[i]); }
          float sm = fmaxf(0.05f * (hi - lo), 0.02f);         // as ptSoftLimits
          const LimCfg &L = _lim[m];
          if (L.ends) { lo = L.lo; hi = L.hi; sm = 0; }         // the taught ends win
          // The speed it was tested at (Limits page %), not a faster one it never ran.
          const float sk = L.speed >= 10 && L.speed <= 100 ? L.speed / 100.0f : 1.0f;
          static const char *const REF[3] = {"none", "stop", "cancoder"};
          snprintf(v, sizeof(v), "{\"tuned\":%d,\"mech\":\"%s\",\"points\":[%s],\"level\":%.4f,\"kG\":%g,\"kA\":%g,"
                   "\"cruise\":%g,\"accel\":%g,\"jerk\":%g,\"ref\":\"%s\",\"home\":%.4f,\"ccId\":%d,\"ccRatio\":%g,"
                   "\"soft\":[%.4f,%.4f]}",
                   q.tuned, MECH[q.mech > 2 ? 0 : q.mech], pts, q.level, q.kG, q.kA, q.cruise * sk, q.accel * sk, q.jerk,
                   REF[q.ref > 2 || q.mech == 0 ? 0 : q.ref], q.home, q.ccId, q.ccRatio, lo - sm, hi + sm);
          break;
        }
        case K_SHOOT: {
          const ModeCfg &x = _mcfg[m];
          snprintf(v, sizeof(v), "{\"rps\":%g,\"feedSlot\":%d,\"feedDuty\":%g,\"spinUp\":%g}", x.shootRps, x.feedSlot, x.feedDuty, x.spinUpS);
          break;
        }
      }
      xline("{\"k\":\"%s\",\"m\":%d,\"id\":%d,\"mode\":%d,\"seq\":%lu,\"boot\":%lu,\"ms\":%lu,\"unix\":%lu,\"v\":%s}",
            KIND[k], m + 1, id, _cfg[m].mode, (unsigned long)st.seq, (unsigned long)st.boot, (unsigned long)st.ms,
            (unsigned long)st.unix, v);
    }
  }
  xline("{\"k\":\"end\"}");
}

// Console commands for the laptop page (from CanConsole's text hook).
bool Tuner::consoleCmd(int argc, char **argv) {
  if (!strcmp(argv[0], "export")) { exportAll(); message("Sent to laptop", 2500); return true; }
  if (!strcmp(argv[0], "time") && argc >= 2) { setClock((uint32_t)strtoul(argv[1], nullptr, 10)); return true; }
  if (!strcmp(argv[0], "sgapply")) {   // dev: same as clicking the suggestion chip on Points
    const uint8_t at = _mvPt < _pts[_slot].n ? _mvPt : 0;
    mvApply(); _ptSel = _pts[_slot].n == 2 ? (uint8_t)(1 - at) : at; return true;
  }
  if (!strcmp(argv[0], "gain") && argc >= 4) {   // gain SET IDX VALUE (this slot; 0 kP 1 kI 2 kD 3 kS 4 kV)
    const int set = atoi(argv[1]), i = atoi(argv[2]);
    if (set < 0 || set > 1 || i < 0 || i >= GAIN_COUNT) return false;
    _cfg[_slot].gains[set][i] = strtof(argv[3], nullptr);
    _gainsDev[_slot][set] = -1; _ptCfgDev = -1; markDirty(); return true;
  }
  if (!strcmp(argv[0], "pt") && argc >= 3) {   // dev: pt I POS (this slot's point I, mech turns)
    PointCfg &q = _pts[_slot];
    const int i = atoi(argv[1]);
    if (i < 0 || i >= 4 || i > q.n) return false;
    q.pt[i] = strtof(argv[2], nullptr); if (i == q.n) q.n++; markDirty(); ptSortPoints(); return true;
  }
  if (!strcmp(argv[0], "vlim") && argc >= 2) {  // dev: vlim V = Set > Power volts (re-sizes the profile)
    loadSetup(false);
    const float oldV = _setup[_slot].limitV;
    if (writeLimit(strtof(argv[1], nullptr)) != 0) return false;
    _ptCfgDev = -1; ptResizeProfile(oldV);
    Serial.printf("#prof %g V: cruise %g accel %g jerk %g (now %g)\n", _setup[_slot].limitV, _pts[_slot].cruise, _pts[_slot].accel, _pts[_slot].jerk, ptCruise());
    return true;
  }
  if (!strcmp(argv[0], "prof") && argc >= 4) {  // dev: prof CRUISE ACCEL JERK
    PointCfg &q = _pts[_slot];
    q.cruise = strtof(argv[1], nullptr); q.accel = strtof(argv[2], nullptr); q.jerk = strtof(argv[3], nullptr);
    _ptCfgDev = -1; markDirty(); return true;
  }
  if (!strcmp(argv[0], "ends") && argc >= 2) {  // dev: ends 0 | ends LO HI
    LimCfg &L = _lim[_slot];
    if (argc >= 3) { L.lo = fminf(strtof(argv[1], nullptr), strtof(argv[2], nullptr)); L.hi = fmaxf(strtof(argv[1], nullptr), strtof(argv[2], nullptr)); L.ends = 1; }
    else L.ends = 0;
    markDirty(); return true;
  }
  if (!strcmp(argv[0], "seen") && argc >= 2) {   // seen MASK: which tools count as opened (0 = all new)
    _seen = (uint16_t)strtoul(argv[1], nullptr, 0); markDirty(); return true;
  }
  return false;
}

#endif // MOTOR_BUS_CAN
