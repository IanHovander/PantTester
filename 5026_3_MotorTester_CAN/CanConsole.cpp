#include "DebugConfig.h"
#if MOTOR_BUS_CAN

#include "CanConsole.h"
#include "CanBus.h"
#include "FrcCan.h"

namespace CanConsole {

namespace {
  void (*s_joyHook)(float, float, bool, uint32_t) = nullptr;
  void (*s_fbHook)() = nullptr;
  void (*s_uiHook)(int, int, int) = nullptr;
  bool (*s_textHook)(int, char **) = nullptr;
  constexpr size_t CMD_LINE_MAX = 96;
  char     s_line[CMD_LINE_MAX];
  size_t   s_len = 0;
  bool     s_overflow = false;

  volatile bool s_open = false;
  volatile bool s_paused = false;
  volatile bool s_timestamps = false;

  const char HEX_DIGITS[] = "0123456789ABCDEF";

  int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
  }

  bool parseHex(const char *s, int n, uint32_t &out) {
    out = 0;
    for (int i = 0; i < n; i++) {
      int v = hexVal(s[i]);
      if (v < 0) return false;
      out = (out << 4) | (uint32_t)v;
    }
    return true;
  }

  // Parse slcan frame text (t/T/r/R...) into a frame. len = text length.
  bool parseFrameText(const char *s, size_t len, Can::Frame &f) {
    if (len < 1) return false;
    char c = s[0];
    bool ext = (c == 'T' || c == 'R');
    bool rtr = (c == 'r' || c == 'R');
    if (c != 't' && c != 'T' && c != 'r' && c != 'R') return false;
    int idLen = ext ? 8 : 3;
    if (len < (size_t)(1 + idLen + 1)) return false;
    uint32_t id, dlc;
    if (!parseHex(s + 1, idLen, id) || !parseHex(s + 1 + idLen, 1, dlc) || dlc > 8) return false;
    if (ext ? id > 0x1FFFFFFF : id > 0x7FF) return false;
    f.id = id; f.ext = ext; f.rtr = rtr; f.len = (uint8_t)dlc;
    if (!rtr) {
      if (len < (size_t)(1 + idLen + 1 + 2 * dlc)) return false;
      for (uint32_t i = 0; i < dlc; i++) {
        uint32_t b;
        if (!parseHex(s + 2 + idLen + 2 * i, 2, b)) return false;
        f.data[i] = (uint8_t)b;
      }
    }
    return true;
  }

  // Called from the CAN task for every received frame.
  void onFrame(const Can::Frame &f, uint32_t tsMicros) {
    if (!s_open || s_paused) return;
    char buf[40];
    int n = 0;
    buf[n++] = f.rtr ? (f.ext ? 'R' : 'r') : (f.ext ? 'T' : 't');
    int idLen = f.ext ? 8 : 3;
    for (int i = idLen - 1; i >= 0; i--) buf[n++] = HEX_DIGITS[(f.id >> (4 * i)) & 0xF];
    buf[n++] = HEX_DIGITS[f.len & 0xF];
    if (!f.rtr) {
      for (int i = 0; i < f.len; i++) {
        buf[n++] = HEX_DIGITS[f.data[i] >> 4];
        buf[n++] = HEX_DIGITS[f.data[i] & 0xF];
      }
    }
    if (s_timestamps) {
      uint32_t ms = (tsMicros / 1000) % 60000;
      for (int i = 3; i >= 0; i--) buf[n++] = HEX_DIGITS[(ms >> (4 * i)) & 0xF];
    }
    buf[n++] = '\r';
    Serial.write((const uint8_t *)buf, n);
  }

  void ok()    { Serial.write('\r'); }
  void fail()  { Serial.write('\a'); }

  void infoLine(const char *fmt, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + 1, sizeof(buf) - 2, fmt, ap);
    va_end(ap);
    buf[0] = '#';
    if (n < 0) return;
    if (n > (int)sizeof(buf) - 3) n = sizeof(buf) - 3;
    buf[n + 1] = '\r';
    Serial.write((const uint8_t *)buf, n + 2);
  }

  const char *modeName(Can::Mode m) {
    switch (m) {
      case Can::Mode::Normal:     return "normal";
      case Can::Mode::ListenOnly: return "listen-only";
      default:                    return "off";
    }
  }
  const char *hbName(Can::HbMode m) {
    switch (m) {
      case Can::HbMode::Off:      return "off";
      case Can::HbMode::Auto:     return "auto(Run button)";
      case Can::HbMode::Host:     return "host(PC deadman)";
      case Can::HbMode::Disabled: return "always-disabled";
    }
    return "?";
  }

  void printInfo() {
    Can::Stats s = Can::stats();
    static const char *states[] = {"stopped", "running", "BUS-OFF", "recovering"};
    infoLine("PantTester CAN console fw %s %s", __DATE__, __TIME__);
    infoLine("bus %s @ %lu bps, state %s, TEC %u REC %u",
             modeName(Can::mode()), (unsigned long)Can::bitrate(),
             s.state < 4 ? states[s.state] : "?", s.txErrCount, s.rxErrCount);
    infoLine("rx %lu tx %lu txFail %lu rxMissed %lu busOff %lu busErr %lu arbLost %lu",
             (unsigned long)s.rxFrames, (unsigned long)s.txFrames, (unsigned long)s.txFail,
             (unsigned long)s.rxMissed, (unsigned long)s.busOffCount,
             (unsigned long)s.busErrors, (unsigned long)s.arbLost);
    infoLine("heartbeat %s variant %u, sending ENABLED=%d, real roboRIO seen=%d",
             hbName(Can::hbMode()), Can::hbVariant(),
             Can::heartbeatEnabledNow() ? 1 : 0, Can::foreignRioSeen() ? 1 : 0);
    uint64_t t = Can::talonsSeen();
    char ids[100]; int n = 0; ids[0] = 0;
    for (int d = 0; d < 64; d++)
      if (t & (1ULL << d)) n += snprintf(ids + n, sizeof(ids) - n, "%d ", d);
    infoLine("Talon FX heard (dev IDs): %s", n ? ids : "none");
    infoLine("UI slots: M1->%d (%s, %.3f rot) M2->%d (%s) M3->%d (%s)",
             Can::slotDeviceId(0), Kraken::protoName(Can::slotProto(0)), Can::slotPosition(0),
             Can::slotDeviceId(1), Kraken::protoName(Can::slotProto(1)),
             Can::slotDeviceId(2), Kraken::protoName(Can::slotProto(2)));
  }

  void openStream(Can::Mode m) {
    bool okMode = (Can::mode() == m) || Can::setMode(m);
    if (!okMode) { fail(); return; }
    s_open = true;
    s_paused = false;
    g_dbgSerialMute = true;
    Serial.setTxTimeoutMs(5);   // a reader is there: a short wait keeps the stream whole
    ok();
  }

  void closeStream() {
    s_open = false;
    if (Can::mode() != Can::Mode::Normal) Can::setMode(Can::Mode::Normal);
    g_dbgSerialMute = false;
    Serial.setTxTimeoutMs(0);   // back to never waiting (see setup)
    ok();
  }

  void handleExtension(char *cmd) {
    // cmd points past '!'
    char *argv[10] = {nullptr};
    int argc = 0;
    for (char *tok = strtok(cmd, " "); tok && argc < 10; tok = strtok(nullptr, " ")) argv[argc++] = tok;
    if (argc == 0) { fail(); return; }
    const char *c = argv[0];

    if (!strcmp(c, "info")) { printInfo(); ok(); return; }
    if (!strcmp(c, "tc")) { char b[200]; Can::testCommandInfo(0, b, sizeof(b)); infoLine("%s", b); ok(); return; }
    if (!strcmp(c, "el") && argc >= 2) {   // !el DEV: current / voltage / temps / faults
      Kraken::Elec e;
      if (!Can::deviceElec(atoi(argv[1]), e)) { fail(); return; }
      infoLine("stator %.2f A supply %.2f A %.3f V torque %.2f A out %.3f duty %.2f V temp %d/%d/%d C faults %08lX sticky %08lX age %lu/%lu ms",
               e.statorA, e.supplyA, e.supplyV, e.torqueA, e.duty, e.motorV, e.tempDev, e.tempProc, e.tempAnc,
               (unsigned long)e.faults, (unsigned long)e.sticky,
               (unsigned long)(e.elecMs ? millis() - e.elecMs : 0), (unsigned long)(e.faultMs ? millis() - e.faultMs : 0));
      ok(); return;
    }
    if (!strcmp(c, "rates") && argc >= 4) {   // !rates SLOT ELEC_MS FAULT_MS
      int r = Can::setStatusRates(atoi(argv[1]), atoi(argv[2]), atoi(argv[3]));
      if (r) { infoLine("rates err %d", r); fail(); } else ok();
      return;
    }
    if (!strcmp(c, "lim") && argc >= 3) {   // !lim M on|off [lo hi]: travel window flags; prints hits
      int slot = atoi(argv[1]) - 1;
      if (slot < 0 || slot > 2) { fail(); return; }
      if (!strcmp(argv[2], "on") && argc >= 5) Can::setTravelLimits(slot, true, (float)atof(argv[3]), (float)atof(argv[4]));
      else if (!strcmp(argv[2], "off")) Can::setTravelLimits(slot, false);
      infoLine("lim hits %lu pos %.3f", (unsigned long)Can::travelLimitHits(slot), Can::slotPosition(slot));
      ok(); return;
    }
    if (!strcmp(c, "k"))    { ok(); return; }
    if (!strcmp(c, "q") && argc >= 2) { s_paused = atoi(argv[1]) != 0; ok(); return; }
    if (!strcmp(c, "hb") && argc >= 2) {
      const char *a = argv[1];
      if      (!strcmp(a, "off"))  Can::setHbMode(Can::HbMode::Off);
      else if (!strcmp(a, "auto")) Can::setHbMode(Can::HbMode::Auto);
      else if (!strcmp(a, "host")) Can::setHbMode(Can::HbMode::Host);
      else if (!strcmp(a, "dis"))  Can::setHbMode(Can::HbMode::Disabled);
      else { fail(); return; }
      infoLine("heartbeat %s", hbName(Can::hbMode()));
      ok(); return;
    }
    if (!strcmp(c, "hbv") && argc >= 2) { Can::setHbVariant((uint8_t)atoi(argv[1])); ok(); return; }
    if (!strcmp(c, "en") && argc >= 2) {
      bool en = atoi(argv[1]) != 0;
      if (en) Can::setHbMode(Can::HbMode::Host);
      Can::hostEnable(en);
      ok(); return;
    }
    if (!strcmp(c, "m") && argc >= 3) {   // !m <slot 1..3> <duty -1..1>, 300 ms deadman
      int slot = atoi(argv[1]);
      if (slot < 1 || slot > 3) { fail(); return; }
      Can::setTestDemand((uint8_t)(slot - 1), (float)atof(argv[2]), 300);
      ok(); return;
    }
    // Closed-loop / voltage test control, same 300 ms deadman as !m:
    //   !mv <m 1..3> <rot/s> [pid]   !mp <m> <rot> [pid]   !mvolt <m> <volts>
    if ((!strcmp(c, "mv") || !strcmp(c, "mp") || !strcmp(c, "mvolt")) && argc >= 3) {
      int slot = atoi(argv[1]);
      if (slot < 1 || slot > 3) { fail(); return; }
      Can::Ctl mode = !strcmp(c, "mv") ? Can::Ctl::Velocity
                    : !strcmp(c, "mp") ? Can::Ctl::Position : Can::Ctl::Voltage;
      uint8_t pid = argc >= 4 ? (uint8_t)atoi(argv[3]) : 0;
      Can::setTestControl((uint8_t)(slot - 1), mode, (float)atof(argv[2]), pid, 300);
      ok(); return;
    }
    if (!strcmp(c, "mmv") && argc >= 4) {   // !mmv <m> <rot/s> <accel>: MotionMagicVelocity, 300 ms; prints speed
      int slot = atoi(argv[1]);
      if (slot < 1 || slot > 3) { fail(); return; }
      Can::setTestControl((uint8_t)(slot - 1), Can::Ctl::MMVelocity, (float)atof(argv[2]), 0, 300, (float)atof(argv[3]));
      infoLine("vel %.2f t %lu", Can::slotVelocity((uint8_t)(slot - 1)), (unsigned long)millis());
      ok(); return;
    }
    if (!strcmp(c, "mm") && argc >= 3) {   // !mm <m> <rot> [pid] [ff V]: MotionMagicVoltage, 300 ms
      int slot = atoi(argv[1]);
      if (slot < 1 || slot > 3) { fail(); return; }
      Can::setTestControl((uint8_t)(slot - 1), Can::Ctl::MotionMagic, (float)atof(argv[2]),
                          argc >= 4 ? (uint8_t)atoi(argv[3]) : 0, 300, 0.0f, argc >= 5 ? (float)atof(argv[4]) : 0.0f);
      ok(); return;
    }
    // Config writes:
    //   !cfg <m> <param hex> <float>
    //   !gains <m> <pid 0..2> <kP> <kI> <kD> [kS] [kV] [kA] [kG]
    //   !zero <m>   set rotor position to 0
    if (!strcmp(c, "cfgi") && argc >= 4) {   // integer config: !cfgi M HEXID INT
      Can::ConfigParam p = Can::cfgInt((uint16_t)strtoul(argv[2], nullptr, 16), (int32_t)atol(argv[3]));
      uint8_t reply = 0;
      int r = Can::configWrite((uint8_t)(atoi(argv[1]) - 1), &p, 1, 500, &reply);
      infoLine("cfgi 0x%03X = %s -> %d (reply %02X)", p.id, argv[3], r, reply);
      if (r == 0) ok(); else fail();
      return;
    }
    if (!strcmp(c, "cfg") && argc >= 4) {
      Can::ConfigParam p = Can::cfgFloat((uint16_t)strtoul(argv[2], nullptr, 16), (float)atof(argv[3]));
      uint8_t reply = 0;
      int r = Can::configWrite((uint8_t)(atoi(argv[1]) - 1), &p, 1, 500, &reply);
      infoLine("cfg 0x%03X = %s -> %d (reply %02X)", p.id, argv[3], r, reply);
      if (r == 0) ok(); else fail();
      return;
    }
    if (!strcmp(c, "gains") && argc >= 6) {
      uint8_t pid = (uint8_t)atoi(argv[2]);
      if (pid > 2) { fail(); return; }
      float g[7];
      int n = 0;
      for (int k = 0; k < 7 && 3 + k < argc; k++) g[n++] = (float)atof(argv[3 + k]);   // kP kI kD kS kV kA kG
      uint8_t reply = 0;
      int r = Can::writeGains((uint8_t)(atoi(argv[1]) - 1), pid, g, (uint8_t)n, &reply);
      infoLine("gains slot%u (%d values) -> %d (reply %02X)", pid, n, r, reply);
      if (r == 0) ok(); else fail();
      return;
    }
    if (!strcmp(c, "zero") && argc >= 2) {
      int r = Can::setPosition((uint8_t)(atoi(argv[1]) - 1), argc >= 3 ? strtof(argv[2], nullptr) : 0.0f);   // !zero M [rot]
      infoLine("zero -> %d", r);
      if (r == 0) ok(); else fail();
      return;
    }
    // Device services by CAN ID: !blink <id>  !setid <id> <new>  !factory <id>
    //   !rdcfg <id> [param hex ...]  !follow <m> <leader m|0> [opp]
    if (!strcmp(c, "blink") && argc >= 2) {
      int r = Can::blink(atoi(argv[1]));
      infoLine("blink -> %d", r); if (r == 0) ok(); else fail(); return;
    }
    if (!strcmp(c, "setid") && argc >= 3) {
      int r = Can::setDeviceId(atoi(argv[1]), atoi(argv[2]));
      infoLine("setid -> %d", r); if (r == 0) ok(); else fail(); return;
    }
    if (!strcmp(c, "factory") && argc >= 2) {
      int r = Can::factoryDefault(atoi(argv[1]));
      infoLine("factory -> %d", r); if (r == 0) ok(); else fail(); return;
    }
    if (!strcmp(c, "rdcfg") && argc >= 2) {
      uint16_t ids[8]; uint32_t raw[8]; bool found[8];
      const uint16_t def[] = {Kraken::Cfg::INVERTED, Kraken::Cfg::NEUTRAL_MODE, Kraken::Cfg::PEAK_FWD_V,
                              Kraken::Cfg::PEAK_REV_V, Kraken::Cfg::SENSOR_TO_MECH, Kraken::Cfg::STATOR_LIMIT};
      int n = 0;
      for (int k = 2; k < argc && n < 8; k++) ids[n++] = (uint16_t)strtoul(argv[k], nullptr, 16);
      if (n == 0) { memcpy(ids, def, sizeof(def)); n = 6; }
      int r = Can::readConfigs(atoi(argv[1]), ids, raw, found, (uint8_t)n);
      infoLine("rdcfg -> %d", r);
      for (int i = 0; i < n; i++)
        if (found[i]) infoLine("  0x%03X raw %08lX = %g", ids[i], (unsigned long)raw[i], Can::rawToFloat(raw[i]));
      if (r >= 0) ok(); else fail();
      return;
    }
    if (!strcmp(c, "follow") && argc >= 3) {
      int m = atoi(argv[1]) - 1, lead = atoi(argv[2]) - 1;
      if (m < 0 || m > 2) { fail(); return; }
      Can::setFollower((uint8_t)m, lead, argc >= 4 && atoi(argv[3]) != 0);
      bool opp = false; int l = Can::followerOf((uint8_t)m, &opp);
      infoLine("M%d follows %d%s", m + 1, l + 1, opp ? " opposed" : "");
      ok(); return;
    }
    if (!strcmp(c, "pin") && argc >= 3) {
      int sl = atoi(argv[1]) - 1, id = atoi(argv[2]);
      if (sl < 0 || sl > 2 || id < -1 || id > 62) { infoLine("pin: S 1..3, ID -1..62"); return; }
      Can::pinSlot((uint8_t)sl, id);
      infoLine("M%d -> %s %d", sl + 1, id < 0 ? "auto" : "pinned", id);
      ok(); return;
    }
    if (!strcmp(c, "ui") && argc >= 2 && s_uiHook) {
      s_uiHook(atoi(argv[1]), argc >= 3 ? atoi(argv[2]) : 0, argc >= 4 ? atoi(argv[3]) : -1);
      infoLine("ui ok");
      return;
    }
    if (!strcmp(c, "joy") && argc >= 5 && s_joyHook) {
      s_joyHook((float)atof(argv[1]), (float)atof(argv[2]), atoi(argv[3]) != 0, (uint32_t)atoi(argv[4]));
      ok(); return;
    }
    if (!strcmp(c, "fb") && s_fbHook) { s_fbHook(); ok(); return; }
    if (!strcmp(c, "clr")) { Can::clearPeriodic(0xFF); ok(); return; }
    if (!strcmp(c, "per") && argc >= 3) {
      int slot = atoi(argv[1]);
      int ms = atoi(argv[2]);
      if (slot < 0 || slot >= Can::PERIODIC_SLOTS) { fail(); return; }
      if (ms <= 0) { Can::clearPeriodic((uint8_t)slot); ok(); return; }
      Can::Frame f;
      if (argc < 4 || !parseFrameText(argv[3], strlen(argv[3]), f) || ms > 60000) { fail(); return; }
      Can::setPeriodic((uint8_t)slot, (uint16_t)ms, f);
      ok(); return;
    }
    if (s_textHook && s_textHook(argc, argv)) { ok(); return; }
    fail();
  }

  void handleLine(char *s, size_t len) {
    if (len == 0) return;
    Can::hostKeepAlive();
    switch (s[0]) {
      case 'S': {
        static const uint32_t rates[] = {10000, 20000, 50000, 100000, 125000,
                                         250000, 500000, 800000, 1000000};
        int i = (len >= 2) ? s[1] - '0' : -1;
        if (i < 0 || i > 8 || !Can::setBitrate(rates[i])) { fail(); return; }
        ok(); return;
      }
      case 'O': openStream(Can::Mode::Normal); return;
      case 'L': openStream(Can::Mode::ListenOnly); return;
      case 'C': closeStream(); return;
      case 't': case 'T': case 'r': case 'R': {
        Can::Frame f;
        if (!parseFrameText(s, len, f)) { fail(); return; }
        if (!Can::send(f, 50)) { fail(); return; }
        ok();   // plain CR, like CANable firmware (Linux slcan ignores it)
        return;
      }
      case 'V': Serial.write("V1013\r"); return;
      case 'v': Serial.write("vPT01\r"); return;
      case 'N': Serial.write("NPT01\r"); return;
      case 'F': {
        Can::Stats st = Can::stats();
        uint8_t flags = 0;
        if (st.rxMissed) flags |= 0x08;
        if (st.txErrCount >= 96 || st.rxErrCount >= 96) flags |= 0x04;   // error warning
        if (st.txErrCount >= 128 || st.rxErrCount >= 128) flags |= 0x20; // error passive
        if (st.state == 2) flags |= 0x80;                                // bus error/off
        char b[5] = {'F', HEX_DIGITS[flags >> 4], HEX_DIGITS[flags & 0xF], '\r', 0};
        Serial.write(b);
        return;
      }
      case 'Z': s_timestamps = (len >= 2 && s[1] == '1'); ok(); return;
      case 'X': case 'W': case 'M': case 'm': case 'Q': ok(); return;   // accepted, no-op
      case '!': handleExtension(s + 1); return;
      default: fail(); return;
    }
  }
  // PC input runs in its own task, above loop(): the OLED redraw in loop()
  // blocks for ~25 ms, long enough for a burst (e.g. a Tuner X firmware
  // update) to overflow the USB RX buffer and lose frames.
  void consoleTask(void *) {
    for (;;) {
      int n = Serial.available();
      if (n <= 0) { vTaskDelay(1); continue; }
      while (n-- > 0) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
          if (!s_overflow) { s_line[s_len] = 0; handleLine(s_line, s_len); }
          s_len = 0; s_overflow = false;
        } else if (s_len < CMD_LINE_MAX - 1) {
          s_line[s_len++] = c;
        } else {
          s_overflow = true;
        }
      }
    }
  }
} // namespace

void begin() {
  Can::setRxSink(onFrame);
  xTaskCreate(consoleTask, "canconsole", 4096, nullptr, 4, nullptr);
}

void step() {}   // PC input is handled by the console task

bool isOpen() { return s_open; }

void setJoyHook(void (*fn)(float, float, bool, uint32_t)) { s_joyHook = fn; }
void setFrameDumpHook(void (*fn)()) { s_fbHook = fn; }
void setUiHook(void (*fn)(int, int, int)) { s_uiHook = fn; }
void setTextHook(bool (*fn)(int, char **)) { s_textHook = fn; }

} // namespace CanConsole

#endif // MOTOR_BUS_CAN
