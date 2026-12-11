#include "DebugConfig.h"
#if MOTOR_BUS_CAN

#include "CanBus.h"
#include "FrcCan.h"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <Preferences.h>

namespace Can {

namespace {
  // ---- configuration ----
  constexpr uint32_t HEARTBEAT_PERIOD_MS = 20;
  constexpr uint32_t CONTROL_PERIOD_MS   = 10;
  constexpr uint32_t HOST_DEADMAN_MS     = 500;
  constexpr uint32_t FOREIGN_RIO_HOLD_MS = 1000;
  constexpr uint32_t TALON_SEEN_HOLD_MS  = 2000;
  constexpr uint32_t AUTO_HB_LINGER_MS   = 10000;

  int      s_txPin = -1, s_rxPin = -1;
  TaskHandle_t s_task = nullptr;

  // Current driver state (owned by the CAN task)
  volatile Mode     s_mode    = Mode::Off;
  volatile uint32_t s_bitrate = 1000000;
  bool              s_installed = false;

  // Reconfiguration requests from other tasks
  volatile bool     s_reqPending = false;
  volatile Mode     s_reqMode    = Mode::Normal;
  volatile uint32_t s_reqBitrate = 1000000;

  volatile RxSink   s_sink = nullptr;

  // Heartbeat
  volatile HbMode   s_hbMode      = HbMode::Auto;
  volatile uint8_t  s_hbVariant   = 0;
  volatile bool     s_runHeld     = false;
  // Leases: the main loop renews "Run held" and the main-screen demand every
  // pass. If it stalls (blocking write, I2C hang, Wi-Fi), they lapse here in
  // the CAN task and the motor stops: hands off always means stopped.
  constexpr uint32_t RUN_LEASE_MS = 250;   // same scale as the 300 ms command deadman
  volatile uint32_t s_runHeldMs = 0;
  volatile bool     s_hostEnable  = false;
  volatile uint32_t s_hostLastMs  = 0;
  volatile bool     s_hbEnabledNow = false;
  volatile uint32_t s_foreignRioMs = 0;
  volatile bool     s_foreignRioEver = false;

  // Periodic slots
  struct Slot { bool used; uint16_t periodMs; uint32_t nextMs; Frame f; };
  Slot s_slots[PERIODIC_SLOTS];
  portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

  // Talon discovery: last time heard, protocol year, last rotor position/velocity.
  // s_talonHeard says the time is valid. Ages are compared SIGNED: another task
  // can read a time stamped a moment after its own millis(), and an unsigned
  // (now - t) then wraps to ~4e9 and the motor looks gone ("No motor" bug).
  volatile uint32_t s_talonLastMs[64];
  volatile uint32_t s_talonFirstMs[64];   // when it last (re)appeared on the bus
  volatile bool  s_talonHeard[64];
  volatile Kraken::Proto s_talonProto[64];
  volatile float s_talonPos[64];
  volatile float s_talonVel[64];
  Kraken::Elec s_elec[64];          // current / voltage / temp / faults (Y2026)
  // Timed samples of one watched device's position/velocity frame (auto-tune).
  constexpr int SMP_N = 128;
  Sample s_smp[SMP_N];
  volatile int s_smpHead = 0, s_smpTail = 0;
  volatile int s_watchDev = -1;
  portMUX_TYPE s_smpMux = portMUX_INITIALIZER_UNLOCKED;

  // Robot CAN check: every FRC device heard (type + maker + number), its
  // frame rate, dropouts and when it went silent. Updated for every frame.
  struct DevStat {
    uint32_t key;                  // ID without the API bits
    uint32_t firstMs, lastMs, lostAtMs, lastDropMs;
    uint32_t winFrames;            // frames in the current 1 s window
    float    ema;                  // mean gap between frames (ms)
    float    rate;                 // frames/s, last full window
    uint16_t drops;
    bool     lost;
    uint32_t frames;
  };
  constexpr int DEV_MAX = 48;
  DevStat  s_dev[DEV_MAX];
  int      s_devN = 0;
  uint32_t s_winMs = 0, s_winBits = 0, s_winErr0 = 0;
  float    s_loadPct = 0, s_errPerS = 0;
  volatile uint32_t s_bits = 0;
  volatile uint8_t  s_rioData3 = 0;
  portMUX_TYPE s_devMux = portMUX_INITIALIZER_UNLOCKED;
  constexpr uint32_t DROP_MIN_MS = 100, LOST_MIN_MS = 500;

  void devSeen(uint32_t id, uint32_t now) {
    const uint32_t key = id & 0x1FFF003Fu;
    portENTER_CRITICAL(&s_devMux);
    int i = 0;
    while (i < s_devN && s_dev[i].key != key) i++;
    if (i == s_devN) {
      if (s_devN == DEV_MAX) { portEXIT_CRITICAL(&s_devMux); return; }
      s_dev[i] = DevStat();
      s_dev[i].key = key; s_dev[i].firstMs = s_dev[i].lastMs = now; s_dev[i].ema = 50;
      s_devN++;
    }
    DevStat &d = s_dev[i];
    const uint32_t gap = now - d.lastMs;
    if (d.lost) { d.lost = false; d.drops++; d.lastDropMs = now; }
    else if (d.frames > 20 && gap > fmaxf(5.0f * d.ema, (float)DROP_MIN_MS)) { d.drops++; d.lastDropMs = now; }
    if (d.frames > 0) d.ema += 0.05f * ((float)gap - d.ema);
    d.lastMs = now; d.frames++; d.winFrames++;
    portEXIT_CRITICAL(&s_devMux);
  }

  bool fresh(int d, uint32_t now) {
    return s_talonHeard[d] && (int32_t)(now - s_talonLastMs[d]) < (int32_t)TALON_SEEN_HOLD_MS;
  }

  // Motor demands (written by loop(), read by the CAN task)
  volatile float s_duty[3]  = {0, 0, 0};
  volatile uint32_t s_dutyMs[3] = {0, 0, 0};   // last setMotorDemand (lease)
  volatile bool  s_brake[3] = {false, false, false};
  // PC test override (console "!m"): wins over the UI while fresh.
  volatile float    s_testDuty[3]   = {0, 0, 0};
  volatile uint32_t s_testUntilMs[3] = {0, 0, 0};
  volatile Ctl      s_testMode[3]    = {Ctl::Duty, Ctl::Duty, Ctl::Duty};
  volatile uint8_t  s_testPid[3]     = {0, 0, 0};
  volatile float    s_testVel[3]     = {0, 0, 0};   // position setpoint velocity (feedforward)
  volatile float    s_testFF[3]      = {0, 0, 0};   // extra feedforward volts (2026)
  // Travel window per slot (setTravelLimits): sets the LimitForward/Reverse
  // motion flags in every command, so nothing is saved in the motor.
  volatile bool     s_limOn[3]       = {false, false, false};
  volatile float    s_limLo[3]       = {0, 0, 0};
  volatile float    s_limHi[3]       = {0, 0, 0};
  constexpr float   LIM_LOOKAHEAD_S  = 0.03f;   // status + command delay at speed
  volatile uint32_t s_limHits[3]     = {0, 0, 0}; // frames sent with a limit flag
  volatile uint8_t  s_protoAlt[64] = {0};           // frames in a row claiming the other year
  volatile uint32_t s_protoStray = 0, s_protoFlips = 0;
  volatile uint16_t s_strayApi = 0;
  volatile uint32_t s_dbgId = 0;                    // debug: last command frame to slot 0
  volatile uint8_t  s_dbgData[8] = {0};

  // Config writer (ISO-TP on Kraken::API_CONFIG_REQ/RESP), run by the CAN task.
  // Any request (config write, blink, ID change, config read) goes the same
  // way: send s_cfgMsg (single or multi frame), then take a single or
  // multi-frame reply into s_rxBuf. Success = reply SID == request SID + 0x40.
  constexpr int CFG_MAX_PARAMS = 16;
  constexpr int CFG_RX_MAX = 1024;
  enum class CfgState : uint8_t { Idle, Start, WaitFc, WaitReply, RecvMulti, Done };
  volatile CfgState s_cfgState = CfgState::Idle;
  uint8_t  s_cfgDev = 0;
  uint8_t  s_cfgMsg[6 + 6 * CFG_MAX_PARAMS];
  uint16_t s_cfgLen = 0, s_cfgPos = 0;
  uint8_t  s_cfgSn = 1;
  uint32_t s_cfgDeadline = 0;
  uint8_t  s_cfgExpect = 0;
  uint8_t  s_rxBuf[CFG_RX_MAX];
  uint16_t s_rxLen = 0, s_rxNeed = 0;
  volatile int     s_cfgResult = 0;
  volatile uint8_t s_cfgReply = 0;
  SemaphoreHandle_t s_cfgLock = nullptr;
  // Followers: s_follow[i] = leader slot (-1 none), saved in "canmap" f0..f2.
  volatile int8_t s_follow[3] = {-1, -1, -1};
  volatile bool   s_followOpp[3] = {false, false, false};
  // UI slot (M1..M3) -> device. A pinned slot (set on the CAN bus screen,
  // saved in flash) always means that CAN ID. An auto slot takes the lowest
  // unclaimed Talon heard and KEEPS it until it has been silent for
  // TALON_SEEN_HOLD_MS; other slots never shift when one empties.
  volatile int8_t s_slotDev[3] = {-1, -1, -1};
  volatile int8_t s_slotPin[3] = {-1, -1, -1};
  int8_t s_hist[64];               // slot each CAN ID was last assigned to (-1 never); saved

  // Stats
  uint32_t s_rx = 0, s_tx = 0, s_txFail = 0, s_busOff = 0;   // 32-bit stores are atomic on the C3
  uint32_t s_lastRxMs = 0;                                    // any frame

  bool timingFor(uint32_t bps, twai_timing_config_t &t) {
    switch (bps) {
      case 125000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_125KBITS(); t = c; return true; }
      case 250000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_250KBITS(); t = c; return true; }
      case 500000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_500KBITS(); t = c; return true; }
      case 800000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_800KBITS(); t = c; return true; }
      case 1000000: { twai_timing_config_t c = TWAI_TIMING_CONFIG_1MBITS();   t = c; return true; }
      default: return false;
    }
  }

  void driverStop() {
    if (!s_installed) return;
    twai_stop();
    twai_driver_uninstall();
    s_installed = false;
    s_mode = Mode::Off;
  }

  bool driverStart(Mode m, uint32_t bps) {
    driverStop();
    if (m == Mode::Off) return true;
    twai_timing_config_t t;
    if (!timingFor(bps, t)) return false;
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)s_txPin, (gpio_num_t)s_rxPin,
        m == Mode::ListenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
    g.tx_queue_len = 32;
    g.rx_queue_len = 128;
    g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_RX_QUEUE_FULL;
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
    if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
    s_installed = true;
    s_mode = m;
    s_bitrate = bps;
    return true;
  }

  bool transmitNow(const Frame &f, TickType_t wait = 0, bool singleShot = false) {
    if (s_mode != Mode::Normal) return false;
    twai_message_t m = {};
    m.ss = singleShot ? 1 : 0;
    m.extd = f.ext ? 1 : 0;
    m.rtr  = f.rtr ? 1 : 0;
    m.identifier = f.id & (f.ext ? 0x1FFFFFFF : 0x7FF);
    m.data_length_code = f.len > 8 ? 8 : f.len;
    memcpy(m.data, f.data, m.data_length_code);
    if (twai_transmit(&m, wait) == ESP_OK) { s_tx++; return true; }
    s_txFail++;
    return false;
  }

  bool hostAlive(uint32_t now) { return (now - s_hostLastMs) < HOST_DEADMAN_MS; }

  bool foreignRioRecent(uint32_t now) {
    return s_foreignRioEver && (now - s_foreignRioMs) < FOREIGN_RIO_HOLD_MS;
  }

  void handleLocalCommand(const Frame &f) {
    if (f.len < 1) return;
    switch (f.data[0]) {
      case 0x00: s_hbMode = HbMode::Off; break;
      case 0x01: s_hbMode = HbMode::Host; s_hostEnable = true; break;
      case 0x02: s_hbMode = HbMode::Disabled; s_hostEnable = false; break;
      case 0x03: s_hbMode = HbMode::Auto; s_hostEnable = false; break;
      default: break;
    }
    if (f.len >= 2 && f.data[1] <= 1) s_hbVariant = f.data[1];
    s_hostLastMs = millis();
  }

  void cfgFinish(int result) { s_cfgResult = result; s_cfgState = CfgState::Done; }

  void cfgSend(const uint8_t d[8]) {
    Frame f;
    f.id = FrcCan::makeId(FrcCan::DT_MOTOR_CONTROLLER, FrcCan::MFR_CTRE, Kraken::API_CONFIG_REQ, s_cfgDev);
    f.ext = true; f.len = 8;
    memcpy(f.data, d, 8);
    transmitNow(f, pdMS_TO_TICKS(5));
  }

  // Send consecutive frames: `count` of them (0 = all that remain).
  void cfgSendConsecutive(int count) {
    int sent = 0;
    while (s_cfgPos < s_cfgLen && (count == 0 || sent < count)) {
      uint8_t d[8];
      memset(d, 0xAA, 8);
      d[0] = 0x20 | (s_cfgSn & 0x0F);
      s_cfgSn = (s_cfgSn + 1) & 0x0F;
      int n = s_cfgLen - s_cfgPos; if (n > 7) n = 7;
      memcpy(d + 1, s_cfgMsg + s_cfgPos, n);
      s_cfgPos += n;
      cfgSend(d);
      sent++;
    }
  }

  void cfgStep(uint32_t now) {
    if (s_cfgState == CfgState::Start) {
      uint8_t d[8];
      memset(d, 0xAA, 8);
      if (s_cfgLen <= 7) {            // single frame
        d[0] = (uint8_t)s_cfgLen;
        memcpy(d + 1, s_cfgMsg, s_cfgLen);
        s_cfgPos = s_cfgLen;
        s_cfgState = CfgState::WaitReply;
      } else {                        // first frame
        d[0] = 0x10 | ((s_cfgLen >> 8) & 0x0F);
        d[1] = (uint8_t)s_cfgLen;
        memcpy(d + 2, s_cfgMsg, 6);
        s_cfgPos = 6; s_cfgSn = 1;
        s_cfgState = CfgState::WaitFc;
      }
      s_cfgDeadline = now + (s_cfgLen <= 7 ? 400 : 150);
      cfgSend(d);
    } else if (s_cfgState == CfgState::WaitFc || s_cfgState == CfgState::WaitReply ||
               s_cfgState == CfgState::RecvMulti) {
      if ((int32_t)(now - s_cfgDeadline) > 0)
        cfgFinish(s_cfgState == CfgState::WaitFc ? -3 : -4);
    }
  }

  void cfgReplyDone() {
    s_cfgReply = s_rxLen ? s_rxBuf[0] : 0;
    cfgFinish(s_cfgReply == s_cfgExpect ? 0 : -5);
  }

  void rxAppend(const uint8_t *p, int n) {
    if (n > s_rxNeed - s_rxLen) n = s_rxNeed - s_rxLen;
    if (n > CFG_RX_MAX - s_rxLen) n = CFG_RX_MAX - s_rxLen;
    if (n > 0) { memcpy(s_rxBuf + s_rxLen, p, n); s_rxLen += n; }
  }

  void cfgOnRx(const Frame &f) {
    if (f.len < 1) return;
    uint8_t pci = f.data[0] >> 4;
    if (s_cfgState == CfgState::WaitFc && pci == 3) {
      uint8_t fs = f.data[0] & 0x0F, bs = f.len > 1 ? f.data[1] : 0;
      if (fs == 1) { s_cfgDeadline = millis() + 150; return; }   // wait
      if (fs != 0) { cfgFinish(-3); return; }
      cfgSendConsecutive(bs);
      s_cfgDeadline = millis() + (s_cfgPos < s_cfgLen ? 150 : 400);
      if (s_cfgPos >= s_cfgLen) s_cfgState = CfgState::WaitReply;
    } else if (s_cfgState == CfgState::WaitReply && pci == 0) {
      s_rxLen = 0; s_rxNeed = f.data[0] & 0x0F;
      rxAppend(f.data + 1, f.len - 1);
      cfgReplyDone();
    } else if (s_cfgState == CfgState::WaitReply && pci == 1 && f.len == 8) {
      s_rxLen = 0; s_rxNeed = (uint16_t)(((f.data[0] & 0x0F) << 8) | f.data[1]);
      rxAppend(f.data + 2, 6);
      const uint8_t fc[8] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};   // send all, no gap
      cfgSend(fc);
      s_cfgState = CfgState::RecvMulti;
      s_cfgDeadline = millis() + 300;
      if (s_rxLen >= s_rxNeed) cfgReplyDone();
    } else if (s_cfgState == CfgState::RecvMulti && pci == 2) {
      rxAppend(f.data + 1, f.len - 1);
      s_cfgDeadline = millis() + 300;
      if (s_rxLen >= s_rxNeed || s_rxLen >= CFG_RX_MAX) cfgReplyDone();
    }
  }

  void onRx(const twai_message_t &m, uint32_t tsUs) {
    s_rx++;
    s_lastRxMs = millis();
    Frame f;
    f.id  = m.identifier;
    f.ext = m.extd;
    f.rtr = m.rtr;
    f.len = m.data_length_code > 8 ? 8 : m.data_length_code;
    memcpy(f.data, m.data, f.len);

    uint32_t now = millis();
    if (f.ext) {
      s_bits += 67 + 8u * f.len;                 // + stuffing, applied in robotHealth()
      devSeen(f.id, now);
      if (f.id == FrcCan::RIO_HEARTBEAT_ID) {   // TWAI never receives its own TX
        s_foreignRioMs = now;
        s_foreignRioEver = true;
        if (f.len == 8) s_rioData3 = f.data[3];
      } else if (Kraken::isTalonFxFrame(f.id)) {
        uint8_t dev = FrcCan::devNumOf(f.id);
        uint16_t api = FrcCan::apiOf(f.id);
        if (!fresh(dev, now)) s_talonFirstMs[dev] = now;
        s_talonLastMs[dev] = now;
        s_talonHeard[dev] = true;
        Kraken::Proto pr = Kraken::protoFromStatusApi(api);
        if (pr != Kraken::Proto::Unknown) {
          // Sticky: a stray frame in the other year's API range must not flip
          // the year (that switched a running Motion Magic move to 2025-style
          // Position frames mid-move, 12-09). 20 in a row = really changed.
          if (s_talonProto[dev] == Kraken::Proto::Unknown || pr == s_talonProto[dev]) {
            s_talonProto[dev] = pr; s_protoAlt[dev] = 0;
          } else if (++s_protoAlt[dev] >= 20) {
            s_talonProto[dev] = pr; s_protoAlt[dev] = 0; s_protoFlips++;
          } else {
            s_protoStray++; s_strayApi = api;
          }
          pr = s_talonProto[dev];
          if (api == Kraken::info(pr).apiStatusPos && f.len == 8) {
            s_talonPos[dev] = Kraken::decodePosition(f.data, f.len);
            s_talonVel[dev] = Kraken::decodeVelocity(f.data, f.len);
            if (dev == s_watchDev) {
              portENTER_CRITICAL(&s_smpMux);
              int h = s_smpHead, n = (h + 1) % SMP_N;
              if (n != s_smpTail) { s_smp[h] = {tsUs, s_talonPos[dev], s_talonVel[dev]}; s_smpHead = n; }
              portEXIT_CRITICAL(&s_smpMux);
            }
          }
        }
        // Electrical / fault frames (not year-detection frames: use the year
        // already known from the speed / position frames).
        if (f.len == 8 && s_talonProto[dev] == Kraken::Proto::Y2026) {
          Kraken::Elec &e = s_elec[dev];
          if (api == Kraken::API_STATUS_ELEC_2026) { Kraken::decodeElec(f.data, e); e.elecMs = now | 1; }
          else if (api == Kraken::API_STATUS_TORQUE_2026) {
            e.torqueA = Kraken::decodeTorque(f.data);
            e.duty = Kraken::decodeDuty(f.data);
            e.motorV = Kraken::decodeMotorV(f.data);
            e.outMs = millis() ? millis() : 1;
          }
          else if (api == Kraken::API_STATUS_FAULT_2026) {
            const uint64_t v = Kraken::get64(f.data, 8);
            e.faults = (uint32_t)v; e.sticky = (uint32_t)(v >> 32);
            e.faultMs = now | 1;
          }
        }
        if (s_cfgState != CfgState::Idle && s_cfgState != CfgState::Done &&
            FrcCan::apiOf(f.id) == Kraken::API_CONFIG_RESP && FrcCan::devNumOf(f.id) == s_cfgDev)
          cfgOnRx(f);
      }
    }
    RxSink sink = s_sink;
    if (sink) sink(f, tsUs);
  }

  void sendHeartbeat(uint32_t now) {
    HbMode hm = s_hbMode;
    if (hm == HbMode::Off || s_mode != Mode::Normal || foreignRioRecent(now)) {
      s_hbEnabledNow = false;
      return;
    }
    bool en = false;
    if (hm == HbMode::Auto) {
      // Quiet until Run is first pressed, so merely powering up next to a
      // motor doesn't FRC-lock it. After a release keep sending DISABLED
      // heartbeats for a while so the next press enables without a wait.
      static uint32_t lastHeldMs = 0;
      static bool everHeld = false;
      const bool held = s_runHeld && (now - s_runHeldMs) < RUN_LEASE_MS;
      if (held) { lastHeldMs = now; everHeld = true; }
      if (!everHeld || (now - lastHeldMs) > AUTO_HB_LINGER_MS) { s_hbEnabledNow = false; return; }
      en = held;
    } else if (hm == HbMode::Host) {
      en = s_hostEnable && hostAlive(now);
    }
    s_hbEnabledNow = en;

    Frame f;
    f.id = FrcCan::RIO_HEARTBEAT_ID; f.ext = true; f.len = 8;
    FrcCan::buildRioHeartbeat(f.data, en, s_hbVariant);
    transmitNow(f);

    // Phoenix 6's own enable frame, sent alongside (see FrcCan.h), in the
    // flavor of each protocol year heard on the bus (2026 if none known yet).
    bool any25 = false, any26 = false;
    for (int d = 0; d < 64; d++) {
      if (!fresh(d, now)) continue;
      if (s_talonProto[d] == Kraken::Proto::Y2025) any25 = true;
      else if (s_talonProto[d] == Kraken::Proto::Y2026) any26 = true;
    }
    if (!any25 && !any26) any26 = true;
    Frame e;
    e.id = Kraken::ENABLE_ID; e.ext = true; e.len = 8;
    if (any26) { Kraken::buildEnable(Kraken::Proto::Y2026, e.data, en); transmitNow(e); }
    if (any25) { Kraken::buildEnable(Kraken::Proto::Y2025, e.data, en); transmitNow(e); }
  }

  void updateSlotMapping(uint32_t now) {
    // Slots are explicit assignments (the user picks a slot for each new
    // motor; see Tuner's new-motor popup). No auto-filling.
    (void)now;
    for (int i = 0; i < 3; i++) s_slotDev[i] = s_slotPin[i];
  }

  // Device on slot i if it is on the bus right now, else -1.
  int presentDev(int i, uint32_t now) {
    int d = s_slotDev[i];
    return (d >= 0 && fresh(d, now)) ? d : -1;
  }

  // Command for device `dev` (year pr) from slot `src`'s demand; sign -1
  // mirrors it (a follower that can't use the Follower request). Position
  // can't be mirrored (absolute): returns false.
  bool buildSlotCommandRaw(int src, int dev, Kraken::Proto pr, float sign, uint32_t now, Frame &f);

  // Command plus the travel-window flags (2026: bit 6 = no forward motion,
  // bit 7 = no reverse motion). Worked out here in the CAN task from the
  // newest position, so a slow main loop can't leave them stale. Only the
  // slot's own motor (not a follower), never on neutral/brake frames.
  bool buildSlotCommand(int src, int dev, Kraken::Proto pr, float sign, uint32_t now, Frame &f) {
    if (!buildSlotCommandRaw(src, dev, pr, sign, now, f)) return false;
    if (s_limOn[src] && pr == Kraken::Proto::Y2026 && dev == s_slotDev[src] && f.len == 8) {
      const uint16_t api = FrcCan::apiOf(f.id);
      if (api != Kraken::P2026.apiNeutral && api != Kraken::P2026.apiBrake) {
        const float p = s_talonPos[dev], ahead = p + s_talonVel[dev] * LIM_LOOKAHEAD_S;
        if (p >= s_limHi[src] || ahead >= s_limHi[src]) { f.data[0] |= 0x40; s_limHits[src]++; }
        if (p <= s_limLo[src] || ahead <= s_limLo[src]) { f.data[0] |= 0x80; s_limHits[src]++; }
      }
    }
    return true;
  }

  bool buildSlotCommandRaw(int src, int dev, Kraken::Proto pr, float sign, uint32_t now, Frame &f) {
    bool test = (int32_t)(s_testUntilMs[src] - now) > 0;
    f.ext = true;
    const bool dutyFresh = (now - s_dutyMs[src]) < RUN_LEASE_MS;
    float v = test ? s_testDuty[src] : dutyFresh ? s_duty[src] : 0.0f;
    const bool ff26 = pr == Kraken::Proto::Y2026 && s_testFF[src] != 0.0f;
    if (test && s_testMode[src] == Ctl::Velocity) {
      Kraken::buildVelocity(pr, (uint8_t)dev, sign * v, s_testPid[src], f.id, f.len, f.data);
      if (ff26) Kraken::addFeedForward(f.data, sign * s_testFF[src]);
    } else if (test && s_testMode[src] == Ctl::Position) {
      if (sign < 0) return false;
      Kraken::buildPosition(pr, (uint8_t)dev, v, s_testPid[src], f.id, f.len, f.data, s_testVel[src]);
      if (ff26) Kraken::addFeedForward(f.data, s_testFF[src]);
    } else if (test && s_testMode[src] == Ctl::MotionMagic) {
      if (sign < 0 || pr != Kraken::Proto::Y2026) return false;
      Kraken::buildMotionMagic((uint8_t)dev, v, s_testPid[src], f.id, f.len, f.data);
      if (ff26) Kraken::addFeedForward(f.data, s_testFF[src]);
    } else if (test && s_testMode[src] == Ctl::MMVelocity) {
      if (pr == Kraken::Proto::Y2026) Kraken::buildMMVelocity((uint8_t)dev, sign * v, s_testVel[src], s_testPid[src], f.id, f.len, f.data);
      else Kraken::buildVelocity(pr, (uint8_t)dev, sign * v, s_testPid[src], f.id, f.len, f.data);
    } else if (test && s_testMode[src] == Ctl::Voltage) {
      Kraken::buildVoltage(pr, (uint8_t)dev, sign * v, f.id, f.len, f.data);
    } else {
      return Kraken::buildDutyCycle(pr, (uint8_t)dev, sign * v, test ? true : s_brake[src], f.id, f.len, f.data);
    }
    return true;
  }

  void sendMotorCommands() {
    if (!Kraken::CONTROL_KNOWN || !s_hbEnabledNow) return;
    uint32_t now = millis();
    for (int i = 0; i < 3; i++) {
      int dev = presentDev(i, now);
      if (dev < 0) continue;
      Kraken::Proto pr = s_talonProto[dev];
      if (pr == Kraken::Proto::Unknown) continue;   // year not known yet: send nothing
      Frame f;
      int lead = s_follow[i];
      if (lead >= 0 && lead < 3 && lead != i) {
        int ld = presentDev(lead, now);
        if (ld < 0) {                                // leader gone: hold neutral
          Kraken::buildDutyCycle(pr, (uint8_t)dev, 0.0f, false, f.id, f.len, f.data);
        } else if (pr == Kraken::Proto::Y2026 && s_talonProto[ld] == Kraken::Proto::Y2026) {
          Kraken::buildFollower((uint8_t)dev, (uint8_t)ld, s_followOpp[i], f.id, f.len, f.data);
        } else if (!buildSlotCommand(lead, dev, pr, s_followOpp[i] ? -1.0f : 1.0f, now, f)) {
          Kraken::buildDutyCycle(pr, (uint8_t)dev, 0.0f, false, f.id, f.len, f.data);
        }
      } else if (!buildSlotCommand(i, dev, pr, 1.0f, now, f)) {
        continue;
      }
      if (i == 0) { s_dbgId = f.id; memcpy((void *)s_dbgData, f.data, 8); }
      transmitNow(f);
    }
  }

  void sendPeriodicSlots(uint32_t now) {
    bool alive = hostAlive(now);
    for (int i = 0; i < PERIODIC_SLOTS; i++) {
      Frame f;
      bool due = false;
      portENTER_CRITICAL(&s_mux);
      Slot &s = s_slots[i];
      if (s.used && (int32_t)(now - s.nextMs) >= 0) {
        s.nextMs += s.periodMs;
        if ((int32_t)(now - s.nextMs) > 0) s.nextMs = now + s.periodMs;   // fell behind
        f = s.f;
        due = true;
      }
      portEXIT_CRITICAL(&s_mux);
      if (due && alive) transmitNow(f);
    }
  }

  void checkHealth() {
    if (!s_installed) return;
    uint32_t alerts = 0;
    twai_read_alerts(&alerts, 0);
    twai_status_info_t st;
    if (twai_get_status_info(&st) != ESP_OK) return;
    if (st.state == TWAI_STATE_BUS_OFF) {
      s_busOff++;
      twai_initiate_recovery();
    } else if (st.state == TWAI_STATE_STOPPED) {
      twai_start();   // recovery finished
    }
  }

  // A Talon stays silent (doesn't even ACK) until it sees traffic: after the
  // ESP32-C3 ROM's boot log on IO21 = CAN TX knocks it off, and also when it
  // is powered up on a quiet bus (seen 12-09: Kraken re-powered while the
  // PantTester only listened stayed silent for minutes). So send single-shot
  // frames on an unused ID (device type 31, manufacturer 0x5A): every 5 ms for
  // 4 s after boot until anything is heard, then every 250 ms whenever the
  // bus has been completely quiet for 1 s. Unacked frames only take TEC to
  // error-passive (128), never bus-off.
  constexpr uint32_t WAKE_ID = 0x1F5A7E01;
  constexpr uint32_t WAKE_WINDOW_MS = 4000, QUIET_MS = 1000, QUIET_WAKE_MS = 250;
  void sendWake() {
    Frame f;
    f.id = WAKE_ID; f.ext = true; f.len = 0;
    transmitNow(f, 0, true);
  }

  void canTask(void *) {
    uint32_t nextHb = millis(), nextCtl = millis(), nextHealth = millis(), nextWake = millis();
    for (;;) {
      if (s_reqPending) {
        if (!driverStart(s_reqMode, s_reqBitrate)) driverStop();
        s_reqPending = false;
      }

      if (s_installed) {
        twai_message_t m;
        // Block up to 1 tick for the first frame, then drain without waiting.
        if (twai_receive(&m, 1) == ESP_OK) {
          onRx(m, micros());
          for (int i = 0; i < 64 && twai_receive(&m, 0) == ESP_OK; i++) onRx(m, micros());
        }
      } else {
        vTaskDelay(5);
      }

      uint32_t now = millis();
      if ((int32_t)(now - nextHb) >= 0) {
        nextHb += HEARTBEAT_PERIOD_MS;
        if ((int32_t)(now - nextHb) > 0) nextHb = now + HEARTBEAT_PERIOD_MS;
        sendHeartbeat(now);
      }
      if ((int32_t)(now - nextCtl) >= 0) {
        nextCtl = now + CONTROL_PERIOD_MS;
        updateSlotMapping(now);
        sendMotorCommands();
      }
      sendPeriodicSlots(now);
      cfgStep(now);
      if ((int32_t)(now - nextWake) >= 0 && s_mode == Mode::Normal) {
        if (s_rx == 0 && now < WAKE_WINDOW_MS) { nextWake = now + 5; sendWake(); }
        else if (now - s_lastRxMs > QUIET_MS) { nextWake = now + QUIET_WAKE_MS; sendWake(); }
      }
      if ((int32_t)(now - nextHealth) >= 0) {
        nextHealth = now + 100;
        checkHealth();
      }
    }
  }
} // namespace

bool begin(int txPin, int rxPin) {
  s_txPin = txPin; s_rxPin = rxPin;
  memset(s_slots, 0, sizeof(s_slots));
  for (int d = 0; d < 64; d++) {
    s_talonLastMs[d] = 0; s_talonHeard[d] = false;
    s_talonProto[d] = Kraken::Proto::Unknown; s_talonPos[d] = 0; s_talonVel[d] = 0;
    memset(&s_elec[d], 0, sizeof(s_elec[d]));
  }
  memset(s_hist, -1, sizeof(s_hist));
  Preferences p;
  if (p.begin("canmap", true)) {
    if (p.getBytesLength("hist") == sizeof(s_hist)) p.getBytes("hist", s_hist, sizeof(s_hist));
    for (int i = 0; i < 3; i++) {
      char k[4] = {'p', (char)('0' + i), 0};
      int v = p.getChar(k, -1);
      s_slotPin[i] = (v >= 0 && v < 64) ? (int8_t)v : -1;
      k[0] = 'f';
      int fl = p.getChar(k, -1);                    // leader slot | 0x10 = opposed
      s_follow[i] = (fl >= 0 && (fl & 0x0F) < 3 && (fl & 0x0F) != i) ? (int8_t)(fl & 0x0F) : -1;
      s_followOpp[i] = fl >= 0 && (fl & 0x10);
    }
    p.end();
  }
  s_cfgLock = xSemaphoreCreateMutex();
  bool ok = driverStart(Mode::Normal, 1000000);
  xTaskCreate(canTask, "can", 4096, nullptr, 5, &s_task);
  return ok;
}

static bool requestReconfig(Mode m, uint32_t bps) {
  twai_timing_config_t t;
  if (m != Mode::Off && !timingFor(bps, t)) return false;
  s_reqMode = m; s_reqBitrate = bps; s_reqPending = true;
  for (int i = 0; i < 200 && s_reqPending; i++) delay(1);
  return !s_reqPending && s_mode == m;
}

bool setMode(Mode m)            { return requestReconfig(m, s_bitrate); }
bool setBitrate(uint32_t bps) {
  Mode m = s_mode;
  if (m == Mode::Off) {   // remember it for the next open
    twai_timing_config_t t;
    if (!timingFor(bps, t)) return false;
    s_bitrate = bps;
    return true;
  }
  return requestReconfig(m, bps);
}
Mode mode()                     { return s_mode; }
uint32_t bitrate()              { return s_bitrate; }

bool send(const Frame &f, uint32_t waitMs) {
  if (f.ext && f.id == FrcCan::LOCAL_CMD_ID) { handleLocalCommand(f); return true; }
  return transmitNow(f, pdMS_TO_TICKS(waitMs));
}

void setRxSink(RxSink sink)     { s_sink = sink; }

void   setHbMode(HbMode m)      { s_hbMode = m; }
HbMode hbMode()                 { return s_hbMode; }
void   setHbVariant(uint8_t v)  { s_hbVariant = v ? 1 : 0; }
uint8_t hbVariant()             { return s_hbVariant; }
void   setRunHeld(bool held)    { s_runHeldMs = millis(); s_runHeld = held; }
void   hostKeepAlive()          { s_hostLastMs = millis(); }
void   hostEnable(bool en)      { s_hostEnable = en; s_hostLastMs = millis(); }
bool   heartbeatEnabledNow()    { return s_hbEnabledNow; }
bool   foreignRioSeen()         { return foreignRioRecent(millis()); }

bool setPeriodic(uint8_t slot, uint16_t periodMs, const Frame &f) {
  if (slot >= PERIODIC_SLOTS || periodMs == 0) return false;
  portENTER_CRITICAL(&s_mux);
  s_slots[slot].used = true;
  s_slots[slot].periodMs = periodMs;
  s_slots[slot].nextMs = millis();
  s_slots[slot].f = f;
  portEXIT_CRITICAL(&s_mux);
  return true;
}

void clearPeriodic(uint8_t slot) {
  portENTER_CRITICAL(&s_mux);
  for (int i = 0; i < PERIODIC_SLOTS; i++)
    if (slot == 0xFF || slot == i) s_slots[i].used = false;
  portEXIT_CRITICAL(&s_mux);
}

uint64_t talonsSeen() {
  uint32_t now = millis();
  uint64_t mask = 0;
  for (int d = 0; d < 64; d++)
    if (fresh(d, now)) mask |= (1ULL << d);
  return mask;
}

void setTestDemand(uint8_t slot, float duty, uint32_t holdMs) {
  if (slot > 2) return;
  if (duty > 1) duty = 1;
  if (duty < -1) duty = -1;
  if (holdMs > 1000) holdMs = 1000;
  s_testDuty[slot] = duty;
  s_testUntilMs[slot] = millis() + holdMs;
}

void setTravelLimits(uint8_t slot, bool on, float lo, float hi) {
  if (slot > 2) return;
  s_limOn[slot] = false;
  s_limLo[slot] = lo; s_limHi[slot] = hi;
  s_limOn[slot] = on;
}
uint32_t travelLimitHits(uint8_t slot) { return slot > 2 ? 0 : s_limHits[slot]; }

void setTestControl(uint8_t slot, Ctl mode, float value, uint8_t pidSlot, uint32_t holdMs, float vel, float ff) {
  if (slot > 2) return;
  s_testVel[slot] = vel;
  s_testFF[slot] = ff;
  if (mode == Ctl::Duty) { if (value > 1) value = 1; if (value < -1) value = -1; }
  if (holdMs > 1000) holdMs = 1000;
  s_testMode[slot] = mode;
  s_testPid[slot] = pidSlot > 2 ? 0 : pidSlot;
  s_testDuty[slot] = value;
  s_testUntilMs[slot] = millis() + holdMs;
}

// Run one request to device `dev`; the message is built by `fill` into
// s_cfgMsg (called with the lock held). Reply copied to resp if given.
template <typename Fill>
static int runRequest(int dev, Fill fill, uint8_t *resp, uint16_t respMax, uint16_t *respLen,
                      uint32_t timeoutMs, uint8_t *reply) {
  if (dev < 0 || dev > 63 || !s_cfgLock || s_mode != Mode::Normal) return -1;
  if (xSemaphoreTake(s_cfgLock, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) return -1;
  s_cfgLen = fill(s_cfgMsg);
  s_cfgExpect = (uint8_t)(s_cfgMsg[0] + 0x40);
  s_cfgDev = (uint8_t)dev;
  s_cfgReply = 0;
  s_rxLen = 0;
  s_cfgState = CfgState::Start;
  uint32_t t0 = millis();
  while (s_cfgState != CfgState::Done && (millis() - t0) < timeoutMs) delay(2);
  int r = (s_cfgState == CfgState::Done) ? s_cfgResult : -4;
  s_cfgState = CfgState::Idle;
  if (reply) *reply = s_cfgReply;
  if (resp) {
    uint16_t n = s_rxLen < respMax ? s_rxLen : respMax;
    memcpy(resp, s_rxBuf, n);
    if (respLen) *respLen = n;
  }
  xSemaphoreGive(s_cfgLock);
  return r;
}

// Wait up to timeoutMs for the device to be heard (right after boot or an ID change).
static bool waitPresent(int dev, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (!fresh(dev, millis())) { if (millis() - t0 >= timeoutMs) return false; delay(10); }
  return true;
}

int request(int devId, const uint8_t *msg, uint16_t len, uint8_t *resp, uint16_t respMax,
            uint16_t *respLen, uint32_t timeoutMs) {
  if (len == 0 || len > sizeof(s_cfgMsg)) return -1;
  if (devId < 0 || devId > 63 || !waitPresent(devId, timeoutMs)) return -2;
  return runRequest(devId, [&](uint8_t *m) { memcpy(m, msg, len); return len; },
                    resp, respMax, respLen, timeoutMs, nullptr);
}

int configWriteDev(int devId, const ConfigParam *params, uint8_t n, uint32_t timeoutMs, uint8_t *reply) {
  if (n == 0 || n > CFG_MAX_PARAMS) return -1;
  if (devId < 0 || devId > 63 || !waitPresent(devId, timeoutMs)) return -2;
  Kraken::Proto pr = s_talonProto[devId];
  if (pr == Kraken::Proto::Unknown) return -2;
  return runRequest(devId, [&](uint8_t *m) {
    Kraken::configHeader(pr, m);
    for (int i = 0; i < n; i++) {
      uint8_t *e = m + 6 + 6 * i;
      e[0] = (uint8_t)params[i].id; e[1] = (uint8_t)(params[i].id >> 8);
      for (int b = 0; b < 4; b++) e[2 + b] = (uint8_t)(params[i].raw >> (8 * b));
    }
    return (uint16_t)(6 + 6 * n);
  }, nullptr, 0, nullptr, timeoutMs, reply);
}

int configWrite(uint8_t slot, const ConfigParam *params, uint8_t n, uint32_t timeoutMs, uint8_t *reply) {
  if (slot > 2) return -1;
  // Right after boot the Talon may not have been heard yet: give it the timeout.
  uint32_t tWait = millis();
  int dev = presentDev(slot, millis());
  while (dev < 0 && (millis() - tWait) < timeoutMs) { delay(10); dev = presentDev(slot, millis()); }
  if (dev < 0) return -2;
  return configWriteDev(dev, params, n, timeoutMs, reply);
}

int blink(int devId) { return request(devId, Kraken::SVC_BLINK, sizeof(Kraken::SVC_BLINK)); }

int factoryDefault(int devId) {
  return request(devId, Kraken::SVC_FACTORY, sizeof(Kraken::SVC_FACTORY), nullptr, 0, nullptr, 1000);
}

int setDeviceId(int devId, int newId) {
  if (newId < 0 || newId > 62 || devId < 0 || devId > 63) return -1;
  if (newId == devId) return 0;
  if (fresh(newId, millis())) return -6;            // that ID is already on the bus
  // Stage the new ID (BD 00 id FF), then apply it (BD 02), as Tuner X does.
  const uint8_t msg[4] = {0xBD, 0x00, (uint8_t)newId, 0xFF};
  const uint8_t applyMsg[2] = {0xBD, 0x02};
  int r = request(devId, msg, 4);
  if (r == 0) r = request(devId, applyMsg, 2);
  // The apply reply can be lost while the Talon switches ID: seeing it at the new ID counts.
  if (waitPresent(newId, 2000)) {
    r = 0;
    s_talonHeard[devId] = false;
    // A slot that meant this motor keeps meaning it (pinned to the new ID).
    for (int i = 0; i < 3; i++)
      if (s_slotDev[i] == devId || s_slotPin[i] == devId) pinSlot((uint8_t)i, newId);
  } else if (r == 0) {
    r = -4;                                          // acked but never heard at the new ID
  }
  return r;
}

int readConfigs(int devId, const uint16_t *ids, uint32_t *raw, bool *found, uint8_t n) {
  static uint8_t buf[CFG_RX_MAX];
  uint16_t len = 0;
  int r = request(devId, Kraken::SVC_READ_CFG, sizeof(Kraken::SVC_READ_CFG), buf, sizeof(buf), &len, 800);
  if (r != 0) return r;
  int hits = 0;
  for (int i = 0; i < n; i++) found[i] = false;
  for (int k = 6; k + 6 <= len; k += 6) {            // [05 02 hdr 00 00 00] then [u16 id][4 B]
    uint16_t id = (uint16_t)(buf[k] | (buf[k + 1] << 8));
    for (int i = 0; i < n; i++) {
      if (ids[i] != id || found[i]) continue;
      raw[i] = (uint32_t)buf[k + 2] | ((uint32_t)buf[k + 3] << 8) | ((uint32_t)buf[k + 4] << 16) | ((uint32_t)buf[k + 5] << 24);
      found[i] = true; hits++;
    }
  }
  return hits;
}

void setFollower(uint8_t slot, int leaderSlot, bool opposed) {
  if (slot > 2) return;
  if (leaderSlot < 0 || leaderSlot > 2 || leaderSlot == slot) leaderSlot = -1;
  if (leaderSlot >= 0 && s_follow[leaderSlot] >= 0) leaderSlot = -1;   // no chains
  s_followOpp[slot] = leaderSlot >= 0 && opposed;
  s_follow[slot] = (int8_t)leaderSlot;
  Preferences p;
  if (p.begin("canmap", false)) {
    char k[4] = {'f', (char)('0' + slot), 0};
    p.putChar(k, leaderSlot < 0 ? -1 : (int8_t)(leaderSlot | (opposed ? 0x10 : 0)));
    p.end();
  }
}
int  followerOf(uint8_t slot, bool *opposed) {
  if (slot > 2) return -1;
  if (opposed) *opposed = s_followOpp[slot];
  return s_follow[slot];
}

void setMotorDemand(uint8_t slot, float duty, bool brake) {
  if (slot > 2) return;
  if (duty > 1) duty = 1;
  if (duty < -1) duty = -1;
  s_duty[slot] = duty;
  s_brake[slot] = brake;
  s_dutyMs[slot] = millis();
}

int slotDeviceId(uint8_t slot) { return slot < 3 ? presentDev(slot, millis()) : -1; }

void testCommandInfo(uint8_t slot, char *b, size_t n) {
  if (slot > 2) { b[0] = 0; return; }
  const uint32_t now = millis();
  const int32_t left = (int32_t)(s_testUntilMs[slot] - now);
  int k = snprintf(b, n, "stray %lu (api %03X) flips %lu ", (unsigned long)s_protoStray, s_strayApi, (unsigned long)s_protoFlips);
  b += k; n -= k;
  snprintf(b, n, "test m%d v%.3f ff%.2f pid%d left%ldms duty%.2f en%d vel%.1f id%08lX %02X%02X%02X%02X%02X%02X%02X%02X",
           (int)s_testMode[slot], s_testDuty[slot], s_testFF[slot], s_testPid[slot], (long)left, s_duty[slot],
           (int)s_hbEnabledNow, slotVelocity(slot), (unsigned long)s_dbgId, s_dbgData[0], s_dbgData[1], s_dbgData[2],
           s_dbgData[3], s_dbgData[4], s_dbgData[5], s_dbgData[6], s_dbgData[7]);
}
int slotAssignedId(uint8_t slot) { return slot < 3 ? s_slotDev[slot] : -1; }
bool slotPinned(uint8_t slot)   { return slot < 3 && s_slotPin[slot] >= 0; }

void pinSlot(uint8_t slot, int devId) {
  if (slot > 2 || devId > 63) return;
  if (devId < 0) devId = -1;
  for (int i = 0; i < 3; i++)            // a device belongs to one slot only
    if (i != slot && s_slotPin[i] == devId && devId >= 0) s_slotPin[i] = -1;
  s_slotPin[slot] = (int8_t)devId;
  for (int i = 0; i < 3; i++) s_slotDev[i] = s_slotPin[i];
  if (devId >= 0) s_hist[devId] = (int8_t)slot;
  Preferences p;
  if (p.begin("canmap", false)) {
    for (int i = 0; i < 3; i++) { char k[4] = {'p', (char)('0' + i), 0}; p.putChar(k, s_slotPin[i]); }
    p.putBytes("hist", s_hist, sizeof(s_hist));
    p.end();
  }
}

int deviceHistory(int devId) { return (devId >= 0 && devId < 64) ? s_hist[devId] : -1; }

int unassignedTalon(uint64_t ignore, uint32_t minAgeMs) {
  const uint32_t now = millis();
  for (int d = 0; d < 64; d++) {
    if (!fresh(d, now) || (ignore & (1ULL << d))) continue;
    if (s_talonProto[d] == Kraken::Proto::Unknown) continue;      // not identified yet
    bool assigned = false;
    for (int i = 0; i < 3; i++) if (s_slotPin[i] == d) assigned = true;
    if (assigned) continue;
    if (minAgeMs && (int32_t)(now - s_talonFirstMs[d]) < (int32_t)minAgeMs) continue;
    return d;
  }
  return -1;
}

int deviceSlot(int devId) {
  for (int i = 0; i < 3; i++) if (s_slotDev[i] == devId && devId >= 0) return i;
  return -1;
}
Kraken::Proto deviceProto(int devId) {
  return (devId >= 0 && devId < 64) ? (Kraken::Proto)s_talonProto[devId] : Kraken::Proto::Unknown;
}
bool devicePresent(int devId) { return devId >= 0 && devId < 64 && fresh(devId, millis()); }

Kraken::Proto slotProto(uint8_t slot) {
  int dev = slotDeviceId(slot);
  return dev < 0 ? Kraken::Proto::Unknown : (Kraken::Proto)s_talonProto[dev];
}

float slotPosition(uint8_t slot) {
  int dev = slotDeviceId(slot);
  return dev < 0 ? 0.0f : s_talonPos[dev];
}

float slotVelocity(uint8_t slot) {
  int dev = slotDeviceId(slot);
  return dev < 0 ? 0.0f : s_talonVel[dev];
}

bool deviceElec(int devId, Kraken::Elec &e) {
  if (devId < 0 || devId >= 64 || !fresh(devId, millis())) return false;
  e = s_elec[devId];
  const uint32_t now = millis();
  if (e.elecMs && now - e.elecMs > 1500) e.elecMs = 0;     // stale
  if (e.faultMs && now - e.faultMs > 1500) e.faultMs = 0;
  if (e.outMs && now - e.outMs > 300) e.outMs = 0;
  return e.elecMs || e.faultMs || e.outMs;
}
bool slotElec(uint8_t slot, Kraken::Elec &e) { return deviceElec(slotDeviceId(slot), e); }

int setStatusRates(uint8_t slot, uint16_t elecMs, uint16_t faultMs) {
  if (slotProto(slot) != Kraken::Proto::Y2026) return -1;
  const ConfigParam p[2] = {
    cfgInt(Kraken::Cfg::STATUS_PERIOD, (int32_t)(Kraken::PERIOD_CODE_ELEC | ((uint32_t)elecMs << 16))),
    cfgInt(Kraken::Cfg::STATUS_PERIOD, (int32_t)(Kraken::PERIOD_CODE_FAULT | ((uint32_t)faultMs << 16)))};
  int r = configWrite(slot, &p[0], 1);
  return r ? r : configWrite(slot, &p[1], 1);
}

// Wait (up to timeoutMs) until the Talon on `slot` and its protocol year are known.
static Kraken::Proto waitProto(uint8_t slot, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  Kraken::Proto p = slotProto(slot);
  while (p == Kraken::Proto::Unknown && (millis() - t0) < timeoutMs) { delay(10); p = slotProto(slot); }
  return p;
}

int writeGains(uint8_t slot, uint8_t pidSlot, const float *gains, uint8_t n, uint8_t *reply) {
  if (pidSlot > 2 || n == 0 || n > 7) return -1;
  Kraken::Proto p = waitProto(slot, 500);
  if (p == Kraken::Proto::Unknown) return -2;
  ConfigParam cp[7];
  for (int g = 0; g < n; g++) cp[g] = cfgFloat(Kraken::gainParam(p, pidSlot, (Kraken::Gain)g), gains[g]);
  return configWrite(slot, cp, n, 500, reply);
}

int setPosition(uint8_t slot, float rotations) {
  Kraken::Proto p = waitProto(slot, 500);
  if (p == Kraken::Proto::Unknown) return -2;
  ConfigParam cp = cfgFloat(Kraken::info(p).paramSetPos, rotations);
  return configWrite(slot, &cp, 1, 500);
}

void resetRobotStats() {
  portENTER_CRITICAL(&s_devMux);
  s_devN = 0; s_winMs = millis(); s_winBits = s_bits; s_loadPct = 0; s_errPerS = 0;
  portEXIT_CRITICAL(&s_devMux);
  s_winErr0 = stats().busErrors;
}

int robotDevices(DevInfo *out, int max) {
  const uint32_t now = millis();
  int n = 0;
  portENTER_CRITICAL(&s_devMux);
  const bool newWin = now - s_winMs >= 1000;
  const float secs = (now - s_winMs) / 1000.0f;
  for (int i = 0; i < s_devN; i++) {
    DevStat &d = s_dev[i];
    if (!d.lost && now - d.lastMs > fmaxf(10.0f * d.ema, (float)LOST_MIN_MS)) { d.lost = true; d.lostAtMs = d.lastMs; }
    if (newWin) { d.rate = d.winFrames / secs; d.winFrames = 0; }
    if (n < max) {
      DevInfo &o = out[n++];
      o.type = FrcCan::devTypeOf(d.key); o.mfr = FrcCan::mfrOf(d.key); o.num = FrcCan::devNumOf(d.key);
      o.firstMs = d.firstMs; o.lastMs = d.lastMs; o.lostAtMs = d.lostAtMs; o.lastDropMs = d.lastDropMs;
      o.drops = d.drops; o.rate = d.lost ? 0.0f : d.rate; o.lost = d.lost;
    }
  }
  if (newWin) {
    const uint32_t bits = s_bits;
    s_loadPct = (bits - s_winBits) * 1.1f / (s_bitrate * secs) * 100.0f;   // ~10 % bit stuffing
    s_winBits = bits;
    s_winMs = now;
  }
  portEXIT_CRITICAL(&s_devMux);
  if (newWin) {
    const uint32_t e = stats().busErrors;
    s_errPerS = (e - s_winErr0) / secs;
    s_winErr0 = e;
  }
  return n;
}

BusHealth robotHealth() {
  BusHealth h;
  const Stats st = stats();
  const uint32_t now = millis();
  h.loadPct = s_loadPct;
  h.errPerS = s_errPerS;
  h.tec = st.txErrCount; h.rec = st.rxErrCount; h.state = st.state;
  h.rio = foreignRioRecent(now);
  h.rioAgeMs = s_foreignRioEver ? now - s_foreignRioMs : 0xFFFFFFFFu;
  h.rioEnabled = h.rio && (s_rioData3 & 0x02);     // heartbeat bit 25 (variant 0 layout)
  h.rioWatchdog = h.rio && (s_rioData3 & 0x10);    // bit 28
  return h;
}

void watchDevice(int devId) {
  portENTER_CRITICAL(&s_smpMux);
  s_watchDev = devId;
  s_smpHead = s_smpTail = 0;
  portEXIT_CRITICAL(&s_smpMux);
}

int takeSamples(Sample *out, int max) {
  int n = 0;
  portENTER_CRITICAL(&s_smpMux);
  while (n < max && s_smpTail != s_smpHead) { out[n++] = s_smp[s_smpTail]; s_smpTail = (s_smpTail + 1) % SMP_N; }
  portEXIT_CRITICAL(&s_smpMux);
  return n;
}

Stats stats() {
  Stats s = {};
  s.rxFrames = s_rx; s.txFrames = s_tx; s.txFail = s_txFail; s.busOffCount = s_busOff;
  twai_status_info_t st;
  if (s_installed && twai_get_status_info(&st) == ESP_OK) {
    s.state = (uint8_t)st.state;
    s.txErrCount = (uint8_t)(st.tx_error_counter > 255 ? 255 : st.tx_error_counter);
    s.rxErrCount = (uint8_t)(st.rx_error_counter > 255 ? 255 : st.rx_error_counter);
    s.rxMissed = st.rx_missed_count + st.rx_overrun_count;
    s.arbLost = st.arb_lost_count;
    s.busErrors = st.bus_error_count;
  }
  return s;
}

} // namespace Can

#endif // MOTOR_BUS_CAN
