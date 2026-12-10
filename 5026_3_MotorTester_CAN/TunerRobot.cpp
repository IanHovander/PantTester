#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Robot CAN check (CAN bus page, last row): plug the PantTester into a
// robot's CAN chain and listen. The PantTester never transmits here: the CAN
// controller is put in listen-only mode and the heartbeat is off, so it can't
// enable anything (and it doesn't ACK frames, so a bench with only the
// PantTester and one motor shows errors; a robot's own devices ACK).
//
//   Header: roboRIO heartbeat (enabled / disabled / none) and bus load.
//   Row 0:  device count, error frames per second, the RX error counter.
//   Rows:   every FRC device heard, by type, maker and number: frames/s and
//           dropouts; lost devices first, with how long ago.
//   Click:  that device's details, including which devices went silent within
//           60 ms of it (a chain break takes out everything past it at once).
//
// Board caution (rev 0.0.x): R14, the 120 ohm terminator, is always fitted,
// so join the chain at an end, not in the middle.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"

using namespace TunerUi;

namespace {
  constexpr int SHOW_MAX = 48;
  constexpr uint32_t TOGETHER_MS = 60;
  Can::DevInfo s_devs[SHOW_MAX];
  int s_n = 0;

  // Short device name from the FRC type and manufacturer.
  void devName(char *b, size_t n, const Can::DevInfo &d) {
    const char *name = nullptr;
    switch (d.mfr) {
      case 1: if (d.type == 1) name = "roboRIO"; break;                   // NI
      case 4:                                                           // CTRE
        switch (d.type) { case 2: name = "Talon"; break; case 4: name = "Pigeon"; break;
                          case 7: name = "CANcoder"; break; case 8: name = "PDP"; break;
                          case 9: name = "PCM"; break; case 10: name = "CANdle"; break; } break;
      case 5:                                                           // REV
        switch (d.type) { case 2: name = "SPARK"; break; case 8: name = "PDH"; break;
                          case 9: name = "PH"; break; case 6: name = "REV dist"; break; } break;
      case 6:  name = "Grapple"; break;
      case 9:  name = "navX"; break;
      case 11: name = "PWF"; break;
      case 13: name = "TTB"; break;
      case 14: name = "Redux"; break;
      case 15: name = "AndyMark"; break;
    }
    if (name) snprintf(b, n, "%s %u", name, d.num);
    else snprintf(b, n, "T%u M%u #%u", d.type, d.mfr, d.num);
  }

  // Lost devices first (oldest loss first), then by type, maker, number.
  int order(const void *pa, const void *pb) {
    const Can::DevInfo &a = *(const Can::DevInfo *)pa, &b = *(const Can::DevInfo *)pb;
    if (a.lost != b.lost) return a.lost ? -1 : 1;
    if (a.lost && a.lostAtMs != b.lostAtMs) return a.lostAtMs < b.lostAtMs ? -1 : 1;
    if (a.type != b.type) return a.type - b.type;
    if (a.mfr != b.mfr) return a.mfr - b.mfr;
    return a.num - b.num;
  }

  void refresh() {
    s_n = Can::robotDevices(s_devs, SHOW_MAX);
    qsort(s_devs, s_n, sizeof(s_devs[0]), order);
  }
}

void Tuner::openRobot() {
  _running = false;
  _rPrevHb = Can::hbMode();
  Can::setHbMode(Can::HbMode::Off);
  Can::setMode(Can::Mode::ListenOnly);
  Can::resetRobotStats();
  _robotOn = true;
  _page = ROBOT;
  _rRow = 0; _rTop = 0; _rDetail = false;
  _lastUD = _lastLR = true;
  message("Listen only: join at a chain end", 3000);
}

void Tuner::closeRobot() {
  if (!_robotOn) return;
  Can::setMode(Can::Mode::Normal);
  Can::setHbMode(_rPrevHb);
  _robotOn = false;
}

void Tuner::stepRobot(const JoyDirs &d) {
  _running = false;
  refresh();
  if (_rDetail) {
    if (clicked()) _rDetail = false;
    return;
  }
  if (s_n == 0) { _rRow = 0; return; }
  if (_rRow >= s_n) _rRow = (uint8_t)(s_n - 1);
  udMove(d, _rRow, (uint8_t)(s_n > 255 ? 255 : s_n));
  if (clicked()) _rDetail = true;
}

void Tuner::robotHeader(U8G2 &d) {
  const Can::BusHealth h = Can::robotHealth();
  char buf[24];
  d.drawStr(2, 11, h.rio ? (h.rioEnabled ? "RIO ENABLED" : "RIO disabled") : "No roboRIO");
  snprintf(buf, sizeof(buf), "load %.0f%%", h.loadPct);
  drawRight(d, 126, 11, buf);
}

void Tuner::drawRobot(U8G2 &d) {
  char buf[32], name[20];
  const uint32_t now = millis();
  if (_rDetail && _rRow < s_n) {
    const Can::DevInfo &v = s_devs[_rRow];
    devName(name, sizeof(name), v);
    snprintf(buf, sizeof(buf), "%s  %s", name, v.lost ? "LOST" : "ok");
    textRow(d, 0, buf);
    if (v.lost) snprintf(buf, sizeof(buf), "silent for %.1f s", (now - v.lastMs) / 1000.0f);
    else snprintf(buf, sizeof(buf), "%.0f frames/s", v.rate);
    textRow(d, 1, buf);
    if (v.drops) snprintf(buf, sizeof(buf), "%u drops, last %lus ago", v.drops, (unsigned long)((now - v.lastDropMs) / 1000));
    else snprintf(buf, sizeof(buf), "no drops in %lus", (unsigned long)((now - v.firstMs) / 1000));
    textRow(d, 2, buf);
    if (v.lost) {   // who went silent with it
      int with = 0; char first[20] = "";
      for (int i = 0; i < s_n; i++) {
        const Can::DevInfo &o = s_devs[i];
        if (i == _rRow || !o.lost) continue;
        uint32_t dt = o.lostAtMs > v.lostAtMs ? o.lostAtMs - v.lostAtMs : v.lostAtMs - o.lostAtMs;
        if (dt <= TOGETHER_MS) { if (!with) devName(first, sizeof(first), o); with++; }
      }
      if (!with) snprintf(buf, sizeof(buf), "lost alone: its plug?");
      else if (with == 1) snprintf(buf, sizeof(buf), "lost with %s", first);
      else snprintf(buf, sizeof(buf), "lost with %s +%d", first, with - 1);
      textRow(d, 3, buf);
    } else {
      textRow(d, 3, "click: back");
    }
    return;
  }
  const Can::BusHealth h = Can::robotHealth();
  snprintf(buf, sizeof(buf), "%d dev  err %.0f/s  REC %u", s_n, h.errPerS, h.rec);
  textRow(d, 0, buf);
  if (s_n == 0) {
    textRow(d, 1, "Nothing heard yet.");
    textRow(d, 2, "Check the plug / power.");
    return;
  }
  if (_rRow < _rTop) _rTop = _rRow;
  if (_rRow >= _rTop + 3) _rTop = _rRow - 2;
  for (int r = 0; r < 3 && _rTop + r < s_n; r++) {
    const int i = _rTop + r;
    const Can::DevInfo &v = s_devs[i];
    devName(name, sizeof(name), v);
    if (v.lost) snprintf(buf, sizeof(buf), "LOST %lus", (unsigned long)((now - v.lastMs) / 1000));
    else if (v.drops) snprintf(buf, sizeof(buf), "%.0f/s %ud", v.rate, v.drops);
    else snprintf(buf, sizeof(buf), "%.0f/s", v.rate);
    valueRow(d, r + 1, name, buf, i == _rRow, false);
  }
}

#endif // MOTOR_BUS_CAN
