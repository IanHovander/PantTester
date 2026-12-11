#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Explainer cards. The first time a student opens a tool (and on any double
// click there), the tool explains itself: two or three tiny cards of two
// short lines, then a video QR. The cards that matter are "try it" cards:
// hold ^ and the motor runs right there, with two live bars, push (what the
// motor puts out) and speed. Grab the wheel and watch which bar moves:
//   Power:        push stays the same, speed drops.
//   Steady speed: speed stays, push climbs.
//   Go to a spot: push it off its spot and it pushes back, harder the farther.
// Long press = skip. Right / click = next card, left = back.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "FrcCan.h"
#include "TunerUi.h"
#include <math.h>

using namespace TunerUi;

namespace {
  enum Vis : uint8_t { V_NONE, V_BARS, V_SPRING, V_TRIP };
  struct Card { const char *l1, *l2; Vis vis; bool run; };
  struct Lesson { uint8_t item; const char *name, *slug; const Card *cards; uint8_t n; };

  const Card POWER[] = {
    {"The farther you push,", "the harder it pushes.", V_BARS, true},
    {"Hold ^, then grab", "the wheel. Watch:", V_BARS, true},
    {"Same push, less speed.", "Steady speed fixes it.", V_BARS, true},
  };
  const Card VOLTS[] = {
    {"Like Power, in volts.", "Push ^ to spin.", V_BARS, true},
    {"6 V stays 6 V, even", "on a tired battery.", V_NONE, false},
  };
  const Card SPEED[] = {
    {"Pick a speed. It", "checks and adjusts.", V_BARS, true},
    {"Hold ^, grab the", "wheel again. Watch:", V_BARS, true},
    {"Speed holds: it", "pushes harder. (kP)", V_BARS, true},
  };
  const Card SPOT[] = {
    {"Teach spot A and B.", "Hold ^ to go there.", V_TRIP, false},
    {"Hold ^: it holds", "here. Push it off:", V_SPRING, true},
    {"Farther = harder.", "That spring is kP.", V_SPRING, true},
  };
  const Lesson LESSONS[] = {
    {Tuner::DUTY,     "Power",        "PW", POWER, 3},
    {Tuner::VOLTAGE,  "Voltage",      "VO", VOLTS, 2},
    {Tuner::VELOCITY, "Steady speed", "SS", SPEED, 3},
    {Tuner::AB,       "Go to a spot", "GS", SPOT,  3},
  };

  const Lesson *lessonFor(int item) {
    for (const Lesson &l : LESSONS) if (l.item == item) return &l;
    return nullptr;
  }

  constexpr int BAR_X = 34, BAR_W = 62;
  // Try-it runs stay gentle, whatever the tool's own target is.
  constexpr float MAX_DUTY = 0.30f, MAX_VOLTS = 3.6f, MAX_RPS = 30.0f;
  constexpr uint32_t RUN_REFRESH_MS = 300;
  float clampf(float v, float m) { return v > m ? m : v < -m ? -m : v; }   // bar, then its number right-aligned

  void bar(U8G2 &d, int yBase, const char *label, float frac, const char *val) {
    d.drawStr(0, yBase, label);
    frac = frac < 0 ? 0 : frac > 1 ? 1 : frac;
    d.drawFrame(BAR_X, yBase - 7, BAR_W, 8);
    const int w = (int)lroundf(frac * (BAR_W - 4));
    if (w > 0) d.drawBox(BAR_X + 2, yBase - 5, w, 4);
    drawRight(d, 127, yBase, val);
  }
}

bool Tuner::learnHas(int item) const { return lessonFor(item) != nullptr; }

void Tuner::openLearn(int item, bool first) {
  const Lesson *L = lessonFor(item);
  if (!L) return;
  if (item < BASIC_MODES && _cfg[_slot].mode != item) { _cfg[_slot].mode = (uint8_t)item; markDirty(); }
  _lnItem = (uint8_t)item;
  _lnCard = 0;
  _lnFirst = first;
  _lnBack = (_page == LEARN) ? HOME : _page;
  _lnArmed = false;
  _lnHoldOn = false;
  _running = false;
  _runArmed = false;
  _lastLR = _lastUD = true;
  _page = LEARN;
}

void Tuner::closeLearn(bool toTool) {
  _running = false;
  _lnHoldOn = false;
  if (_lnFirst) {
    if (toTool) openItem(_lnItem);
    else { _page = HOME; jumpToItem(_lnItem); }
  } else _page = _lnBack;
  _lastLR = _lastUD = true;
  save();
}

// Double click: this page's cards if it has some, else its QR.
void Tuner::learnFromPage() {
  int item = -1;
  if (_page == HOME) item = curItem();
  else if (_page == RUNP) item = _cfg[_slot].mode;
  else if (_page == PTS || _page == ABPAGE) item = AB;
  if (item >= 0 && learnHas(item)) openLearn(item, false);
  else openQr();
}

// The cards' motor command. Power / Voltage: the stick sets it (the farther
// up, the harder). Steady speed: the tool's own target, capped. Spring: hold.
void Tuner::learnDrive() {
  if (_lnHoldOn) { Can::setTestControl(_slot, Can::Ctl::Position, _lnHold, 1, RUN_REFRESH_MS); return; }
  const MotorCfg &c = _cfg[_slot];
  if (_lnItem == DUTY)    { Can::setTestControl(_slot, Can::Ctl::Duty, _lnCmd * MAX_DUTY, 0, RUN_REFRESH_MS); return; }
  if (_lnItem == VOLTAGE) { Can::setTestControl(_slot, Can::Ctl::Voltage, _lnCmd * MAX_VOLTS, 0, RUN_REFRESH_MS); return; }
  if (_lnItem == VELOCITY)
    Can::setTestControl(_slot, Can::Ctl::Velocity, clampf(c.target[VELOCITY], MAX_RPS / rotR()), 0, RUN_REFRESH_MS);   // 30 motor turns/s
}

void Tuner::stepLearn(const JoyDirs &d) {
  const Lesson &L = *lessonFor(_lnItem);
  const int n = L.n + 1;                       // + the video card
  const Card *k = _lnCard < L.n ? &L.cards[_lnCard] : nullptr;
  const uint32_t now = millis();

  if (k && k->run && k->vis == V_SPRING) {     // hold ^ = hold this spot
    const bool held = d.up && !d.leftEdge && !d.rightEdge && !_j.buttonHeld();
    if (!d.up) _lnArmed = true;
    if (_lnHoldOn) {
      if (!held) { _lnHoldOn = false; _running = false; _lnArmed = false; }
      return;
    }
    if (held && _lnArmed && _j.neutralSeen()) {
      _lnArmed = false;
      if (Can::slotDeviceId(_slot) < 0) { message("No motor on bus"); return; }
      if (!(_cfg[_slot].gains[1][0] > 0.0f)) { message("No kP yet: Auto-tune"); return; }
      if (!ensureGainsFor(_slot, 1)) return;
      _lnHold = Can::slotPosition(_slot);
      _lnHoldOn = true;
      _running = true;
      return;
    }
  } else if (k && k->run && (_lnItem == DUTY || _lnItem == VOLTAGE)) {   // push ^: as hard as you push
    const float a = _j.upAmount();
    const bool edge = d.leftEdge || d.rightEdge || _j.buttonHeld();
    if (!_lnArmed) { _running = false; if (a < 0.05f) _lnArmed = true; }
    else if (a > 0.1f && !edge && _j.neutralSeen()) {
      if (Can::slotDeviceId(_slot) < 0) { message("No motor on bus"); _lnArmed = false; return; }
      if (!_running) { _lnT0 = now; _lnSpdRef = 0; }
      _running = true;
      _lnCmd = (a - 0.1f) / 0.9f;
      return;
    } else _running = false;
    if (a > 0.1f) return;                      // still pushed: not a card change
  } else if (k && k->run) {                    // hold ^ = run this tool
    const bool owned = runRow(d, true);
    if (_running && !_wasRunning) { _lnT0 = now; _lnPushRef = _lnSpdRef = 0; }
    if (owned) return;
  } else {
    _running = false;
  }

  const int e = lrEdge(d);
  if (e) {
    const int c = (int)_lnCard + e;
    if (c >= 0 && c < n) _lnCard = (uint8_t)c;
    _lnArmed = false;
    _runArmed = false;
    if (_lnCard == L.n) qrPrepare(L.slug);
    return;
  }
  if (!clicked()) return;
  if (_lnCard + 1 >= n) { closeLearn(true); return; }
  _lnCard++;
  _lnArmed = false;
  _runArmed = false;
  if (_lnCard == L.n) qrPrepare(L.slug);
}

void Tuner::learnHeader(U8G2 &d) {
  const Lesson &L = *lessonFor(_lnItem);
  char b[8];
  snprintf(b, sizeof(b), "%u/%u", _lnCard + 1, L.n + 1);
  gfxHeader(d, _lnCard < L.n ? L.name : "Video", b);
}

void Tuner::drawLearn(U8G2 &d) {
  const Lesson &L = *lessonFor(_lnItem);
  d.setDrawColor(1);
  if (_lnCard >= L.n) {                        // video card: text left, code right
    d.drawStr(0, 28, "Watch it on");
    d.drawStr(0, 40, "your phone.");
    d.drawStr(0, 60, "click: done");
    drawQrCode(d, 128 - 46);
    return;
  }
  const Card &k = L.cards[_lnCard];
  d.drawStr(0, 27, k.l1);
  d.drawStr(0, 38, k.l2);
  const uint32_t now = millis();
  char v[12];
  Kraken::Elec e;
  const bool out = Can::slotElec(_slot, e) && e.outMs;
  const float push = (out && _running) ? fabsf(e.duty) : 0.0f;

  if (k.vis == V_BARS && (_lnItem == DUTY || _lnItem == VOLTAGE)) {
    // Push on a fixed scale (the cap); speed against the fastest seen this run.
    const float spd = _running ? fabsf(Can::slotVelocity(_slot)) : 0.0f;
    if (spd > _lnSpdRef) _lnSpdRef = spd;
    snprintf(v, sizeof(v), "%.0f%%", push * 100);
    bar(d, 50, "push", push / MAX_DUTY, v);
    snprintf(v, sizeof(v), "%.0f/s", spd);
    bar(d, 61, "speed", spd / fmaxf(1.1f * _lnSpdRef, 5.0f / rotR()), v);
  } else if (k.vis == V_BARS) {
    const float spd = _running ? fabsf(Can::slotVelocity(_slot)) : 0.0f;
    // Scales from the free spin 0.5 s in: push = 40% of the bar, speed = 80%,
    // so a grab shows as one bar moving and the other one not.
    if (_running && !_lnSpdRef && now - _lnT0 > 500 && spd > 0.5f / rotR()) { _lnPushRef = push; _lnSpdRef = spd; }
    const float pFull = _lnPushRef > 0.01f ? 2.5f * _lnPushRef : fmaxf(2.5f * push, 0.1f);
    const float sFull = _lnSpdRef > 0.5f / rotR() ? 1.25f * _lnSpdRef : fmaxf(1.25f * spd, 1.0f / rotR());
    snprintf(v, sizeof(v), "%.0f%%", push * 100);
    bar(d, 50, "push", push / pFull, v);
    snprintf(v, sizeof(v), "%.0f/s", spd);
    bar(d, 61, "speed", spd / sFull, v);
  } else if (k.vis == V_SPRING) {
    const float off = _lnHoldOn ? fabsf(Can::slotPosition(_slot) - _lnHold) : 0.0f;
    snprintf(v, sizeof(v), "%.0f%%", push * 100);
    bar(d, 50, "push", push / 0.25f, v);
    snprintf(v, sizeof(v), "%.2fr", off);
    bar(d, 61, "off by", off * rotR() / 0.5f, v);
  } else if (k.vis == V_TRIP) {
    // A to B and back: speed up, cruise, slow down, pause (2.4 s each way).
    const int x0 = 12, x1 = 116, y = 57;
    d.drawStr(x0 - 3, 50, "A");
    d.drawStr(x1 - 3, 50, "B");
    d.drawHLine(x0, y, x1 - x0 + 1);
    d.drawVLine(x0, y - 3, 7);
    d.drawVLine(x1, y - 3, 7);
    float t = (now % 4800) / 2400.0f;          // 0..2
    const bool back = t >= 1.0f;
    if (back) t -= 1.0f;
    t = t / 0.8f;                              // move in 80%, then rest
    float s;                                   // trapezoid: 25% accel, 50% cruise, 25% decel
    if (t >= 1.0f) s = 1.0f;
    else if (t < 0.25f) s = (t * t / 0.25f) / 1.5f;
    else if (t < 0.75f) s = (0.25f + 2.0f * (t - 0.25f)) / 1.5f;
    else { const float u = 1.0f - t; s = 1.0f - (u * u / 0.25f) / 1.5f; }
    const int x = (int)lroundf(back ? x1 - s * (x1 - x0) : x0 + s * (x1 - x0));
    d.drawDisc(x, y, 3);
  }
}

#endif // MOTOR_BUS_CAN
