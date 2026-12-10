#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// Motor slots, the user's way (12-09):
//   * Each slot M1-M3 means one CAN ID the user chose; saved.
//   * A motor coming back to a slot that is still its own just connects.
//   * A NEW motor (no slot), or one whose old slot was given to another motor,
//     pops up "pick a slot" on whatever screen is showing (main screen too),
//     once nothing is running. The motor blinks while the question is up.
//     Skip = don't ask again until the PantTester restarts.
//   * Motors page (carousel "Motors"): M1-M3 as cards; the card you rest on
//     blinks its motor, so you can find which is which. Click = that motor's
//     device page (Blink / Tune / Move / CAN ID / factory reset / guide);
//     last card = the full CAN bus list and the robot check.
// ============================================================================

#include "Tuner.h"
#include "CanBus.h"
#include "TunerUi.h"
#include "TunerGfx.h"

using namespace TunerUi;

namespace {
  constexpr uint32_t BLINK_EVERY_MS = 2500;
  constexpr uint32_t SETTLE_MS = 600;       // on the bus this long before we ask

  // Motor glyph: a can with a shaft; dashed outline = nothing there.
  void motorGlyph(U8G2 &d, int cx, int cy, bool present, bool assigned, bool lit) {
    if (!assigned) {
      for (int a = 0; a < 16; a += 2) {
        float r = a * (float)M_PI / 8;
        d.drawPixel(cx + (int)lroundf(7 * cosf(r)), cy + (int)lroundf(7 * sinf(r)));
      }
      return;
    }
    d.drawCircle(cx, cy, 7);
    if (present) d.drawDisc(cx, cy, 3); else d.drawCircle(cx, cy, 3);
    if (lit) {   // blinking now: rays
      for (int a = 0; a < 8; a++) {
        float r = a * (float)M_PI / 4 + 0.39f;
        d.drawLine(cx + (int)lroundf(9 * cosf(r)), cy + (int)lroundf(9 * sinf(r)),
                   cx + (int)lroundf(11 * cosf(r)), cy + (int)lroundf(11 * sinf(r)));
      }
    }
  }

  // One of four cards across the blue band; returns nothing, draws all.
  void card(U8G2 &d, int i, const char *label, const char *status, bool sel) {
    const int x = i * 32, w = 31, y = 17, h = 47;
    if (sel) { d.setDrawColor(1); d.drawRBox(x, y, w, h, 3); d.setDrawColor(0); }
    else { d.setDrawColor(1); d.drawRFrame(x, y, w, h, 3); }
    d.drawStr(x + (w - d.getStrWidth(label)) / 2, y + 11, label);
    d.drawStr(x + (w - d.getStrWidth(status)) / 2, y + 44, status);
  }

  void slotStatus(char *b, size_t n, int slot) {
    const int id = Can::slotAssignedId(slot);
    if (id < 0) snprintf(b, n, "free");
    else if (Can::devicePresent(id)) snprintf(b, n, "#%d", id);
    else snprintf(b, n, "#%d off", id);
  }
}

// Every step, open or not: is there a motor that needs a slot?
void Tuner::newMotorCheck() {
  if (_s.tunerOpen && (_page == NEWM || _page == ROBOT || _page == GUIDE || _page == AUTO || _page == BUS)) return;
  if (_running || _s.motorActive) return;
  const uint32_t now = millis();
  if (now - _nmCheckMs < 200) return;
  _nmCheckMs = now;
  const int id = Can::unassignedTalon(_nmIgnore, SETTLE_MS);
  if (id < 0) return;

  _nmDev = (int8_t)id;
  _nmWasOpen = _s.tunerOpen;
  _nmBack = _page;
  if (!_s.tunerOpen) {
    _s.tunerOpen = true;
    _wasOpen = true;               // not a normal open: don't reset to the carousel
    _slot = (uint8_t)_s.motor;
  }
  _page = NEWM;
  _lastLR = _lastUD = true;
  _clickPendMs = 0;
  _nmBlinkMs = 0;
  // Default: its old slot if free, else the first free one, else the first
  // whose motor is off the bus, else its old slot, else M1.
  const int h = Can::deviceHistory(id);
  int sel = -1;
  if (h >= 0 && Can::slotAssignedId(h) < 0) sel = h;
  for (int i = 0; i < 3 && sel < 0; i++) if (Can::slotAssignedId(i) < 0) sel = i;
  for (int i = 0; i < 3 && sel < 0; i++) if (!Can::devicePresent(Can::slotAssignedId(i))) sel = i;
  if (sel < 0) sel = h >= 0 ? h : 0;
  _nmSel = (uint8_t)sel;
  // A free slot: take it at once and just say so for a moment (click = move
  // it). Only a full house asks first.
  _nmAutoMs = 0;
  if (Can::slotAssignedId(sel) < 0) {
    Can::pinSlot(_nmSel, _nmDev);
    for (int p = 0; p < 2; p++) _gainsDev[_nmSel][p] = -1;
    _setup[_nmSel].dev = _setup[_nmSel].tried = -1;
    _slot = _nmSel;
    _s.motor = (UiMotor)_nmSel;
    _nmAutoMs = now ? now : 1;
  }
}

void Tuner::closeNewMotor() {
  _nmDev = -1;
  _nmAutoMs = 0;
  if (!_nmWasOpen) { _s.tunerOpen = false; _s.tunerRun = false; _wasOpen = false; save(); }
  else _page = (_nmBack == NEWM) ? HOME : _nmBack;
}

void Tuner::stepNewMotor(const JoyDirs &d) {
  _running = false;
  if (_nmDev < 0 || !Can::devicePresent(_nmDev)) { closeNewMotor(); return; }   // unplugged again
  const uint32_t now = millis();
  int e = lrEdge(d);
  if (e) { int s = _nmSel + e; _nmSel = (uint8_t)(s < 0 ? 0 : s > 3 ? 3 : s); }
  if (!_nmBlinkMs || now - _nmBlinkMs > BLINK_EVERY_MS) { _nmBlinkMs = now ? now : 1; Can::blink(_nmDev); }
  if (_nmAutoMs) {                    // banner: click = choose another slot
    if (clicked()) { _nmAutoMs = 0; return; }
    if (now - _nmAutoMs > 2500) closeNewMotor();
    return;
  }
  if (!clicked()) return;
  if (_nmSel == 3) { _nmIgnore |= 1ULL << _nmDev; closeNewMotor(); return; }
  char b[22];
  snprintf(b, sizeof(b), "#%d is now M%d", _nmDev, _nmSel + 1);
  Can::pinSlot(_nmSel, _nmDev);
  for (int p = 0; p < 2; p++) _gainsDev[_nmSel][p] = -1;   // write this slot's gains to it
  _setup[_nmSel].dev = _setup[_nmSel].tried = -1;          // read its settings
  _slot = _nmSel;
  _s.motor = (UiMotor)_nmSel;
  message(b, 2000);
  closeNewMotor();
}

void Tuner::drawNewMotor(U8G2 &d) {
  char b[24];
  const int h = Can::deviceHistory(_nmDev);
  // Header: a "+" chip and the question.
  d.setDrawColor(1);
  d.drawRBox(0, 0, 15, 15, 3);
  d.setDrawColor(0);
  d.drawBox(3, 6, 9, 3); d.drawBox(6, 3, 3, 9);
  d.setDrawColor(1);
  if (_nmAutoMs) snprintf(b, sizeof(b), "Motor #%d is M%d", _nmDev, _nmSel + 1);
  else if (h >= 0 && Can::slotAssignedId(h) >= 0 && Can::slotAssignedId(h) != _nmDev)
    snprintf(b, sizeof(b), "#%d back, M%d taken", _nmDev, h + 1);
  else if (h >= 0) snprintf(b, sizeof(b), "Motor #%d is back", _nmDev);
  else snprintf(b, sizeof(b), "New motor #%d", _nmDev);
  d.drawStr(19, 11, b);
  if (h < 0 && !_nmAutoMs) drawRight(d, 127, 11, "slot?");

  const bool blinkLit = ((millis() - _nmBlinkMs) % BLINK_EVERY_MS) < 900;
  for (int i = 0; i < 4; i++) {
    const bool sel = i == _nmSel;
    if (i == 3 && _nmAutoMs) {       // banner: where the Skip card was, how to move it
      card(d, i, "Click", "", false);
      d.drawStr(96 + (31 - d.getStrWidth("to")) / 2, 42, "to");
      d.drawStr(96 + (31 - d.getStrWidth("move")) / 2, 53, "move");
    } else if (i == 3) {
      card(d, i, "Skip", "later", sel);
      const int cx = 3 * 32 + 15, cy = 38;
      d.drawLine(cx - 5, cy - 5, cx + 5, cy + 5); d.drawLine(cx - 5, cy + 5, cx + 5, cy - 5);
      d.drawLine(cx - 4, cy - 5, cx + 6, cy + 5); d.drawLine(cx - 4, cy + 5, cx + 6, cy - 5);
    } else {
      char lab[4], st[10];
      snprintf(lab, sizeof(lab), "M%d", i + 1);
      if (sel) snprintf(st, sizeof(st), "#%d", _nmDev);     // what it will be
      else slotStatus(st, sizeof(st), i);
      card(d, i, lab, st, sel);
      const int id = sel ? _nmDev : Can::slotAssignedId(i);
      motorGlyph(d, i * 32 + 15, 38, sel || Can::devicePresent(id), id >= 0, sel && blinkLit);
    }
    d.setDrawColor(1);
  }
}

// ---------------------------------------------------------------------------
// Motors page
// ---------------------------------------------------------------------------
void Tuner::openMotors() {
  _page = MOTORS;
  _moSel = _slot < 3 ? _slot : 0;
  _moBlinkMs = 0;
  _lastLR = _lastUD = true;
}

void Tuner::stepMotors(const JoyDirs &d) {
  _running = false;
  const uint32_t now = millis();
  int e = lrEdge(d);
  if (e) { int s = _moSel + e; _moSel = (uint8_t)(s < 0 ? 0 : s > 3 ? 3 : s); _moBlinkMs = now - BLINK_EVERY_MS + 400; }
  if (_moSel < 3) {
    const int id = Can::slotAssignedId(_moSel);
    if (Can::devicePresent(id) && now - _moBlinkMs > BLINK_EVERY_MS) { _moBlinkMs = now; Can::blink(id); }
  }
  if (!clicked()) return;
  if (_moSel == 3) {
    _page = BUS;
    _bRow = 0; _bTop = 0;
    _lastUD = _lastLR = true;
    return;
  }
  const int id = Can::slotAssignedId(_moSel);
  if (id < 0) { message("Free: plug a motor in", 2000); return; }
  openDevice(id);
}

void Tuner::drawMotors(U8G2 &d) {
  const bool lit = ((millis() - _moBlinkMs) % BLINK_EVERY_MS) < 900;
  for (int i = 0; i < 4; i++) {
    const bool sel = i == _moSel;
    if (i == 3) {
      card(d, i, "Bus", "all", sel);
      TunerGfx::drawIcon(d, TunerGfx::IC_CAN, 3 * 32 + 15, 38, 8);
    } else {
      char lab[4], st[10];
      snprintf(lab, sizeof(lab), "M%d", i + 1);
      slotStatus(st, sizeof(st), i);
      card(d, i, lab, st, sel);
      const int id = Can::slotAssignedId(i);
      const bool here = Can::devicePresent(id);
      motorGlyph(d, i * 32 + 15, 38, here, id >= 0, sel && here && lit);
    }
    d.setDrawColor(1);
  }
}

void Tuner::motorsHeader(U8G2 &d) {
  const char *r = "";
  if (_moSel < 3) {
    const int id = Can::slotAssignedId(_moSel);
    r = id < 0 ? "free" : Can::devicePresent(id) ? "blinking" : "off bus";
  } else r = "list + check";
  gfxHeader(d, "Motors", r);
}

#endif // MOTOR_BUS_CAN
