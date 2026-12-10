#include "DebugConfig.h"
#if MOTOR_BUS_CAN

// ============================================================================
// QR codes: a double click on any Tuner page shows that page's code; a click
// or long press goes back.
//
// Each page links to a team5026.com/go/<xx> short link, so a link can be
// re-pointed later (MediaWiki:T5026-go-links) without reflashing. The whole
// code must sit in the blue band (rows 16-63, never across the yellow/blue
// edge): at 2 px per module plus a 1-module quiet zone only version 1 (21 x 21)
// fits, and that holds 25 characters in capitals ("alphanumeric" mode, ECC L):
// HTTP://TEAM5026.COM/GO/ + a 2-letter code. Needs the server's /go/ rule to
// ignore case ([NC]): checked 12-09, /GO/ in capitals is a 404 until then.
// Numbers for robot code go out over USB instead (laptop export).
// ============================================================================

#include "Tuner.h"
#include "TunerUi.h"
#include <qrcode.h>
#include <ctype.h>
#include <string.h>

using namespace TunerUi;

namespace {
  constexpr int QR_MAX = 29;
  uint8_t  s_bits[(QR_MAX * QR_MAX + 7) / 8];
  int      s_size = 0;

  void grab(esp_qrcode_handle_t q) {          // esp_qrcode_generate's callback
    s_size = esp_qrcode_get_size(q);
    if (s_size > QR_MAX) { s_size = 0; return; }
    memset(s_bits, 0, sizeof(s_bits));
    for (int y = 0; y < s_size; y++)
      for (int x = 0; x < s_size; x++)
        if (esp_qrcode_get_module(q, x, y)) { int i = y * s_size + x; s_bits[i >> 3] |= 1 << (i & 7); }
  }
  bool module(int x, int y) { int i = y * s_size + x; return s_bits[i >> 3] & (1 << (i & 7)); }

  bool encode(const char *text, int maxVersion) {
    esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
    cfg.display_func = grab;
    cfg.max_qrcode_version = maxVersion;
    cfg.qrcode_ecc_level = ESP_QRCODE_ECC_LOW;
    s_size = 0;
    return esp_qrcode_generate(&cfg, text) == ESP_OK && s_size > 0;
  }

  struct Link { const char *slug, *l1, *l2; };
}

bool Tuner::qrPrepare(const char *slug) {
  char text[32];
  snprintf(text, sizeof(text), "HTTP://TEAM5026.COM/GO/%s", slug);
  return encode(text, 1) && s_size == 21;
}

// The prepared code on a lit square (dark modules, 1-module lit quiet zone),
// 2 px per module, centered in the blue band.
void Tuner::drawQrCode(U8G2 &d, int x0) {
  const int px = 2, side = (s_size + 2) * px;     // 46
  const int y0 = 16 + (48 - side) / 2;            // rows 17..62
  d.setDrawColor(1);
  d.drawBox(x0, y0, side, side);
  d.setDrawColor(0);
  for (int y = 0; y < s_size; y++)
    for (int x = 0; x < s_size; x++)
      if (module(x, y)) d.drawBox(x0 + (x + 1) * px, y0 + (y + 1) * px, px, px);
  d.setDrawColor(1);
}

void Tuner::openQr() {
  if (_page == QR) return;
  _running = false;
  Link k = {"TU", "Tuner", "how to use"};
  switch (_page) {
    case GAINS:  k = {"PI", "PID gains", "what each does"}; break;
    case BUS:
    case MOTORS: k = {"CA", "CAN bus", "debugging"}; break;
    case DEVICE: k = {"ID", "CAN IDs", "Kraken IDs"}; break;
    case SETUP:
    case GUIDE:  k = {"CL", "Calibrate", "mechanisms"}; break;
    case SHOOT:  k = {"SH", "Shooter", "tuning"}; break;
    case ABPAGE:
    case PTS:    k = {"AB", "Points", "Motion Magic"}; break;
    case AUTO:   k = {"AT", "Auto-tune", "how it works"}; break;
    case SHOTP:  k = {"SP", "Shot", "profiles"}; break;
    case ROBOT:  k = {"RB", "Robot CAN", "check"}; break;
    default: break;
  }
  // 25 characters max: a version-1 code (21 modules) is the only size that
  // fits the 48-row blue band at 2 px per module with its quiet zone.
  snprintf(_qrL1, sizeof(_qrL1), "%s", k.l1);
  snprintf(_qrL2, sizeof(_qrL2), "%s", k.l2);
  if (!qrPrepare(k.slug)) { message("QR too long"); return; }
  _qrBack = _page;
  _page = QR;
}

void Tuner::stepQr() {
  _running = false;
  if (_click) _page = _qrBack;
}

// Header (yellow): "Scan: <page>". Body (blue): the code on a lit square
// (dark modules, 1-module lit quiet zone) at the left, text on the right.
// Every part stays inside one color band.
void Tuner::drawQr(U8G2 &d) {
  d.setDrawColor(1);
  char b[24];
  snprintf(b, sizeof(b), "Scan: %s", _qrL1);
  d.drawStr(2, 11, b);
  const int x0 = 2, side = (s_size + 2) * 2;
  drawQrCode(d, x0);
  const int tx = x0 + side + 6;
  d.drawStr(tx, 30, _qrL2);
  d.drawStr(tx, 48, "click: back");
}

#endif // MOTOR_BUS_CAN
