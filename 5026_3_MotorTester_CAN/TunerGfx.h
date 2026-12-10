#ifndef TUNER_GFX_H
#define TUNER_GFX_H

// ============================================================================
// Tuner graphics: vector icons that scale smoothly (so the carousel can shrink
// them as they turn away) and the 3D icon carousel itself.
//
// Two-color module: rows 0-15 are yellow, 16-63 blue. Nothing may straddle
// row 15/16: callers set a clip window per band (headerClip / bodyClip).
//
// Icons are drawn in a unit box (-1..1, y down) scaled to a half-size `s` in
// pixels around (cx, cy). Lines are 2 px wide from s >= 11.
// ============================================================================

#include <U8g2lib.h>
#include <math.h>

namespace TunerGfx {

enum Icon : uint8_t {
  IC_DUTY = 0, IC_VOLT, IC_VEL, IC_POS, IC_SHOOTER, IC_AB, IC_SHOT,   // = Tuner::Mode order
  IC_PID, IC_AUTO, IC_SETUP, IC_CAN, IC_COUNT
};

constexpr int BAND = 16;   // first blue row

inline void headerClip(U8G2 &d) { d.setClipWindow(0, 0, 128, BAND); }
inline void bodyClip(U8G2 &d)   { d.setClipWindow(0, BAND, 128, 64); }

struct Pen {
  U8G2 &d;
  float cx, cy, s;
  bool thick;
  Pen(U8G2 &d_, float cx_, float cy_, float s_) : d(d_), cx(cx_), cy(cy_), s(s_), thick(s_ >= 11) {}
  int X(float u) const { return (int)lroundf(cx + u * s); }
  int Y(float v) const { return (int)lroundf(cy + v * s); }
  int R(float r) const { int p = (int)lroundf(r * s); return p < 1 ? 1 : p; }
  void line(float x0, float y0, float x1, float y1) const {
    int a = X(x0), b = Y(y0), c = X(x1), e = Y(y1);
    d.drawLine(a, b, c, e);
    if (thick) {   // second pixel row across the line's direction
      if (abs(c - a) >= abs(e - b)) d.drawLine(a, b + 1, c, e + 1);
      else d.drawLine(a + 1, b, c + 1, e);
    }
  }
  void poly(const float *p, int n) const { for (int i = 0; i + 1 < n; i++) line(p[2 * i], p[2 * i + 1], p[2 * i + 2], p[2 * i + 3]); }
  void circle(float x, float y, float r) const {
    int rr = R(r);
    d.drawCircle(X(x), Y(y), rr);
    if (thick && rr > 2) d.drawCircle(X(x), Y(y), rr - 1);
  }
  void disc(float x, float y, float r) const { d.drawDisc(X(x), Y(y), R(r)); }
  void tri(float x0, float y0, float x1, float y1, float x2, float y2) const {
    d.drawTriangle(X(x0), Y(y0), X(x1), Y(y1), X(x2), Y(y2));
  }
  void box(float x0, float y0, float x1, float y1) const {
    int a = X(x0), b = Y(y0), w = X(x1) - a, h = Y(y1) - b;
    d.drawBox(a, b, w < 1 ? 1 : w, h < 1 ? 1 : h);
  }
  // Arc a0..a1 (degrees, 0 = right, counter-clockwise on screen).
  void arc(float x, float y, float r, float a0, float a1) const {
    const int n = s > 10 ? 14 : 8;
    float px = 0, py = 0;
    for (int i = 0; i <= n; i++) {
      float a = (a0 + (a1 - a0) * i / n) * (float)M_PI / 180.0f;
      float qx = x + r * cosf(a), qy = y - r * sinf(a);
      if (i) line(px, py, qx, qy);
      px = qx; py = qy;
    }
  }
};

inline void drawIcon(U8G2 &d, uint8_t icon, float cx, float cy, float s) {
  Pen p(d, cx, cy, s);
  switch (icon) {
    case IC_DUTY: {   // PWM wave
      static const float w[] = {-1, .55f, -.75f, .55f, -.75f, -.55f, -.2f, -.55f, -.2f, .55f,
                                .05f, .55f, .05f, -.55f, .6f, -.55f, .6f, .55f, 1, .55f};
      p.poly(w, 10);
      p.line(-1, .85f, 1, .85f);
      break;
    }
    case IC_VOLT:     // lightning bolt
      p.tri(.3f, -1, -.6f, .15f, .1f, .15f);
      p.tri(-.1f, -.15f, .6f, -.15f, -.3f, 1);
      break;
    case IC_VEL:      // speedometer
      p.arc(0, .3f, .95f, -15, 195);
      for (int a = 0; a <= 180; a += 45) {
        float r = a * (float)M_PI / 180.0f;
        p.line(.95f * cosf(r), .3f - .95f * sinf(r), .7f * cosf(r), .3f - .7f * sinf(r));
      }
      p.line(0, .3f, .5f, -.35f);
      p.disc(0, .3f, .17f);
      break;
    case IC_POS:      // target
      p.circle(0, 0, .82f);
      p.circle(0, 0, .42f);
      p.disc(0, 0, .13f);
      p.line(-1, 0, -.6f, 0); p.line(.6f, 0, 1, 0);
      p.line(0, -1, 0, -.6f); p.line(0, .6f, 0, 1);
      break;
    case IC_SHOOTER: {  // flywheel + ball flying off it
      p.circle(-.3f, .3f, .65f);
      p.circle(-.3f, .3f, .25f);
      p.disc(.62f, -.55f, .32f);
      p.line(-.1f, -.62f, .18f, -.62f);
      p.line(-.05f, -.35f, .22f, -.35f);
      p.arc(-.3f, .3f, .85f, 60, 120);
      break;
    }
    case IC_AB:       // two flags and a double arrow
      p.line(-.75f, .5f, -.75f, -.95f);
      p.tri(-.75f, -.95f, -.2f, -.72f, -.75f, -.48f);
      p.line(.55f, .5f, .55f, -.95f);
      p.tri(.55f, -.95f, 1, -.72f, .55f, -.48f);
      p.line(-.55f, .82f, .35f, .82f);
      p.tri(-.75f, .82f, -.45f, .62f, -.45f, 1.02f);
      p.tri(.55f, .82f, .25f, .62f, .25f, 1.02f);
      break;
    case IC_SHOT: {   // ball arc into a hoop
      static const float t[] = {-.95f, .85f, -.7f, .1f, -.4f, -.4f, -.05f, -.65f, .3f, -.6f};
      for (int i = 0; i < 5; i++) p.disc(t[2 * i], t[2 * i + 1], i == 4 ? .2f : .07f);
      p.line(.35f, -.15f, 1, -.15f);
      p.line(.42f, -.15f, .55f, .45f);
      p.line(.92f, -.15f, .8f, .45f);
      p.line(.55f, .45f, .8f, .45f);
      p.line(1, -.85f, 1, .95f);
      break;
    }
    case IC_PID:      // three sliders
      for (int i = 0; i < 3; i++) {
        static const float k[3] = {-.35f, .45f, -.7f};
        float x = -.6f + .6f * i;
        p.line(x, -.95f, x, .95f);
        p.box(x - .25f, k[i] - .14f, x + .25f, k[i] + .14f);
      }
      break;
    case IC_AUTO:     // magic wand + sparkles
      p.line(-.95f, .95f, .25f, -.25f);
      p.line(-.85f, .95f, .35f, -.25f);
      p.line(.55f, -1, .55f, -.2f);
      p.line(.15f, -.6f, .95f, -.6f);
      p.line(.3f, -.85f, .8f, -.35f);
      p.line(.3f, -.35f, .8f, -.85f);
      p.disc(-.55f, -.55f, .08f);
      p.disc(.75f, .45f, .08f);
      break;
    case IC_SETUP:    // gear
      for (int t = 0; t < 8; t++) {
        float a = t * (float)M_PI / 4, c = cosf(a), n = sinf(a), w = .18f;
        p.tri(.5f * c - w * n, .5f * n + w * c, .5f * c + w * n, .5f * n - w * c, .95f * c - w * .6f * n, .95f * n + w * .6f * c);
        p.tri(.5f * c + w * n, .5f * n - w * c, .95f * c + w * .6f * n, .95f * n - w * .6f * c, .95f * c - w * .6f * n, .95f * n + w * .6f * c);
      }
      p.disc(0, 0, .62f);
      d.setDrawColor(0); p.disc(0, 0, .26f); d.setDrawColor(1);
      break;
    case IC_CAN:      // three devices on a twisted pair
      for (int i = 0; i < 3; i++) {
        float x = -.65f + .65f * i;
        p.box(x - .22f, -.85f, x + .22f, -.35f);
        p.line(x, -.35f, x, .55f);
      }
      p.line(-1, .4f, 1, .4f);
      p.line(-1, .75f, 1, .75f);
      break;
  }
}

// ---------------------------------------------------------------------------
// Carousel: items on a turning ring seen from slightly above. `pos` is the
// (animated, fractional) item at the front. Draws back to front, erasing
// behind each icon so nearer ones cover farther ones.
// ---------------------------------------------------------------------------
struct Carousel {
  float pos = 0;      // shown (animated)
  int   sel = 0;      // chosen
  int   n = 1;
  uint32_t lastMs = 0;
  const uint8_t *map = nullptr;   // ring position -> icon id (route order)
  uint32_t mark = 0;              // icon ids to mark with a "new" dot

  static float wrap(float x, int n) {   // into (-n/2, n/2]
    while (x > n * 0.5f) x -= n;
    while (x <= -n * 0.5f) x += n;
    return x;
  }
  void jump(int i) { sel = i; pos = (float)i; }
  void move(int dir) { sel = ((sel + dir) % n + n) % n; }
  bool animating() const { return fabsf(wrap(sel - pos, n)) > 0.002f; }
  void tick(uint32_t now) {
    float dt = lastMs ? (now - lastMs) / 1000.0f : 0.0f;
    lastMs = now;
    if (dt > 0.1f) dt = 0.1f;
    float diff = wrap(sel - pos, n);
    float k = 1.0f - expf(-dt / 0.07f);   // ~70 ms time constant
    pos += diff * k;
    if (fabsf(wrap(sel - pos, n)) < 0.002f) pos = (float)sel;
    pos = fmodf(pos + n, (float)n);
  }

  // Ring geometry: 36 degrees between items; front icon half-size 16 px.
  void draw(U8G2 &d, int cy = 37) const {
    struct V { float z, x, y, s; uint8_t i; } v[16];
    int m = 0;
    for (int i = 0; i < n && m < 16; i++) {
      float a = wrap(i - pos, n) * 36.0f * (float)M_PI / 180.0f;
      if (fabsf(a) > 1.3f) continue;   // front + two each side
      float z = cosf(a);
      float zz = z < 0 ? 0 : z;
      V &e = v[m++];
      e.z = z; e.i = (uint8_t)i;
      e.x = 64 + 46 * sinf(a);
      e.y = cy - 9 * (1 - z);
      e.s = 7.0f + 9.0f * zz * zz;
    }
    for (int a = 1; a < m; a++) for (int b = a; b > 0 && v[b].z < v[b - 1].z; b--) { V t = v[b]; v[b] = v[b - 1]; v[b - 1] = t; }

    // The ring's rail: a dotted ellipse behind the icons, and a floor shadow.
    d.setDrawColor(1);
    for (int k = 0; k < 64; k++) {
      float a = k * (float)M_PI / 32;
      if ((k & 1) && sinf(a) > -0.2f) continue;
      d.drawPixel((int)lroundf(64 + 47 * sinf(a)), (int)lroundf(cy + 12 - 9 * (1 - cosf(a))));
    }

    for (int k = 0; k < m; k++) {
      const V &e = v[k];
      int r = (int)ceilf(e.s) + 2;
      d.setDrawColor(0);
      d.drawBox((int)e.x - r, (int)e.y - r, 2 * r + 1, 2 * r + 1);
      d.setDrawColor(1);
      const uint8_t id = map ? map[e.i] : e.i;
      drawIcon(d, id, e.x, e.y, e.s);
      if (mark & (1UL << id)) {          // not opened yet: a dot at its top right
        const int r = e.s > 12 ? 2 : 1;
        const int mx = (int)(e.x + e.s) + 2, my = (int)(e.y - e.s) + 1;
        d.setDrawColor(0); d.drawDisc(mx, my, r + 1); d.setDrawColor(1);
        d.drawDisc(mx, my, r);
      }
    }
  }
};

// Page dots under the carousel (selected = long dash).
inline void drawDots(U8G2 &d, int n, int sel, int y = 62) {
  const int w = n * 5 + 4;
  int x = 64 - w / 2;
  for (int i = 0; i < n; i++) {
    if (i == sel) { d.drawBox(x, y - 1, 7, 2); x += 9; }
    else { d.drawPixel(x, y); x += 5; }
  }
}

} // namespace TunerGfx

#endif
