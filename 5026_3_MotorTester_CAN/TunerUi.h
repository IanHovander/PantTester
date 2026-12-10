#ifndef TUNER_UI_H
#define TUNER_UI_H

// Drawing helpers shared by the Tuner pages (Tuner.cpp, TunerGuide.cpp).
#include <U8g2lib.h>
#include <math.h>

namespace TunerUi {

// Layout (128x64 two-color module: rows 0-15 yellow, 16-63 blue).
constexpr int ROWS = 4, ROW_H = 12, LIST_Y = 16, TEXT_R = 125;

inline void drawRight(U8G2 &d, int xRight, int y, const char *s) {
  d.drawStr(xRight - d.getStrWidth(s), y, s);
}

// Selected-cell background over x0..x1; returns the text baseline.
inline int cell(U8G2 &d, int row, int x0, int x1, bool sel) {
  const int top = LIST_Y + row * ROW_H;
  if (sel) { d.setDrawColor(1); d.drawBox(x0, top, x1 - x0, ROW_H); }
  d.setDrawColor(sel ? 0 : 1);
  return top + 9;
}

// A row split into n equal cells; sel = selected cell (-1 none). Labels centered.
inline void cells(U8G2 &d, int row, const char *const *labels, int n, int sel, bool rowSel) {
  const int w = 128 / n;
  for (int i = 0; i < n; i++) {
    const int x0 = i * w + (i ? 1 : 0), x1 = (i == n - 1) ? 128 : (i + 1) * w - 1;
    const int y = cell(d, row, x0, x1, rowSel && i == sel);
    d.drawStr((x0 + x1 - d.getStrWidth(labels[i])) / 2, y, labels[i]);
  }
  d.setDrawColor(1);
  if (rowSel) d.drawFrame(0, LIST_Y + row * ROW_H, 128, ROW_H);
}

// Label left, value right; "< value >" when selected and editable.
inline void valueRow(U8G2 &d, int row, const char *label, const char *value, bool sel, bool editable) {
  const int y = cell(d, row, 0, 128, sel);
  d.drawStr(2, y, label);
  if (sel && editable) {
    char b[32];
    snprintf(b, sizeof(b), "< %s >", value);
    drawRight(d, TEXT_R, y, b);
  } else {
    drawRight(d, TEXT_R, y, value);
  }
  d.setDrawColor(1);
}

// Plain text line in the blue band (not selectable).
inline void textRow(U8G2 &d, int row, const char *s) {
  d.setDrawColor(1);
  d.drawStr(2, LIST_Y + row * ROW_H + 9, s);
}

// "+1.23" with fewer decimals as the number grows (fits the header).
inline void fmtNum(char *b, size_t n, float v) {
  float a = fabsf(v);
  snprintf(b, n, a < 10 ? "%+.2f" : a < 1000 ? "%+.1f" : "%+.0f", v);
}

// "%g"-like but short: 0.0123 -> "0.0123", 25 -> "25", 2.5 -> "2.5".
inline void fmtShort(char *b, size_t n, float v) { snprintf(b, n, "%.3g", v); }

// Value lists for left/right editing.
constexpr float LIMITS[] = {1, 2, 3, 4, 5, 6, 8, 10, 12, 16};   // 16 = no limit (factory)
constexpr int LIMITS_N = sizeof(LIMITS) / sizeof(LIMITS[0]);
constexpr float RATIOS[] = {1, 1.5f, 2, 2.5f, 3, 4, 5, 6, 7, 8, 9, 10, 12, 15, 16, 20, 25, 27, 30,
                            36, 40, 45, 48, 50, 60, 64, 75, 80, 100, 125, 150, 200};
constexpr int RATIOS_N = sizeof(RATIOS) / sizeof(RATIOS[0]);

// Next value in a list from v (nearest entry, then dir steps), clamped.
inline float listStep(const float *list, int n, float v, int dir) {
  int best = 0;
  for (int i = 1; i < n; i++) if (fabsf(list[i] - v) < fabsf(list[best] - v)) best = i;
  int i = best + dir;
  if (i < 0) i = 0;
  if (i >= n) i = n - 1;
  return list[i];
}

inline void fmtLimit(char *b, size_t n, float v) {
  if (v >= 15.9f) snprintf(b, n, "none"); else snprintf(b, n, "+/-%g V", v);
}

} // namespace TunerUi

#endif
