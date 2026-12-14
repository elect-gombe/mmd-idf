/*
 * HUD drawn into the band buffers: fps and animation time (3x5 digits) and a frame-rate history graph
 * (30..80 fps), all in one box at the top right (kBoxX.., rows 0..kBoxY1-1). Drawn band by band, clipped
 * to each band's rows. mask_z() fills the box's z with the nearest value right after the band's clear, so
 * neither the model nor the floor is drawn there: the box only changes where the HUD changes, and the
 * band presenter sends it as a rectangle of its own (set_zone) without stretching the model's.
 * The graph sweeps like an oscilloscope: each frame writes one column at a cursor that steps right and
 * wraps, with a gap column after it, so only two columns change per frame (a scrolling graph changes
 * every column, and the band presenter then sends the whole graph every frame).
 */
#pragma once
#include <stdint.h>
#include "core/config.hpp"

namespace mmd {

class Hud {
public:
  static constexpr int kGraphH = 76, kGraphY = 1, kGraphW = 50, kGraphRight = 52;   /* x = width - kGraphRight */
  static constexpr int kHist = kGraphW - 2;   /* one value per inner column */
  static constexpr int kBoxX = cfg::kWidth - 80, kBoxY1 = 2 * cfg::kBandLines;   /* the HUD's box (whole bands) */
  static constexpr int kTextX = kBoxX + 4;
  /* z of the band at screen row y0: the box's part set to 0 (every triangle and the floor fail the test) */
  static void mask_z(uint16_t *z, int y0, int nlines);
  void frame_done(int64_t end_us);   /* one entry of the history per frame */
  float fps = 0.f;                   /* displayed value (set once a second) */
  /* buf: band buffer whose first row is screen row y0, nlines rows */
  void draw(uint16_t *buf, int y0, int nlines, float anim_time_s) const;
  bool covers(int y0) const { return y0 < kBoxY1; }

private:
  void px(uint16_t *buf, int x, int y, uint16_t c) const;
  void graph(uint16_t *buf, int x, int y) const;
  void text(uint16_t *buf, int x, int y, const char *t, bool wide_dot) const;
  uint16_t hist_[kHist] = {};   /* fps * 10 */
  int pos_ = 0;
  int64_t last_us_ = 0;
  mutable int r0_ = 0, r1_ = 0;  /* rows of the band being drawn */
};

/* "%.1f" without printf (snprintf's float formatting cost ~0.1 ms per frame on core 0) */
int fmt1(char *out, float v);

}  // namespace mmd
