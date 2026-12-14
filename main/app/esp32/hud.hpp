/*
 * HUD: fps and animation time (3x5 digits) and a frame-rate history graph (30..80 fps), all in one 80x80
 * box at the top right of the screen. The box is not part of the band picture: mask_z() fills its z with
 * the nearest value right after each band's clear, so neither the model nor the floor is drawn there and
 * the band presenter never sends it (set_zone keeps the model's rectangles left of it). The HUD sends its
 * own pixels instead, from a small buffer of its own, appended to band 0's rectangles:
 *   init_box()  the whole box once, into a scratch buffer, before the first frame
 *   dirty()     each frame only what changed: the graph's two columns at the cursor and, when the text
 *               changed, the text's 24x12 block (at most 440 pixels)
 * The graph sweeps like an oscilloscope: each frame writes one column at a cursor that steps right and
 * wraps, with a gap column after it, so only two columns change per frame.
 */
#pragma once
#include <stdint.h>
#include "core/config.hpp"
#include "platform/esp32/lcd_ili9341.h"

namespace mmd {

class Hud {
public:
  static constexpr int kGraphH = 76, kGraphY = 1, kGraphW = 50, kGraphRight = 52;   /* x = width - kGraphRight */
  static constexpr int kHist = kGraphW - 2;   /* one value per inner column */
  static constexpr int kBoxX = cfg::kWidth - 80, kBoxY1 = 2 * cfg::kBandLines;   /* the HUD's box (whole bands) */
  static constexpr int kTextX = kBoxX + 4, kTextY = 2, kTextW = 24, kTextH = 12;
  static constexpr int kMaxRects = 3;          /* dirty(): two graph columns and the text */
  /* z of the band at screen row y0: the box's part set to 0 (every triangle and the floor fail the test) */
  static void mask_z(uint16_t *z, int y0, int nlines);
  void frame_done(int64_t end_us);   /* one entry of the history per frame */
  float fps = 0.f;                   /* displayed value (set once a second) */
  /* the whole box (80 x kBoxY1, packed) into buf, as one rectangle */
  void init_box(uint16_t *buf, lcd_rect_t *rc, float anim_time_s);
  /* the changed parts as rectangles over the HUD's own buffer; first waits until its previous send is
     done (long since, in practice). Returns the count; adds their bytes to *bytes. */
  int dirty(lcd_rect_t *rc, float anim_time_s, int64_t *bytes);
  void sent(uint32_t seq) { seq_ = seq; }   /* lcd_queued_seq() after the band that carried dirty()'s rects */

private:
  uint16_t gpix(int gx, int gy) const;      /* the graph's pixel (gx 0..kGraphW-1, gy 0..kGraphH-1) */
  void px(int x, int y, uint16_t c) const;  /* into the canvas */
  void text(int x, int y, const char *t, bool wide_dot) const;
  void texts(float anim_time_s, char *a, char *b) const;
  void canvas(uint16_t *p, int x0, int y0, int w, int h) const { cp_ = p; cx_ = x0; cy_ = y0; cw_ = w; ch_ = h; }
  uint16_t hist_[kHist] = {};   /* fps * 10 */
  int pos_ = 0, sent_pos_ = -1;
  int64_t last_us_ = 0;
  char sent_a_[16] = {}, sent_b_[16] = {};
  uint32_t seq_ = 0;
  mutable uint16_t *cp_ = nullptr;
  mutable int cx_ = 0, cy_ = 0, cw_ = 0, ch_ = 0;
  alignas(16) uint16_t buf_[kTextW * kTextH + 2 * kGraphH];   /* DMA source of dirty()'s rectangles */
};

/* "%.1f" without printf (snprintf's float formatting cost ~0.1 ms per frame on core 0) */
int fmt1(char *out, float v);

}  // namespace mmd
