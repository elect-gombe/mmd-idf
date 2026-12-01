/*
 * HUD drawn into the band buffers: fps and animation time (3x5 digits, top centre) and a frame-rate
 * history graph (top right, 20..48 fps). Drawn band by band, clipped to each band's rows.
 */
#pragma once
#include <stdint.h>

namespace mmd {

class Hud {
public:
  static constexpr int kGraphH = 76, kHist = 50;
  void frame_done(int64_t end_us);   /* one entry of the history per frame */
  float fps = 0.f;                   /* displayed value (set once a second) */
  /* buf: band buffer whose first row is screen row y0, nlines rows */
  void draw(uint16_t *buf, int y0, int nlines, float anim_time_s) const;
  bool covers(int y0) const { return y0 < kGraphH + 2; }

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
