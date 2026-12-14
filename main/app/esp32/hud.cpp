#include "hud.hpp"
#include <string.h>
#include "core/config.hpp"

namespace mmd {

namespace {
constexpr int W = cfg::kWidth;
constexpr uint8_t kFont3x5[10][5] = {{7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7}, {7, 1, 7, 1, 7}, {5, 5, 7, 1, 1},
                                     {7, 4, 7, 1, 7}, {7, 4, 7, 5, 7}, {7, 1, 1, 1, 1}, {7, 5, 7, 5, 7}, {7, 5, 7, 1, 7}};
constexpr int kLo = 30, kHi = 80;   /* graph range (fps) */
constexpr uint16_t kWhite = to_lcd(0xFFFF), kGreen = to_lcd(0x07E0), kGrey = to_lcd(0x7BEF), kBg = cfg::kBackground;
constexpr int kGX = W - Hud::kGraphRight;   /* graph's left column on the screen */
}  // namespace

int fmt1(char *t, float v) {
  int d = (int)(v * 10.f + 0.5f);
  if (d < 0) d = 0;
  if (d > 9999999) d = 9999999;
  char r[12];
  int k = 0;
  r[k++] = '0' + d % 10; r[k++] = '.'; d /= 10;
  do { r[k++] = '0' + d % 10; d /= 10; } while (d);
  for (int i = 0; i < k; i++) t[i] = r[k - 1 - i];
  t[k] = 0;
  return k;
}

void Hud::frame_done(int64_t end_us) {
  if (last_us_) {
    const float f = 1e6f / (float)(end_us - last_us_);
    int v = (int)(f * 10.0f);
    if (v < 0) v = 0;
    if (v > kHi * 10) v = kHi * 10;
    hist_[pos_] = (uint16_t)v;
    pos_ = (pos_ + 1) % kHist;
  }
  last_us_ = end_us;
}

void Hud::mask_z(uint16_t *z, int y0, int nlines) {
  const int a = y0, b = y0 + nlines < kBoxY1 ? y0 + nlines : kBoxY1;
  for (int y = a; y < b; y++) for (int x = kBoxX; x < W; x++) z[(y - y0) * W + x] = 0;
}

void Hud::px(int x, int y, uint16_t c) const {
  x -= cx_; y -= cy_;
  if (x >= 0 && x < cw_ && y >= 0 && y < ch_) cp_[y * cw_ + x] = c;
}

void Hud::text(int x, int y, const char *t, bool wide_dot) const {
  for (const char *p = t; *p; p++) {
    if (*p == '.') { px(x + (wide_dot ? 1 : 0), y + (wide_dot ? 5 : 4), kWhite); x += wide_dot ? 4 : 2; continue; }
    const int d = *p - '0';
    if (d < 0 || d > 9) { x += 4; continue; }
    for (int sy = 0; sy < 5; sy++)
      for (int sx = 0; sx < 3; sx++) if (kFont3x5[d][sy] & (4 >> sx)) px(x + sx, y + sy, kWhite);
    x += 4;
  }
}

void Hud::texts(float anim_time_s, char *a, char *b) const {
  fmt1(a, fps);
  const int n = fmt1(b, anim_time_s);
  b[n] = 's'; b[n + 1] = 0;
}

/* column gx shows hist_[gx - 1]; the cursor's column (next to write) stays empty. Bars, then the 40 / 50 /
   60 / 70 fps grid lines over them, then the grid labels. */
uint16_t Hud::gpix(int gx, int gy) const {
  constexpr int H = kGraphH;
  if (gy == 0 || gy == H - 1 || gx == 0 || gx == kGraphW - 1) return kWhite;
  uint16_t c = kBg;
  if (gx - 1 != pos_) {
    const float fv = hist_[gx - 1] / 10.0f;
    int h = (int)((fv - kLo) * (H - 3) / (float)(kHi - kLo));
    if (h < 0) h = 0;
    if (h > H - 3) h = H - 3;
    if (gy >= H - 1 - h && gy <= H - 2) c = kGreen;
  }
  for (int g = 0; g < 4; g++) {
    const int gv = 40 + g * 10, gh = (int)((gv - kLo) * (H - 3) / (float)(kHi - kLo));
    if (gh < 0 || gh > H - 3) continue;
    const int yy = H - 2 - gh;
    if (gy == yy) c = kGrey;
    const int sy = gy - (yy - 6);
    if (sy >= 0 && sy < 5) {
      const int d0 = gv / 10, d1 = gv % 10;
      if (gx >= 2 && gx < 5 && (kFont3x5[d0][sy] & (4 >> (gx - 2)))) c = kGrey;
      if (gx >= 6 && gx < 9 && (kFont3x5[d1][sy] & (4 >> (gx - 6)))) c = kGrey;
    }
  }
  return c;
}

void Hud::init_box(uint16_t *buf, lcd_rect_t *rc, float anim_time_s) {
  const int bw = W - kBoxX;
  for (int i = 0; i < bw * kBoxY1; i++) buf[i] = kBg;
  canvas(buf, kBoxX, 0, bw, kBoxY1);
  char a[16], b[16];
  texts(anim_time_s, a, b);
  text(kTextX, kTextY, a, true);
  text(kTextX, kTextY + 7, b, false);
  strcpy(sent_a_, a); strcpy(sent_b_, b);
  for (int gy = 0; gy < kGraphH; gy++)
    for (int gx = 0; gx < kGraphW; gx++) px(kGX + gx, kGraphY + gy, gpix(gx, gy));
  sent_pos_ = pos_;
  rc->x0 = kBoxX; rc->x1 = W - 1; rc->y = 0; rc->rows = kBoxY1; rc->px = buf;
}

int Hud::dirty(lcd_rect_t *rc, float anim_time_s, int64_t *bytes) {
  while ((int32_t)(lcd_done_seq - seq_) < 0) {}   /* buf_ still being sent */
  int n = 0;
  uint16_t *p = buf_;
  char a[16], b[16];
  texts(anim_time_s, a, b);
  if (strcmp(a, sent_a_) || strcmp(b, sent_b_)) {
    for (int i = 0; i < kTextW * kTextH; i++) p[i] = kBg;
    canvas(p, kTextX, kTextY, kTextW, kTextH);
    text(kTextX, kTextY, a, true);
    text(kTextX, kTextY + 7, b, false);
    strcpy(sent_a_, a); strcpy(sent_b_, b);
    rc[n].x0 = kTextX; rc[n].x1 = kTextX + kTextW - 1; rc[n].y = kTextY; rc[n].rows = kTextH; rc[n].px = p; n++;
    p += kTextW * kTextH;
  }
  if (pos_ != sent_pos_) {
    /* the column that got the newest value (the old cursor) and the new cursor's empty column */
    const int cols[2] = {(pos_ + kHist - 1) % kHist + 1, pos_ + 1};
    for (int c : cols) {
      for (int gy = 0; gy < kGraphH; gy++) p[gy] = gpix(c, gy);
      rc[n].x0 = rc[n].x1 = kGX + c; rc[n].y = kGraphY; rc[n].rows = kGraphH; rc[n].px = p; n++;
      p += kGraphH;
    }
    sent_pos_ = pos_;
  }
  for (int i = 0; i < n; i++) *bytes += (int64_t)(rc[i].x1 - rc[i].x0 + 1) * rc[i].rows * 2;
  return n;
}

}  // namespace mmd
