#include "hud.hpp"
#include "core/config.hpp"

namespace mmd {

namespace {
constexpr int W = cfg::kWidth;
constexpr uint8_t kFont3x5[10][5] = {{7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7}, {7, 1, 7, 1, 7}, {5, 5, 7, 1, 1},
                                     {7, 4, 7, 1, 7}, {7, 4, 7, 5, 7}, {7, 1, 1, 1, 1}, {7, 5, 7, 5, 7}, {7, 5, 7, 1, 7}};
constexpr int kLo = 30, kHi = 80;   /* graph range (fps) */
constexpr uint16_t kWhite = to_lcd(0xFFFF), kGreen = to_lcd(0x07E0), kGrey = to_lcd(0x7BEF);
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

void Hud::px(uint16_t *buf, int x, int y, uint16_t c) const {
  if (y >= r0_ && y < r1_) buf[(y - r0_) * W + x] = c;
}

void Hud::text(uint16_t *buf, int x, int y, const char *t, bool wide_dot) const {
  for (const char *p = t; *p; p++) {
    if (*p == '.') { px(buf, x + (wide_dot ? 1 : 0), y + (wide_dot ? 5 : 4), kWhite); x += wide_dot ? 4 : 2; continue; }
    const int d = *p - '0';
    if (d < 0 || d > 9) { x += 4; continue; }
    for (int sy = 0; sy < 5; sy++)
      for (int sx = 0; sx < 3; sx++) if (kFont3x5[d][sy] & (4 >> sx)) px(buf, x + sx, y + sy, kWhite);
    x += 4;
  }
}

/* only this band's rows: border and bars are vertical runs clipped once, not every pixel tested */
void Hud::graph(uint16_t *buf, int x, int y) const {
  const int H = kGraphH, r0 = r0_, r1 = r1_;
  if (y + H <= r0 || y >= r1) return;
  if (y >= r0 && y < r1) for (int i = 0; i < 50; i++) buf[(y - r0) * W + x + i] = kWhite;
  if (y + H - 1 >= r0 && y + H - 1 < r1) for (int i = 0; i < 50; i++) buf[(y + H - 1 - r0) * W + x + i] = kWhite;
  for (int Y = (y > r0 ? y : r0), yb = (y + H - 1 < r1 - 1 ? y + H - 1 : r1 - 1); Y <= yb; Y++) {
    buf[(Y - r0) * W + x] = kWhite;
    buf[(Y - r0) * W + x + 49] = kWhite;
  }
  for (int i = 1; i < 49; i++) {   /* column i shows hist_[i - 1]; the cursor's column (next to write) stays empty */
    if (i - 1 == pos_) continue;
    const float fv = hist_[i - 1] / 10.0f;
    int h = (int)((fv - kLo) * (H - 3) / (float)(kHi - kLo));
    if (h < 0) h = 0;
    if (h > H - 3) h = H - 3;
    int ta = y + H - 1 - h, tb = y + H - 2;
    if (ta < r0) ta = r0;
    if (tb > r1 - 1) tb = r1 - 1;
    for (int Y = ta; Y <= tb; Y++) buf[(Y - r0) * W + x + i] = kGreen;
  }
  for (int g = 0; g < 4; g++) {   /* 40 / 50 / 60 / 70 fps grid lines with labels */
    const int gv = 40 + g * 10, gh = (int)((gv - kLo) * (H - 3) / (float)(kHi - kLo));
    if (gh < 0 || gh > H - 3) continue;
    const int yy = y + H - 2 - gh;
    if (yy >= r0 && yy < r1) for (int i = 1; i < 49; i++) buf[(yy - r0) * W + x + i] = kGrey;
    const int d0 = gv / 10, d1 = gv % 10;
    for (int sy = 0; sy < 5; sy++)
      for (int sx = 0; sx < 3; sx++) {
        if (kFont3x5[d0][sy] & (4 >> sx)) px(buf, x + 2 + sx, yy - 6 + sy, kGrey);
        if (kFont3x5[d1][sy] & (4 >> sx)) px(buf, x + 6 + sx, yy - 6 + sy, kGrey);
      }
  }
}

void Hud::mask_z(uint16_t *z, int y0, int nlines) {
  const int a = y0, b = y0 + nlines < kBoxY1 ? y0 + nlines : kBoxY1;
  for (int y = a; y < b; y++) for (int x = kBoxX; x < W; x++) z[(y - y0) * W + x] = 0;
}

void Hud::draw(uint16_t *buf, int y0, int nlines, float anim_time_s) const {
  r0_ = y0; r1_ = y0 + nlines;
  char t[16];
  fmt1(t, fps);
  text(buf, kTextX, 2, t, true);
  const int n = fmt1(t, anim_time_s);
  t[n] = 's'; t[n + 1] = 0;
  text(buf, kTextX, 9, t, false);
  graph(buf, W - kGraphRight, kGraphY);
}

}  // namespace mmd
