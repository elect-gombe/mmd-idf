/* host: what the bands under the HUD send (BandPresenter + Hud, device defaults, pool packing), and
   whether the rectangles rebuild the picture: every sent rectangle (the bands' and the HUD's own) is
   copied into a simulated LCD, which must equal the drawn frame with the HUD's box on top (with
   BBOX_DEBUG=0; the debug columns differ on purpose).
     hud_split_check START_S FRAMES [PPMDIR]          frame times vary like the device's (55..75 fps) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include "host/frame.hpp"
#include "app/esp32/band_presenter.hpp"
#include "app/esp32/hud.hpp"
using namespace mmd;
extern "C" volatile uint32_t lcd_done_seq;
volatile uint32_t lcd_done_seq = 0;
static void ppm(const char *path, const uint16_t *fb, int W, int rows) {
  FILE *f = fopen(path, "wb");
  fprintf(f, "P6\n%d %d\n255\n", W, rows);
  for (int i = 0; i < W * rows; i++) {
    const uint16_t c = to_lcd(fb[i]);
    const uint8_t p[3] = {(uint8_t)(((c >> 11) & 31) * 255 / 31), (uint8_t)(((c >> 5) & 63) * 255 / 63), (uint8_t)((c & 31) * 255 / 31)};
    fwrite(p, 1, 3, f);
  }
  fclose(f);
}
int main(int argc, char **argv) {
  const float start = argc > 1 ? atof(argv[1]) : 20.f;
  const int frames = argc > 2 ? atoi(argv[2]) : 300;
  const char *dir = argc > 3 ? argv[3] : nullptr;
  const int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines, NB = cfg::kBands;
  Workers workers(1);
  static HostFrame frame(workers);
  if (!frame.init(start, true)) { fprintf(stderr, "init failed\n"); return 1; }
  std::vector<uint16_t> fb(W * H), want(W * H), lcd(W * H, 0), buf(W * N);
  static BandPresenter pr;
  pr.init(buf.data());
  pr.set_compact(true);
  pr.set_zone(0, Hud::kBoxY1, Hud::kBoxX);
  static Hud hud;
  const int BW = W - Hud::kBoxX;
  std::vector<uint16_t> box(BW * Hud::kBoxY1);
  auto apply = [&](const lcd_rect_t *rc, int nr) {
    for (int i = 0; i < nr; i++) {
      const int w = rc[i].x1 - rc[i].x0 + 1;
      for (int k = 0; k < rc[i].rows; k++) memcpy(&lcd[(rc[i].y + k) * W + rc[i].x0], rc[i].px + k * w, w * 2);
    }
  };
  { lcd_rect_t r; hud.init_box(box.data(), &r, start); apply(&r, 1); }
  double hudb = 0;
  constexpr int MR = BandPresenter::kMaxRects;
  double per[16] = {0}, total = 0, rects = 0;
  long bad = 0, badframes = 0;
  int64_t t_us = 0;
  float anim_t = start;
  for (int f = 0; f < frames; f++) {
    const int ft = 14000 + (int)(2500 * sinf(f * 0.37f)) + (f % 7 == 0 ? 4000 : 0);   /* 55..75 fps, a slow frame now and then */
    frame.render(fb.data(), ft / 1e6f);
    anim_t += ft / 1e6f;
    t_us += ft;
    hud.frame_done(t_us);
    if (f % 70 == 0) hud.fps = 1e6f / ft;
    for (int b = 0; b < NB; b++) {
      memcpy(buf.data(), fb.data() + b * N * W, W * N * 2);
      /* the device masks the box's z after the clear: no model or floor there, the clear colour stays */
      for (int y = b * N; y < b * N + N && y < Hud::kBoxY1; y++)
        for (int x = Hud::kBoxX; x < W; x++) buf[(y - b * N) * W + x] = cfg::kBackground;
      memcpy(want.data() + b * N * W, buf.data(), W * N * 2);
      pr.scan(buf.data(), b, 0, BandPresenter::kSubs);
      lcd_rect_t rc[MR];
      int64_t bytes = 0;
      const int nr = pr.plan(b, buf.data(), rc);
      pr.pack(b, buf.data(), rc, nr, &bytes);
      int nh = 0;
      int64_t hb = 0;
      if (b == 0) { nh = hud.dirty(rc + nr, anim_t, &hb); bytes += hb; }
      apply(rc, nr + nh);
      if (f >= 2) { per[b] += bytes; total += bytes; rects += nr + nh; hudb += hb; }
    }
    { /* the frame as drawn, with the whole HUD box on top */
      Hud h2 = hud; lcd_rect_t r; h2.init_box(box.data(), &r, anim_t);
      for (int y = 0; y < Hud::kBoxY1; y++) memcpy(&want[y * W + Hud::kBoxX], &box[y * BW], BW * 2);
    }
    if (f >= 2) { long n = 0; for (int i = 0; i < W * H; i++) n += lcd[i] != want[i]; bad += n; badframes += n > 0; }
    if (dir && (f == frames - 1 || f % 50 == 49)) { char p[256]; snprintf(p, sizeof p, "%s/lcd_%04d.ppm", dir, f); ppm(p, lcd.data(), W, 2 * N); }
  }
  const int n = frames - 2;
  printf("frames %d from %.0f s, BBOX_DEBUG=%d: per frame %.2f KB, band1 %.2f KB (HUD %.2f), band2 %.2f KB, rects/frame %.1f, LCD != drawn: %ld px in %ld frames\n",
         n, start, BBOX_DEBUG, total / 1000 / n, per[0] / 1000 / n, hudb / 1000 / n, per[1] / 1000 / n, rects / n, bad, badframes);
  workers.stop();
  return 0;
}
