/* tests/band_bytes_check.sh: packed bytes per band as BandPresenter would send them (device defaults), and how many bands
   in flight a byte pool holds vs fixed W*N slots. */
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <thread>
#include <algorithm>
#include "host/frame.hpp"
#include "app/esp32/band_presenter.hpp"
using namespace mmd;
constexpr int LCD_NBUF_MAX_PACK = 12;   /* LCD_NBUF_MAX under LCD_POOL_PACK */
int main(int argc, char **argv) {
  const float start = argc > 1 ? atof(argv[1]) : 20.f;
  const int frames = argc > 2 ? atoi(argv[2]) : 600;
  const float fps = argc > 3 ? atof(argv[3]) : 71.f;
  const int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines, NB = cfg::kBands;
  Workers workers(1);
  static HostFrame frame(workers);
  if (!frame.init(start, true)) { fprintf(stderr, "init failed\n"); return 1; }
  std::vector<uint16_t> fb(W * H), buf(W * N);
  static BandPresenter pr;
  pr.init(buf.data());
  std::vector<int> seq;   /* packed bytes per sent band, in send order */
  std::vector<double> perband(NB, 0);
  int64_t total = 0;
  for (int f = 0; f < frames; f++) {
    frame.render(fb.data(), 1.f / fps);
    for (int b = 0; b < NB; b++) {
      memcpy(buf.data(), fb.data() + b * N * W, W * N * 2);
      pr.scan(buf.data(), b, 0, BandPresenter::kSubs);
      lcd_rect_t rc[BandPresenter::kSubs];
      int64_t bytes = 0;
      pr.build(b, buf.data(), rc, &bytes);
      if (f >= 2) { seq.push_back((int)bytes); perband[b] += bytes; total += bytes; }
    }
  }
  const int n = frames - 2, full = W * N * 2;
  printf("frames %d (%.0f fps, from %.0f s), band %dx%d = %d B, BBOX_DEBUG=%d\n", n, fps, start, W, N, full, BBOX_DEBUG);
  printf("per frame %.1f KB of %.1f KB (%.0f%%)\n", total / 1024.0 / n, NB * full / 1024.0, 100.0 * total / n / (NB * full));
  printf("per band avg KB:");
  for (int b = 0; b < NB; b++) printf(" %.1f", perband[b] / 1024.0 / n);
  printf("\n");
  std::vector<int> s = seq; std::sort(s.begin(), s.end());
  printf("band bytes p10 %d p50 %d p90 %d max %d\n", s[s.size() / 10], s[s.size() / 2], s[s.size() * 9 / 10], s.back());
  /* pool of P bytes: one full W*N area reserved for the band being drawn; the bands before it stay in
     flight while their packed bytes fit in the rest. fixed slots: P / full - 1 bands. */
  for (int k = 3; k <= 8; k++) {
    const int P = k * full, room = P - full;
    double sum = 0; int mn = 1 << 30;
    for (size_t i = 64; i < seq.size(); i++) {
      int used = 0, c = 0;
      for (size_t j = i; j-- > 0;) { if (used + seq[j] > room) break; used += seq[j]; c++; if (c >= LCD_NBUF_MAX_PACK) break; }
      sum += c; mn = std::min(mn, c);
    }
    printf("pool %d KB: fixed buffers %d in flight, packed avg %.2f min %d (at most 12)\n", P / 1024, k - 1, sum / (seq.size() - 64), mn);
  }
  workers.stop();
  return 0;
}
