/*
 * Host (Linux / macOS) front end of the portable core: renders frames to PPM and benchmarks the stages.
 * Runs exactly the code the ESP32 build runs for animation and rendering (core/), with std::thread
 * helpers in place of the second core.
 *
 *   mmd_host render OUTDIR START_S [FRAMES] [-j PARTS]   frames as OUTDIR/frame_NNNN.ppm
 *   mmd_host bench START_S FRAMES [-j PARTS]             ms per frame and stage
 *
 * The frame is built the way the device builds it (host/frame.hpp, shared with the browser build). Fixed
 * 1/30 s steps make the output deterministic for tools/regress.py.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>
#include <vector>
#include "frame.hpp"

using namespace mmd;

namespace {
constexpr int W = HostFrame::W, H = HostFrame::H;

void write_ppm(const char *path, const uint16_t *fb) {
  FILE *f = fopen(path, "wb");
  if (!f) { perror(path); exit(1); }
  fprintf(f, "P6\n%d %d\n255\n", W, H);
  std::vector<uint8_t> row(W * 3);
  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      const uint16_t c = to_lcd(fb[y * W + x]);   /* draw-buffer order -> RGB565 */
      row[x * 3 + 0] = (uint8_t)(((c >> 11) & 31) * 255 / 31);
      row[x * 3 + 1] = (uint8_t)(((c >> 5) & 63) * 255 / 63);
      row[x * 3 + 2] = (uint8_t)((c & 31) * 255 / 31);
    }
    fwrite(row.data(), 1, row.size(), f);
  }
  fclose(f);
}

struct Times { double anim = 0, vert = 0, raster = 0, floor = 0, total = 0; };
}  // namespace

int main(int argc, char **argv) {
  std::vector<const char *> pos;
  int parts = 1;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "-j") && i + 1 < argc) parts = atoi(argv[++i]);
    else pos.push_back(argv[i]);
  }
  if (pos.size() < 2 || (strcmp(pos[0], "render") && strcmp(pos[0], "bench"))) {
    fprintf(stderr, "usage: %s render OUTDIR START [FRAMES] [-j N] | bench START FRAMES [-j N]\n", argv[0]);
    return 2;
  }
  const bool bench = !strcmp(pos[0], "bench");
  const char *out = bench ? nullptr : pos[1];
  const size_t a0 = bench ? 1 : 2;
  if (pos.size() <= a0) { fprintf(stderr, "missing START\n"); return 2; }
  const float start = (float)atof(pos[a0]);
  const int frames = pos.size() > a0 + 1 ? atoi(pos[a0 + 1]) : 1;

  Workers workers(parts);
  std::vector<std::thread> helpers;
  for (int i = 1; i < workers.parts(); i++) helpers.emplace_back([&workers, i] { workers.helper_loop(i); });

  static HostFrame frame(workers);
  /* MMD_ANIM_SERIAL=1: animation on one core (isolates render-order effects in comparisons) */
  if (!frame.init(start, getenv("MMD_ANIM_SERIAL") != nullptr)) { fprintf(stderr, "init failed\n"); return 1; }

  std::vector<uint16_t> fb(W * H);
  const int np = workers.parts();
  Times st;
  for (int fr = 0; fr < frames; fr++) {
    const FrameTimes t = frame.render(fb.data(), 1.f / 30.f);
    if (fr > 0 || frames == 1) {   /* the first frame carries the physics warmup */
      st.anim += t.anim; st.vert += t.vert; st.raster += t.raster; st.floor += t.floor; st.total += t.total;
    }
    if (out) {
      char p[512];
      snprintf(p, sizeof p, "%s/frame_%04d.ppm", out, fr);
      write_ppm(p, fb.data());
    }
  }
  const int n = frames > 1 ? frames - 1 : 1;
  printf("STAGES bl=%.3f vert=%.3f raster=%.3f floor=%.3f total=%.3f ms/frame fps=%.0f (%d frames, %d parts, pool %d/%d fast groups)\n",
         st.anim / 1e3 / n, st.vert / 1e3 / n, st.raster / 1e3 / n, st.floor / 1e3 / n, st.total / 1e3 / n, n * 1e6 / st.total, n, np,
         frame.renderer().pool().fast_groups(), TrianglePool::kSlots / TrianglePool::kGroup);
  workers.stop();
  for (auto &t : helpers) t.join();
  return 0;
}
