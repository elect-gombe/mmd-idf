/*
 * Host (Linux / macOS) front end of the portable core: renders frames to PPM and benchmarks the stages.
 * Runs exactly the code the ESP32 build runs for animation and rendering (core/), with std::thread
 * helpers in place of the second core.
 *
 *   mmd_host render OUTDIR START_S [FRAMES] [-j PARTS]   frames as OUTDIR/frame_NNNN.ppm
 *   mmd_host bench START_S FRAMES [-j PARTS]             ms per frame and stage
 *
 * The frame is built the way the device builds it: animation, transform + binning, then band by band
 * (clear, triangles continuing from earlier bands, new triangles, floor). Fixed 1/30 s steps make the
 * output deterministic for tools/regress.py.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>
#include <vector>
#include "core/anim/scene.hpp"
#include "core/config.hpp"
#include "core/render/band_clear.hpp"
#include "core/render/floor.hpp"
#include "core/render/renderer.hpp"
#include "core/sched/workers.hpp"

using namespace mmd;

namespace {
constexpr int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines;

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

  static Scene scene;
  static Renderer renderer;
  static FloorPass floor;
  /* MMD_ANIM_SERIAL=1: animation on one core (isolates render-order effects in comparisons) */
  if (!scene.init(start, getenv("MMD_ANIM_SERIAL") ? nullptr : &workers) || !renderer.init(scene.model())) { fprintf(stderr, "init failed\n"); return 1; }

  uint16_t *zb = mem::alloc_array<uint16_t>(W * N, Region::Fast);
  uint16_t *cb = mem::alloc_array<uint16_t>(W * N, Region::Fast);
  std::vector<uint16_t> fb(W * H);
  const BandTarget target{zb, cb};
  const Mat4 projection = perspective(0.25f, float(H) / W, cfg::kZNear, 30.f) * Mat4();
  const int np = workers.parts();
  Times st;
  for (int fr = 0; fr < frames; fr++) {
    const int64_t t0 = now_us();
    Mat4 vp = projection * look_at(Vec3{0, 0, 100}, Vec3{0, 0, 24.f}) * translation(Vec3{0, -12, -1.2f});
    scene.update(vp, 1.f / 30.f);
    floor.prepare(vp, scene.shadow_center());
    const int64_t t1 = now_us();
    workers.run([&](int p) { renderer.transform(scene.positions(), scene.skin(), p, np); });
    workers.run([&](int p) { renderer.bin_count(p, np); });
    renderer.bin_offsets(np);
    workers.run([&](int p) { renderer.bin_scatter(p, np); });
    const int64_t t2 = now_us();
    int64_t tr = 0, tf = 0;
    for (int band = 0; band < cfg::kBands; band++) {
      const int64_t a = now_us();
      clear_z(zb);
      clear_color(cb);
      renderer.begin_band(band);
      workers.run([&](int p) { renderer.draw_continuing(band, p, np, target); });
      workers.run([&](int p) { renderer.generate(band, p, target); });
      const int64_t b = now_us();
      workers.run([&](int p) { floor.draw(cb, zb, band * N, N, p, np); });
      tf += now_us() - b;
      tr += b - a;
      memcpy(fb.data() + band * N * W, cb, W * N * 2);
    }
    const int64_t t3 = now_us();
    if (fr > 0 || frames == 1) {   /* the first frame carries the physics warmup */
      st.anim += t1 - t0; st.vert += t2 - t1; st.raster += tr; st.floor += tf; st.total += t3 - t0;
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
         renderer.pool().fast_groups(), TrianglePool::kSlots / TrianglePool::kGroup);
  workers.stop();
  for (auto &t : helpers) t.join();
  return 0;
}
