/*
 * Component micro-benchmarks on the bundled model and motion (host).
 *
 *   micro_bench [FRAMES=300] [REPS=20]
 *
 * Frames are taken every 10 animation frames (1/3 s) over the dance; for each, every component is timed
 * on its own, REPS times, and the fastest repetition is kept (least disturbed by the OS):
 *   scene.update     motion + IK + morphs + physics + skin matrices (one frame step, not repeatable: once)
 *   transform        all transform slots           -> ns per slot
 *   binning          count + offsets + scatter     -> ns per face
 *   setup            RasterTri::setup on the frame's visible, unclipped faces -> ns per triangle
 *   setup+draw       the same, drawn into a cleared full-screen z / colour image -> ns per triangle
 *   bands            the renderer's real band loop (continuing + generate) -> ms per frame
 *   floor            FloorPass::draw over every band (idempotent: z untouched) -> ms per frame
 *   clear            clear_z + clear_color per band -> ms per frame
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <vector>
#include "core/anim/scene.hpp"
#include "core/render/band_clear.hpp"
#include "core/render/floor.hpp"
#include "core/render/raster.hpp"
#include "core/render/renderer.hpp"

using namespace mmd;
constexpr int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines, NB = cfg::kBands;

struct Stat {
  const char *name, *unit;
  double sum = 0;   /* best-of-reps per frame, summed */
  double count = 0; /* items per frame, summed (for per-item units) */
  void add(double us, double items) { sum += us; count += items; }
  void print(int frames) const {
    if (count > 0) printf("  %-12s %9.3f ms/frame  %8.1f ns/%s  (%.0f %s/frame)\n", name, sum / 1e3 / frames, sum * 1e3 / count, unit, count / frames, unit);
    else printf("  %-12s %9.3f ms/frame\n", name, sum / 1e3 / frames);
  }
};

template <class F> static double best_us(int reps, F &&f) {
  double best = 1e30;
  for (int r = 0; r < reps; r++) {
    const int64_t a = now_us();
    f();
    const double d = (double)(now_us() - a);
    best = std::min(best, d);
  }
  return best;
}

int main(int argc, char **argv) {
  const int frames = argc > 1 ? atoi(argv[1]) : 300;
  const int reps = argc > 2 ? atoi(argv[2]) : 20;
  static Scene scene;
  static Renderer r;
  static FloorPass floor;
  if (!scene.init(0.f, nullptr) || !r.init(scene.model())) return 1;
  const RenderMesh &mesh = r.mesh();
  uint16_t *zb = mem::alloc_array<uint16_t>(W * N, Region::Fast), *cb = mem::alloc_array<uint16_t>(W * N, Region::Fast);
  std::vector<uint16_t> zimg(W * H), cimg(W * H), tex(65536, 0x1234);
  const TexRef tref{tex.data(), true};
  std::vector<Vec4> tv;   /* visible triangles of the frame, 3 vertices each */
  std::vector<Vec2> tuv;
  const BandTarget t{zb, cb};
  Stat s_upd{"scene.update", ""}, s_xf{"transform", "slot"}, s_bin{"binning", "face"}, s_set{"setup", "tri"},
      s_sd{"setup+draw", "tri"}, s_band{"bands", ""}, s_floor{"floor", ""}, s_clr{"clear", ""};
  const Mat4 proj = perspective(0.25f, float(H) / W, cfg::kZNear, 30.f) * Mat4();
  for (int f = 0; f < frames; f++) {
    Mat4 vp = proj * look_at(Vec3{0, 0, 100}, Vec3{0, 0, 24.f}) * translation(Vec3{0, -12, -1.2f});
    int64_t a = now_us();
    for (int k = 0; k < 10; k++) scene.update(vp, 1.f / 30.f);   /* 10 steps: 1/3 s apart */
    s_upd.add((now_us() - a) / 10.0, 0);
    floor.prepare(vp, scene.shadow_center());

    s_xf.add(best_us(reps, [&] { r.transform(scene.positions(), scene.skin(), 0, 1); }), mesh.nslots);
    s_bin.add(best_us(reps, [&] { r.bin_count(0, 1); r.bin_offsets(1); r.bin_scatter(0, 1); }), mesh.nfaces);

    /* the frame's visible, fully-in-front faces */
    const Vec4 *xv = (const Vec4 *)r.transformed();
    tv.clear(); tuv.clear();
    for (int i = 0; i < mesh.nfaces; i++) {
      const Face &fc = mesh.faces[i];
      const Vec4 &p0 = xv[mesh.slot_of[fc.v[0]]], &p1 = xv[mesh.slot_of[fc.v[1]]], &p2 = xv[mesh.slot_of[fc.v[2]]];
      if (p0.w < cfg::kZNear || p1.w < cfg::kZNear || p2.w < cfg::kZNear) continue;
      if ((p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x) < 0) continue;
      tv.push_back(p0); tv.push_back(p1); tv.push_back(p2);
      for (int j = 0; j < 3; j++) tuv.push_back(mesh.uv[fc.v[j]]);
    }
    const int ntri = (int)tv.size() / 3;
    s_set.add(best_us(reps, [&] {
      for (int i = 0; i < ntri; i++) {
        Vec4 v[3] = {tv[3 * i], tv[3 * i + 1], tv[3 * i + 2]};
        RasterTri rt;
        volatile bool ok = rt.setup(v, tref, &tuv[3 * i]);
        (void)ok;
      }
    }), ntri);
    s_sd.add(best_us(reps, [&] {
      std::fill(zimg.begin(), zimg.end(), 0xFFFF);
      for (int i = 0; i < ntri; i++) {
        Vec4 v[3] = {tv[3 * i], tv[3 * i + 1], tv[3 * i + 2]};
        RasterTri rt;
        if (!rt.setup(v, tref, &tuv[3 * i])) continue;
        /* the whole screen as one band per call: draw from the band holding the top row */
        for (int b = 0; b < NB; b++) {
          int top = (int)std::min(v[0].y, std::min(v[1].y, v[2].y));
          if (top >= (b + 1) * N && b < NB - 1) continue;
          if (rt.draw(&zimg[b * N * W], &cimg[b * N * W], b * N)) break;
        }
      }
    }), ntri);

    /* the real band loop; repeatable only once per frame (it consumes the pool), so timed once */
    double bands = 0, fl = 0, clr = 0;
    for (int b = 0; b < NB; b++) {
      clr += best_us(1, [&] { clear_z(zb); clear_color(cb); });
      a = now_us();
      r.begin_band(b);
      r.draw_continuing(b, 0, 1, t);
      r.generate(b, 0, t);
      bands += now_us() - a;
      fl += best_us(reps, [&] { floor.draw(cb, zb, b * N, N); });
    }
    s_band.add(bands, 0); s_floor.add(fl, 0); s_clr.add(clr, 0);
  }
  printf("micro_bench: %d frames (every 1/3 s of the dance), best of %d\n", frames, reps);
  for (const Stat *s : {&s_upd, &s_xf, &s_bin, &s_set, &s_sd, &s_band, &s_floor, &s_clr}) s->print(frames);
  return 0;
}
