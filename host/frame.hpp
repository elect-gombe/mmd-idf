/*
 * One frame on the host, built the way the device builds it: animation, transform + binning, then band
 * by band (clear, triangles continuing from earlier bands, new triangles, floor), each band copied into a
 * whole-screen buffer. Shared by the PC front end (host_main.cpp) and the browser one (web_main.cpp), so
 * both show exactly the core's output.
 */
#pragma once
#include <string.h>
#include "core/anim/scene.hpp"
#include "core/config.hpp"
#include "core/render/band_clear.hpp"
#include "core/render/floor.hpp"
#include "core/render/renderer.hpp"
#include "core/sched/workers.hpp"

namespace mmd {

/* microseconds spent in each stage of one frame, and the dance time it showed */
struct FrameTimes { int64_t anim = 0, vert = 0, raster = 0, floor = 0, total = 0; float time_s = 0; };

class HostFrame {
public:
  static constexpr int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines;

  explicit HostFrame(Workers &workers) : workers_(workers) {}

  /* animation starts at START_S seconds of the dance; false when the model or a buffer cannot be set up */
  bool init(float start_s, bool serial_anim) {
    if (!scene_.init(start_s, serial_anim ? nullptr : &workers_) || !renderer_.init(scene_.model())) return false;
    zb_ = mem::alloc_array<uint16_t>(W * N, Region::Fast);
    cb_ = mem::alloc_array<uint16_t>(W * N, Region::Fast);
    projection_ = perspective(0.25f, float(H) / W, cfg::kZNear, 30.f) * Mat4();
    return zb_ && cb_;
  }

  /* advances the animation by dt and renders into fb (W x H, draw-buffer byte order: to_lcd gives RGB565) */
  FrameTimes render(uint16_t *fb, float dt) {
    FrameTimes t;
    const BandTarget target{zb_, cb_};
    const int np = workers_.parts();
    const int64_t t0 = now_us();
    Mat4 vp = projection_ * look_at(Vec3{0, 0, 100}, Vec3{0, 0, 24.f}) * translation(Vec3{0, -12, -1.2f});
    t.time_s = scene_.update(vp, dt);   /* a VMD camera track replaces vp */
    floor_.prepare(vp, scene_.shadow_center());
    const int64_t t1 = now_us();
    workers_.run([&](int p) { renderer_.transform(scene_.positions(), scene_.skin(), p, np); });
    workers_.run([&](int p) { renderer_.bin_count(p, np); });
    renderer_.bin_offsets(np);
    workers_.run([&](int p) { renderer_.bin_scatter(p, np); });
    const int64_t t2 = now_us();
    for (int band = 0; band < cfg::kBands; band++) {
      const int64_t a = now_us();
      clear_z(zb_);
      clear_color(cb_);
      renderer_.begin_band(band);
      workers_.run([&](int p) { renderer_.draw_continuing(band, p, np, target); });
      workers_.run([&](int p) { renderer_.generate(band, p, target); });
      const int64_t b = now_us();
      workers_.run([&](int p) { floor_.draw(cb_, zb_, band * N, N, p, np); });
      t.floor += now_us() - b;
      t.raster += b - a;
      memcpy(fb + band * N * W, cb_, W * N * 2);
    }
    t.total = now_us() - t0;
    t.anim = t1 - t0;
    t.vert = t2 - t1;
    return t;
  }

  Scene &scene() { return scene_; }
  Renderer &renderer() { return renderer_; }

private:
  Workers &workers_;
  Scene scene_;
  Renderer renderer_;
  FloorPass floor_;
  uint16_t *zb_ = nullptr, *cb_ = nullptr;
  Mat4 projection_;
};

}  // namespace mmd
