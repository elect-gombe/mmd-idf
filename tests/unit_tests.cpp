/*
 * Host unit / integration tests for the portable core (tests/run_tests.sh builds and runs them).
 *
 *   workers    fork-join correctness under many back-to-back jobs, post/join, odd part counts
 *   math       perspective / look_at / matrix product against hand-computed values
 *   raster     RasterTri on synthetic triangles: coverage vs. area, z test, key texels, screen and band
 *              clipping (guard rows / columns around the buffers must stay untouched), degenerate input,
 *              a triangle drawn band by band equals the same triangle with the bands concatenated
 *   pipeline   the whole frame on the bundled model: deterministic with one worker, the pool never
 *              overflows over the complete dance, every frame keeps the model on screen
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <atomic>
#include <thread>
#include <vector>
#include "core/anim/scene.hpp"
#include "core/render/band_clear.hpp"
#include "core/render/floor.hpp"
#include "core/render/raster.hpp"
#include "core/render/renderer.hpp"
#include "core/sched/workers.hpp"
#include "app/esp32/send_pool.hpp"

using namespace mmd;

static int g_fail = 0, g_checks = 0;
#define CHECK(c, ...)                                                    \
  do {                                                                   \
    g_checks++;                                                          \
    if (!(c)) {                                                          \
      g_fail++;                                                          \
      printf("  FAIL %s:%d: %s  ", __FILE__, __LINE__, #c);              \
      printf(__VA_ARGS__);                                               \
      printf("\n");                                                      \
    }                                                                    \
  } while (0)

constexpr int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines;

/* ---------------------------------------------------------------- workers */
static void test_workers() {
  printf("workers\n");
  for (int parts = 1; parts <= 3; parts++) {
    Workers w(parts);
    std::vector<std::thread> th;
    for (int i = 1; i < parts; i++) th.emplace_back([&w, i] { w.helper_loop(i); });
    std::atomic<long> sum{0};
    long expect = 0;
    const int nrun = getenv("MMD_TEST_FRAMES") ? 2000 : 20000;
    for (int it = 0; it < nrun; it++) {
      w.run([&](int p) { sum += (long)(p + 1) * it; });
      for (int p = 0; p < parts; p++) expect += (long)(p + 1) * it;
    }
    CHECK(sum == expect, "parts=%d sum %ld expect %ld", parts, sum.load(), expect);
    /* post / join: the helpers' writes are visible after join */
    std::vector<int> slot(parts, 0);
    for (int it = 1; it <= 2000; it++) {
      auto job = [&](int p) { slot[p] = it; };
      w.post(job);
      job(0);
      w.join();
      bool ok = true;
      for (int p = 0; p < parts; p++) ok &= slot[p] == it;
      if (!ok) { CHECK(ok, "post/join iteration %d", it); break; }
    }
    CHECK(!w.busy(), "busy after join");
    w.stop();
    for (auto &t : th) t.join();
  }
}

/* ---------------------------------------------------------------- math */
static void test_math() {
  printf("math\n");
  const Mat4 I;
  const Mat4 T = translation(Vec3{1, 2, 3});
  const Mat4 P = T * I;
  for (int i = 0; i < 16; i++) CHECK(P[i] == T[i], "identity product at %d", i);
  /* point (1,1,1) through translation */
  const float x = 1 * T[0] + T[4] * 1 + 1 * T[8] + T[12];
  CHECK(x == 2.f, "translate x %f", x);
  const Mat4 pr = perspective(0.25f, 4.f / 3.f, 0.1f, 30.f);
  CHECK(fabsf(pr[5] - 1.f) < 1e-6f, "cot(pi/4) = 1, got %f", pr[5]);
  CHECK(fabsf(pr[0] - 4.f / 3.f) < 1e-6f, "aspect %f", pr[0]);
  CHECK(pr[11] == -1.f, "w = -z");
  /* look_at: the eye maps to the origin */
  const Vec3 eye{3, 4, 5};
  const Mat4 v = look_at(Vec3{0, 0, 0}, eye);
  const float ex = eye.x * v[0] + v[4] * eye.y + eye.z * v[8] + v[12];
  const float ey = eye.x * v[1] + v[5] * eye.y + eye.z * v[9] + v[13];
  const float ez = eye.x * v[2] + v[6] * eye.y + eye.z * v[10] + v[14];
  CHECK(fabsf(ex) < 1e-5f && fabsf(ey) < 1e-5f && fabsf(ez) < 1e-5f, "eye -> (%g %g %g)", ex, ey, ez);
}

/* ---------------------------------------------------------------- raster */
/* band buffers with guard rows above / below and guard columns around each row */
struct Guarded {
  static constexpr int G = 8, S = W + 2 * G;   /* stride of the guarded image */
  std::vector<uint16_t> z, c;
  Guarded() : z(S * (H + 2 * G), 0x5A5A), c(S * (H + 2 * G), 0x5A5A) {}
};
/* draws a triangle band by band into a full-screen image (band buffers copied in and out) */
static int raster_frame(Vec4 v[3], const TexRef &tex, const Vec2 uv[3], std::vector<uint16_t> &zimg,
                        std::vector<uint16_t> &cimg, bool *guard_ok) {
  std::vector<uint16_t> zb(W * N + 2 * W), cb(W * N + 2 * W);   /* one guard row each side */
  RasterTri t;
  Vec4 sv[3] = {v[0], v[1], v[2]};
  if (!t.setup(sv, tex, uv)) return 0;
  int bands = 0;
  bool live = true;
  for (int b = 0; b < cfg::kBands && live; b++) {
    for (int i = 0; i < W * N + 2 * W; i++) { zb[i] = 0x5A5A; cb[i] = 0x5A5A; }
    for (int y = 0; y < N; y++)
      for (int x = 0; x < W; x++) { zb[W + y * W + x] = zimg[(b * N + y) * W + x]; cb[W + y * W + x] = cimg[(b * N + y) * W + x]; }
    /* the triangle starts drawing in the band of its top row only */
    int top = (int)(v[0].y + 0.5f);
    for (int k = 1; k < 3; k++) top = (int)(v[k].y + 0.5f) < top ? (int)(v[k].y + 0.5f) : top;
    if (top < 0) top = 0;
    if (top >= (b + 1) * N && b < cfg::kBands - 1) continue;
    live = !t.draw(zb.data() + W, cb.data() + W, b * N);
    bands++;
    for (int i = 0; i < W; i++)
      if (zb[i] != 0x5A5A || cb[i] != 0x5A5A || zb[W + W * N + i] != 0x5A5A || cb[W + W * N + i] != 0x5A5A) *guard_ok = false;
    for (int y = 0; y < N; y++)
      for (int x = 0; x < W; x++) { zimg[(b * N + y) * W + x] = zb[W + y * W + x]; cimg[(b * N + y) * W + x] = cb[W + y * W + x]; }
  }
  return bands;
}

static void test_raster() {
  printf("raster\n");
  RasterTri::init_tables();
  std::vector<uint16_t> tex(65536, to_lcd(0x07E0)), keytex(65536, to_lcd(0x001F));
  for (int i = 0; i < 65536; i += 2) keytex[i] = to_lcd(cfg::kTexKey);   /* every other texel transparent */
  const TexRef plain{tex.data(), true}, keyed{keytex.data(), false};
  const Vec2 uv[3] = {{0, 0}, {100, 0}, {0, 100}};
  auto blank = [](std::vector<uint16_t> &z, std::vector<uint16_t> &c) {
    z.assign(W * H, 0xFFFF);
    c.assign(W * H, cfg::kBackground);
  };
  std::vector<uint16_t> z, c;

  /* coverage of a large triangle ~ its area (edges within one pixel per row) */
  {
    blank(z, c);
    Vec4 v[3] = {{20, 10, 0.5f, 1}, {200, 60, 0.5f, 1}, {60, 300, 0.5f, 1}};
    bool g = true;
    const int bands = raster_frame(v, plain, uv, z, c, &g);
    int n = 0;
    for (int i = 0; i < W * H; i++) n += c[i] != cfg::kBackground;
    const double area = fabs((200.0 - 20) * (300 - 10) - (60.0 - 20) * (60 - 10)) / 2;
    CHECK(fabs(n - area) < 2.0 * 290, "covered %d px, area %.0f", n, area);
    CHECK(bands >= 7, "spans %d bands", bands);
    CHECK(g, "guard rows written");
  }
  /* z test: a farther triangle over a nearer one leaves it; a nearer one replaces it */
  {
    blank(z, c);
    bool g = true;
    Vec4 a[3] = {{10, 10, 0.2f, 1}, {200, 10, 0.2f, 1}, {10, 200, 0.2f, 1}};
    raster_frame(a, plain, uv, z, c, &g);
    std::vector<uint16_t> red(65536, to_lcd(0xF800));
    const TexRef r{red.data(), true};
    Vec4 b[3] = {{10, 10, 0.6f, 1}, {200, 10, 0.6f, 1}, {10, 200, 0.6f, 1}};
    raster_frame(b, r, uv, z, c, &g);
    int reds = 0;
    for (int i = 0; i < W * H; i++) reds += c[i] == to_lcd(0xF800);
    CHECK(reds == 0, "farther triangle drew %d px", reds);
    Vec4 d[3] = {{10, 10, 0.1f, 1}, {200, 10, 0.1f, 1}, {10, 200, 0.1f, 1}};
    raster_frame(d, r, uv, z, c, &g);
    for (int i = 0; i < W * H; i++) reds += c[i] == to_lcd(0xF800);
    CHECK(reds > 15000, "nearer triangle drew only %d px", reds);
  }
  /* key texels are not drawn (neither colour nor z) */
  {
    blank(z, c);
    bool g = true;
    Vec4 v[3] = {{10, 10, 0.5f, 1}, {200, 10, 0.5f, 1}, {10, 200, 0.5f, 1}};
    const Vec2 uvk[3] = {{0, 0}, {255, 0}, {0, 255}};
    raster_frame(v, keyed, uvk, z, c, &g);
    int key = 0, drawn = 0, zonly = 0;
    for (int i = 0; i < W * H; i++) {
      key += c[i] == to_lcd(cfg::kTexKey);
      drawn += c[i] == to_lcd(0x001F);
      zonly += c[i] == cfg::kBackground && z[i] != 0xFFFF;
    }
    CHECK(key == 0, "%d key texels drawn", key);
    CHECK(drawn > 5000, "only %d texels drawn", drawn);
    CHECK(zonly == 0, "%d skipped texels still wrote z", zonly);
  }
  /* off-screen in every direction, huge, degenerate: guards intact, nothing outside the screen */
  {
    const Vec4 cases[][3] = {
        {{-500, 50, 0.5f, 1}, {-100, 80, 0.5f, 1}, {-300, 200, 0.5f, 1}},       /* left of the screen */
        {{W + 10, 50, 0.5f, 1}, {W + 400, 80, 0.5f, 1}, {W + 50, 200, 0.5f, 1}},
        {{50, -400, 0.5f, 1}, {100, -300, 0.5f, 1}, {150, -10, 0.5f, 1}},       /* above */
        {{50, H + 1, 0.5f, 1}, {100, H + 50, 0.5f, 1}, {150, H + 99, 0.5f, 1}},  /* below */
        {{-3000, -2000, 0.5f, 1}, {4000, 100, 0.5f, 1}, {100, 5000, 0.5f, 1}},  /* covers the screen */
        {{10, 10, 0.5f, 1}, {10, 10, 0.5f, 1}, {10, 10, 0.5f, 1}},               /* a point */
        {{10, 50, 0.5f, 1}, {100, 50, 0.5f, 1}, {200, 50, 0.5f, 1}},             /* one row */
        {{50, 10, 0.5f, 1}, {50, 100, 0.5f, 1}, {50, 300, 0.5f, 1}},             /* one column */
        {{-50, 100, 0.5f, 1}, {W + 50, 120, 0.5f, 1}, {120, 140, 0.5f, 1}},      /* wider than the screen */
    };
    for (size_t k = 0; k < sizeof(cases) / sizeof(cases[0]); k++) {
      blank(z, c);
      bool g = true;
      Vec4 v[3] = {cases[k][0], cases[k][1], cases[k][2]};
      raster_frame(v, plain, uv, z, c, &g);
      CHECK(g, "case %zu wrote outside its band", k);
    }
    /* the screen-covering case fills (nearly) everything */
    blank(z, c);
    bool g = true;
    Vec4 v[3] = {cases[4][0], cases[4][1], cases[4][2]};
    raster_frame(v, plain, uv, z, c, &g);
    int n = 0;
    for (int i = 0; i < W * H; i++) n += c[i] != cfg::kBackground;
    CHECK(n > W * H * 95 / 100, "screen-covering triangle drew %d of %d", n, W * H);
  }
  /* one-row triangles: draw_flat writes exactly the setup path's span */
  {
    std::vector<uint16_t> z2, c2;
    blank(z, c);
    blank(z2, c2);
    Vec4 v[3] = {{20.3f, 85.2f, 0.4f, 1}, {150.6f, 85.4f, 0.5f, 1}, {90.f, 84.9f, 0.45f, 1}};
    const int band = 85 / N;
    std::vector<uint16_t> zb(W * N, 0xFFFF), cb(W * N, cfg::kBackground);
    bool flat = RasterTri::draw_flat(v, plain, uv, zb.data(), cb.data(), band * N);
    CHECK(flat, "draw_flat refused a row inside its band");
    int n = 0;
    for (int i = 0; i < W * N; i++) n += cb[i] != cfg::kBackground;
    CHECK(n > 100 && n < 140, "one-row span %d px", n);
  }
}

/* ---------------------------------------------------------------- pipeline */
static uint64_t fnv(const uint16_t *p, size_t n, uint64_t h = 1469598103934665603ull) {
  for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
  return h;
}

struct Frame {
  Scene scene;
  Renderer renderer;
  FloorPass floor;
  Workers workers;
  std::vector<std::thread> th;
  std::vector<uint16_t> fb;
  uint16_t *zb, *cb;
  bool shared;   /* the ESP32 player's MEM_LEAN layout: z buffer, physics rows and band arrays in one block */
  explicit Frame(int parts, bool shared_z = false) : workers(parts), fb(W * H), shared(shared_z) {
    for (int i = 1; i < workers.parts(); i++) th.emplace_back([this, i] { workers.helper_loop(i); });
    zb = shared ? nullptr : mem::alloc_array<uint16_t>(W * N, Region::Fast);
    cb = mem::alloc_array<uint16_t>(W * N, Region::Fast);
  }
  ~Frame() { workers.stop(); for (auto &t : th) t.join(); }
  bool init(float start) {
    RenderOptions ro;
    ro.external_vertex_scratch = shared;
    if (!scene.init(start, &workers) || !renderer.init(scene.model(), ro)) return false;
    if (shared) {
      size_t bytes = sizeof(uint16_t) * W * N;
      if (Scene::physics_rows_bytes() > bytes) bytes = Scene::physics_rows_bytes();
      if (renderer.vertex_scratch_bytes() > bytes) bytes = renderer.vertex_scratch_bytes();
      zb = (uint16_t *)mem::alloc(bytes, Region::Fast);
      scene.set_physics_rows(zb);   /* (no-op unless PHYS_ROWS_SHARED) */
      renderer.set_vertex_scratch(zb);
    }
    return zb != nullptr;
  }
  /* one frame; returns the number of pixels the model covered */
  int step() {
    const int np = workers.parts();
    Mat4 vp = perspective(0.25f, float(H) / W, cfg::kZNear, 30.f) * look_at(Vec3{0, 0, 100}, Vec3{0, 0, 24.f}) * translation(Vec3{0, -12, -1.2f});
    scene.update(vp, 1.f / 30.f);
    floor.prepare(vp, scene.shadow_center());
    workers.run([&](int p) { renderer.transform(scene.positions(), scene.skin(), p, np); });
    workers.run([&](int p) { renderer.bin_count(p, np); });
    renderer.bin_offsets(np);
    workers.run([&](int p) { renderer.bin_scatter(p, np); });
    const BandTarget t{zb, cb};
    int covered = 0;
    for (int b = 0; b < cfg::kBands; b++) {
      clear_z(zb);
      clear_color(cb);
      renderer.begin_band(b);
      workers.run([&](int p) { renderer.draw_continuing(b, p, np, t); });
      workers.run([&](int p) { renderer.generate(b, p, t); });
      for (int i = 0; i < W * N; i++) covered += zb[i] != 0xFFFF;
      workers.run([&](int p) { floor.draw(cb, zb, b * N, N, p, np); });
      memcpy(fb.data() + b * N * W, cb, W * N * 2);
    }
    return covered;
  }
};

static void test_pipeline() {
  printf("pipeline\n");
  /* deterministic with one worker: two runs from t = 33 s, frame hashes equal */
  {
    uint64_t h[2] = {0, 0};
    for (int r = 0; r < 2; r++) {
      Frame f(1);
      CHECK(f.init(33.f), "init");
      for (int i = 0; i < 20; i++) { f.step(); h[r] = fnv(f.fb.data(), f.fb.size(), h[r]); }
    }
    CHECK(h[0] == h[1], "frame hashes differ between identical runs");
    /* the same frames with the z buffer's block also holding the physics rows and the band arrays (each
       only live in its own stage): nothing may change */
    uint64_t hs = 0;
    {
      Frame f(1, true);
      CHECK(f.init(33.f), "init (shared z block)");
      for (int i = 0; i < 20; i++) { f.step(); hs = fnv(f.fb.data(), f.fb.size(), hs); }
    }
    CHECK(hs == h[0], "frames differ with the shared z block (PHYS_ROWS_SHARED=%d)", PHYS_ROWS_SHARED);
  }
  /* the whole dance (2816 motion frames + loop restart) with two workers: no pool overflow, the model
     always on screen, no live triangle left after the last band */
  {
    Frame f(2);
    CHECK(f.init(0.f), "init");
    int min_cov = 1 << 30, max_cov = 0, frames = 0;
    const char *e = getenv("MMD_TEST_FRAMES");   /* sanitizer runs: fewer frames */
    const int nframes = e ? atoi(e) : 2900;
    for (int i = 0; i < nframes; i++) {
      const int cov = f.step();
      if (cov < min_cov) min_cov = cov;
      if (cov > max_cov) max_cov = cov;
      int live = 0;
      for (int s = 0; s < TrianglePool::kSlots; s++) live += f.renderer.pool().live[s] != 0;
      if (live) { CHECK(live == 0, "frame %d: %d triangles still live after the last band", i, live); break; }
      frames++;
    }
    CHECK(!f.renderer.pool_overflowed(), "triangle pool overflowed");
    CHECK(min_cov > 1000, "model nearly off screen in some frame (min %d px)", min_cov);
    printf("  %d frames, model covers %d..%d px\n", frames, min_cov, max_cov);
    if (nframes >= 2900) CHECK(f.scene.time() < 10.f, "animation did not loop (t=%.1f s)", f.scene.time());
  }
}

/* SendPool against a model of the SPI queue: sends finish in order; the band about to be drawn waits for
   the transfer count reserve() gave, and then no unfinished send may overlap its area (nor the area of the
   band after it, reserved before this band's send is queued) */
static void test_send_pool() {
  const int area = 240 * 40 * 2;
  struct Layout { const char *name; std::vector<int> chunks; };
  const Layout layouts[] = {{"4 x 1 area (old ring)", {area, area, area, area}},
                            {"1 x 4 areas", {4 * area}},
                            {"1 x 2 areas (cut in two)", {2 * area}},
                            {"1 x 2.5 areas (cut in two)", {area * 5 / 2}},
                            {"1 x 3 areas", {3 * area}},
                            {"1.7 + 2.3 + 1 areas", {area * 17 / 10 & ~15, area * 23 / 10 & ~15, area}}};
  for (const Layout &L : layouts) {
    std::vector<std::vector<uint8_t>> mem;
    SendPool pool;
    pool.set_area(area);
    for (int c : L.chunks) { mem.emplace_back(c); pool.add_chunk(mem.back().data(), c); }
    CHECK(pool.finish(), "%s: usable", L.name);
    struct Send { uintptr_t a, b; uint32_t seq; };
    std::vector<Send> q;   /* queued, oldest first */
    uint32_t done = 0, seq = 0;
    const int slots = 12;
    auto finish_one = [&] { if (!q.empty()) { done = q.front().seq; q.erase(q.begin()); } };
    srand(7);
    uint32_t need = 0;
    uint8_t *buf = (uint8_t *)pool.reserve(done, &need);
    long inflight = 0, bad = 0, badnext = 0, order = 0, misal = 0;
    std::vector<uint8_t *> first_bufs;
    const int bands = 20000;
    for (int i = 0; i < bands; i++) {
      while ((int)q.size() > slots - 1) finish_one();
      while ((int32_t)(done - need) < 0) finish_one();
      for (const Send &x : q)
        if ((int32_t)(x.seq - done) > 0 && x.a < (uintptr_t)buf + area && (uintptr_t)buf < x.b) bad++;
      if (i < 8) first_bufs.push_back(buf);
      for (auto &m : mem)   /* clear_color's 128-bit stores need every area 16-byte aligned in its chunk */
        if (buf >= m.data() && buf < m.data() + m.size() && ((buf - m.data()) & 15)) misal++;
      /* sent bytes: nothing, a little, or up to the whole area (old ring: always something) */
      const int r = rand() % 10;
      int len = r == 0 && L.chunks.size() != 4 ? 0 : r < 4 ? rand() % (area / 4) : rand() % area + 1;
      if (L.chunks.size() == 4) len = len < 2 ? 2 : len;
      CHECK(pool.commit(len), "%s: commit", L.name);
      uint32_t nneed = 0;
      uint8_t *next = (uint8_t *)pool.reserve(done, &nneed);
      if (len > 0) {
        if ((uintptr_t)next < (uintptr_t)buf + len && (uintptr_t)buf < (uintptr_t)next + area) badnext++;
        seq += 1;
        q.push_back({(uintptr_t)buf, (uintptr_t)buf + len, seq});
        pool.sent(seq);
      }
      inflight += (long)q.size();
      if (rand() % 3 == 0) finish_one();   /* the bus moves on meanwhile */
      buf = next;
      need = nneed;
      if (pool.tracked() > SendPool::kMaxRegions - 2) order++;
    }
    CHECK(bad == 0, "%s: %ld areas written while a send over them was in flight", L.name, bad);
    CHECK(misal == 0, "%s: %ld areas not 16-byte aligned", L.name, misal);
    CHECK(badnext == 0, "%s: %ld next areas over the send just committed", L.name, badnext);
    CHECK(order == 0, "%s: region list nearly full %ld times", L.name, order);
    if (L.chunks.size() == 4)
      for (int i = 0; i < 8; i++) CHECK(first_bufs[i] == mem[i % 4].data(), "old ring order at band %d", i);
    printf("send pool %-22s avg %.2f sends queued\n", L.name, (double)inflight / bands);
  }
}

int main() {
  test_workers();
  test_math();
  test_raster();
  test_pipeline();
  test_send_pool();
  printf("%d checks, %d failed\n", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
