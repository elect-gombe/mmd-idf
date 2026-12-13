/*
 * ESP32-S3 player: the frame loop that drives the portable core on two cores and the SPI LCD.
 *
 * Frame:
 *   animate        Scene::update (motion, IK, morphs, physics split over both cores)
 *   vertex stage   Renderer::transform + binning, both cores
 *   bands          for each band: wait for its buffer's last DMA, clear, draw continuing triangles,
 *                  generate new ones, floor, HUD, scan + build the dirty rectangles, queue them
 *
 * Overlap tricks kept from the tuned original (see docs/ARCHITECTURE.md, "ESP32 frame schedule"):
 *   early band     after band n's scan, core 1 starts band n+1 (waits for that buffer's DMA, clears it,
 *                  draws its share) while core 0 builds and queues band n, then joins it
 *   bl ahead       when the frame is bound by the SPI transfer (it waited for DMA), the next frame's
 *                  animation runs before this frame's last band, so the queue never runs dry meanwhile
 *   buffer ring    LCD_NBUF band buffers in flight; TALL480's unsent lower bands use LCD_NSCR scratch
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp32s3/rom/cache.h"
#include "esp_flash.h"
#include "esp_flash_partitions.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "band_presenter.hpp"
#include "core/anim/scene.hpp"
#include "core/config.hpp"
#include "core/platform.hpp"
#include "core/render/band_clear.hpp"
#include "core/render/floor.hpp"
#include "core/render/renderer.hpp"
#include "core/sched/workers.hpp"
#include "hud.hpp"
#include "platform/esp32/board_led.h"
#include "platform/esp32/ftrace.h"
#include "platform/esp32/lcd_ili9341.h"

#ifndef PCPROF
#define PCPROF 0   /* 1: dual-core PC sampling profiler, dumps once over the console (tools/pcprof.py) */
#endif
volatile uint8_t g_core1_tag;   /* what core 1 is doing (profiler tag) */
float g_anim_time_s;            /* the profiler starts its capture at an animation time */
#if PCPROF
#include "pcprof.h"
#define PC_TAG(x) (g_pc_phase = (x))
#else
#define PC_TAG(x) ((void)0)
#endif
/* core 0's phase: the PC profiler's tag and, with FTRACE, a timestamped event (platform/esp32/ftrace.h) */
#define PC_PHASE(x) do { PC_TAG(x); FTR(FT_SRC_C0, (x), g_ft_band, 0); } while (0)
#define FT_PHASE(x) FTR(FT_SRC_C0, (x), g_ft_band, 0)   /* finer phases of the trace only */

#ifndef LCD_NSCR
#ifdef LCD_ROWS_SENT
#define LCD_NSCR 2
#else
#define LCD_NSCR 0
#endif
#endif
#ifndef BL_AHEAD_BAND   /* band that runs the next frame's animation when transfer-bound */
#ifdef LCD_ROWS_SENT
#define BL_AHEAD_BAND (LCD_ROWS_SENT / DRAW_NLINES)
#else
#define BL_AHEAD_BAND (MMD_CFG_H / DRAW_NLINES - 1)
#endif
#endif
#ifndef BL_AHEAD_US
#define BL_AHEAD_US 6000                    /* this frame's DMA wait that moves the next animation ahead */
#endif
#ifndef BL_AHEAD_PREV_US
#define BL_AHEAD_PREV_US 1000000000LL       /* ... or the last frame's (TALL480) */
#endif
#ifndef LCD_PX_HZ
#define LCD_PX_HZ 40e6                      /* wire time in PROF lines */
#endif
#ifndef VERT_PRELOAD
#define VERT_PRELOAD 1   /* preload the transformed-vertex array before the vertex stage writes it */
#endif
#ifndef MEM_TRI_RESERVE
#define MEM_TRI_RESERVE (24 * 1024)   /* internal RAM kept free for the drivers (pool goes to PSRAM after) */
#endif
#ifndef MMD_FIXED_DT
#define MMD_FIXED_DT 0.f   /* > 0: fixed animation step (deterministic physics checks) */
#endif

#if (PHYS_ROWS_SHARED || VERT_SCRATCH_SHARED) && defined(ANIM_BG) && ANIM_BG
#error "MEM_LEAN puts the physics rows / band arrays in the z buffer: the animation must not run beside a band (ANIM_BG)"
#endif

namespace mmd {
namespace {

constexpr int W = cfg::kWidth, N = cfg::kBandLines, NB = cfg::kBands;
constexpr int kBufs = LCD_NBUF + LCD_NSCR;

/* console lines handed to the UART driver in one call (through stdout the VFS passes one character at a
   time: ~5 ms for a few lines) */
int con_printf(const char *fmt, ...) {
  char b[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
  if (n > 0) uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, b, n);
  return n;
}

#ifdef MMD_BLOB
/* textures, motion keys and morph items from the "model" partition, into PSRAM. The partition table is
   read directly: esp_partition_find_first() keeps its list in internal RAM, inside the free block the
   band buffers need. */
void load_blob() {
  uint32_t off = 0, size = 0;
  for (int i = 0; i < ESP_PARTITION_TABLE_MAX_LEN / (int)sizeof(esp_partition_info_t); i++) {
    esp_partition_info_t e;
    if (esp_flash_read(NULL, &e, CONFIG_PARTITION_TABLE_OFFSET + i * sizeof(e), sizeof(e)) != ESP_OK || e.magic != ESP_PARTITION_MAGIC) break;
    if (e.type == PART_TYPE_DATA && e.subtype == 0x40 && !strncmp((const char *)e.label, "model", sizeof(e.label))) {
      off = e.pos.offset; size = e.pos.size;
      break;
    }
  }
  const uint32_t bytes = Scene::blob_bytes();
  uint8_t *b = off ? (uint8_t *)mem::alloc(bytes, Region::Large) : nullptr;
  if (!b || size < bytes || esp_flash_read(NULL, b, off, bytes) != ESP_OK || !Scene::bind_blob(b, bytes)) {
    printf("model blob %08X (%u bytes) missing or different in the \"model\" partition: run tools/flash_blob.sh\n",
           (unsigned)Scene::blob_id(), (unsigned)bytes);
    abort();
  }
  printf("model blob %08X: %u bytes into PSRAM\n", (unsigned)Scene::blob_id(), (unsigned)bytes);
}
#endif

class Player {
public:
  void init();
  [[noreturn]] void run();
  Workers workers{2};

private:
  void animate();
  void vertex_stage();
  void band(int b, bool early);
  void kick_early(int b);
  void present(int b);
  bool band_unsent(int b) const {
#ifdef LCD_ROWS_SENT
    return LCD_NSCR > 0 && b * N >= LCD_ROWS_SENT;
#else
    (void)b; return false;
#endif
  }
  /* buffer of band b+1 (the next frame's band 0 after the last) */
  int next_buf(int b) const {
    const int nb = (b + 1) % NB;
    if (band_unsent(nb)) return LCD_NBUF + (nb % (LCD_NSCR > 0 ? LCD_NSCR : 1));
    return band_unsent(b) ? ring_ : (cur_ + 1) % LCD_NBUF;
  }
  BandTarget target(int buf) const { return BandTarget{zbuf_, color_[buf]}; }

  Scene scene_;
  Renderer renderer_;
  FloorPass floor_;
  BandPresenter presenter_;
  Hud hud_;
  uint16_t *color_[kBufs] = {};
  uint16_t *zbuf_ = nullptr;
  uint32_t buf_need_[kBufs] = {};   /* lcd_done_seq at which a buffer's last send is done */
  int cur_ = 0, ring_ = 0;          /* buffer of the band being drawn; transfer-ring position */
  Mat4 vp_, projection_;
  bool anim_ready_ = false, anim_ahead_ = false;
  int64_t frame_dmawait_ = 0, prev_dmawait_ = 0, last_anim_us_ = 0;
  /* early band handed to core 1 */
  struct Early { Player *p; int band; uint16_t *buf; uint32_t need; volatile int cleared; } early_{};
  /* PROF accumulators (us) */
  int64_t p_bl_ = 0, p_vert_ = 0, p_draw_ = 0, p_gen_ = 0, p_spi_ = 0, p_total_ = 0, p_dmawait_ = 0, p_floor_ = 0, dma_bytes_ = 0;
  int p_frames_ = 0;
};

void Player::init() {
  printf("player: start\n");
#ifdef MMD_BLOB
  load_blob();
#endif
  /* internal RAM free / largest block after each step (docs/MEMORY.md reads these lines) */
  auto heap_mark = [](const char *what) {
    printf("MEMSTEP %-14s internal free %d largest %d\n", what, (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  };
  heap_mark("start");
  if (!scene_.init(0.f, &workers)) { printf("scene init failed\n"); abort(); }
  scene_.print_summary(printf);
  heap_mark("scene");
  /* renderer first: its per-frame index arrays want internal RAM while it is still in one piece */
  RenderOptions ro;
  ro.allocate_pool = false;   /* the pool is placed after the band buffers (below) */
  ro.external_vertex_scratch = VERT_SCRATCH_SHARED;   /* in the z buffer's allocation (below) */
  if (!renderer_.init(scene_.model(), ro)) { printf("renderer init failed\n"); abort(); }
  heap_mark("renderer");
  for (int b = 0; b < kBufs; b++) color_[b] = mem::alloc_array<uint16_t>(W * N, Region::Fast);
  /* MEM_LEAN: one allocation is the z buffer during a band, the physics rows during the animation and the
     renderer's band arrays during the vertex stage; the three never overlap (see animate() and
     vertex_stage(): nothing runs on core 1 then) */
  size_t zbytes = sizeof(uint16_t) * W * N;
  if (PHYS_ROWS_SHARED && Scene::physics_rows_bytes() > zbytes) zbytes = Scene::physics_rows_bytes();
  if (VERT_SCRATCH_SHARED && renderer_.vertex_scratch_bytes() > zbytes) zbytes = renderer_.vertex_scratch_bytes();
  zbuf_ = (uint16_t *)mem::alloc(zbytes, Region::Fast);
  for (int b = 0; b < kBufs; b++) if (!color_[b]) { printf("no internal RAM for band buffer %d\n", b); abort(); }
  if (!zbuf_) { printf("no internal RAM for the z buffer\n"); abort(); }
  if (PHYS_ROWS_SHARED) scene_.set_physics_rows(zbuf_);
  if (VERT_SCRATCH_SHARED) renderer_.set_vertex_scratch(zbuf_);
  heap_mark("band buffers");
  /* the triangle pool: internal RAM groups while MEM_TRI_RESERVE stays free for the drivers, then PSRAM */
  if (!renderer_.init_pool(MEM_TRI_RESERVE)) { printf("no memory for the triangle pool\n"); abort(); }
  heap_mark("tri pool");
  printf("MEM %d+%d x %d-line band buffers, sizeof(RasterTri)=%d, tri pool %d/%d groups internal\n", LCD_NBUF, LCD_NSCR, N,
         (int)sizeof(RasterTri), renderer_.pool().fast_groups(), TrianglePool::kSlots / TrianglePool::kGroup);
  printf("MEM_LEAN %d: z buffer allocation %d B (physics rows %s, vertex band arrays %s), %d SPI transactions per band buffer\n",
         MEM_LEAN, (int)zbytes, PHYS_ROWS_SHARED ? "in it" : "in the runtime", VERT_SCRATCH_SHARED ? "in it" : "separate",
         LCD_MAXTRANS);
  presenter_.init(color_[0]);

  gpio_config_t boot = {};
  boot.pin_bit_mask = 1ULL << 0;   /* BOOT button: animation speed 1 / 0.5 / 0.2 */
  boot.mode = GPIO_MODE_INPUT;
  boot.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&boot);

  uart_driver_install((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, 256, 8192, 0, NULL, 0);
  uart_vfs_dev_use_driver(CONFIG_ESP_CONSOLE_UART_NUM);
  projection_ = perspective(0.25f, float(cfg::kHeight) / W, cfg::kZNear, 30.f) * Mat4();
#if PCPROF
  pcprof_init(&g_core1_tag);
#endif
#if FTRACE
  ftrace_init();
#endif
  printf("heap: internal free %d, largest %d\n", (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
         (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

/* animation of a frame (may run one band early: see "bl ahead") */
void Player::animate() {
  const int64_t b0 = now_us();
  if (PHYS_ROWS_SHARED && workers.busy()) {   /* a band job on core 1 would be using the z buffer = the rows */
    printf("animate: core 1 is still drawing (the physics rows share the z buffer)\n");
    abort();
  }
  PC_PHASE(1);
#if FTRACE
  g_core1_tag = 8;   /* core 1's jobs during the animation (motion, IK, physics, skin) */
#endif
  static int prev = 1;
  const int now = gpio_get_level((gpio_num_t)0);
  if (prev == 1 && now == 0) {
    scene_.speed = scene_.speed == 1.f ? 0.5f : scene_.speed == 0.5f ? 0.2f : 1.f;
    printf("SPEED %.1f\n", scene_.speed);
  }
  prev = now;
  /* orbit camera; the motion's camera track replaces it */
  vp_ = projection_ * look_at(Vec3{0, 0, 100}, Vec3{0, 0, 24.f}) * translation(Vec3{0, -12, -1.2f});
  g_anim_time_s = scene_.update(vp_, MMD_FIXED_DT);
  const int64_t b1 = now_us();
  p_bl_ += b1 - b0;
  last_anim_us_ = b1 - b0;
}

void Player::vertex_stage() {
  if (VERT_SCRATCH_SHARED && workers.busy()) {   /* a band job on core 1 would be using the z buffer */
    printf("vertex_stage: core 1 is still drawing (the band arrays share the z buffer)\n");
    abort();
  }
  PC_PHASE(2);
  const int64_t f1 = now_us();
  Renderer &r = renderer_;
  const Vec3 *pos = scene_.positions();
  const Mat4 *skin = scene_.skin();
  g_core1_tag = 1;
  auto xform = [&](int p) { r.transform(pos, skin, p, 2); };   /* lives until the join below */
  workers.post(xform);
  if (VERT_PRELOAD) {   /* the array the stage is about to write (a write miss fills the line first) */
    Cache_Start_DCache_Preload((uint32_t)r.transformed(), (uint32_t)(r.transformed_bytes() + 63) & ~63u, 0);
    Cache_End_DCache_Preload(0);
  }
  r.transform(pos, skin, 0, 2);
  workers.join();
  FT_PHASE(FT_BIN);
  g_core1_tag = 2;
  workers.run([&](int p) { r.bin_count(p, 2); });
  r.bin_offsets(2);
  workers.run([&](int p) { r.bin_scatter(p, 2); });
  p_vert_ += now_us() - f1;
}

/* core 1's share of band b, started while core 0 still sends band b-1 */
void Player::kick_early(int b) {
  if (b + 1 == BL_AHEAD_BAND && (frame_dmawait_ > BL_AHEAD_US || prev_dmawait_ > BL_AHEAD_PREV_US)) anim_ahead_ = true;
  if (b + 1 >= NB || (anim_ahead_ && b + 1 == BL_AHEAD_BAND) || (LCD_NSCR == 1 && band_unsent(b) && band_unsent(b + 1))) return;
  renderer_.begin_band(b + 1);
  early_.p = this;
  early_.band = b + 1;
  early_.buf = color_[next_buf(b)];
  early_.need = buf_need_[next_buf(b)];
  early_.cleared = 0;
  g_core1_tag = 3;
  workers.post(
      [](void *ctx, int part) {
        Early &e = *static_cast<Early *>(ctx);
        FTR(FT_SRC_C1, FT_EWAIT, e.band, 0);
        while ((int32_t)(lcd_done_seq - e.need) < 0) {}   /* this buffer's previous send still in flight */
        FTR(FT_SRC_C1, FT_EWAIT_END, e.band, 0);
        clear_z(e.p->zbuf_);
        clear_color(e.buf);
        __sync_synchronize();
        e.cleared = 1;
        const BandTarget t{e.p->zbuf_, e.buf};
        e.p->renderer_.draw_continuing(e.band, part, 2, t);
        e.p->renderer_.generate(e.band, part, t);
      },
      &early_);
}

void Player::band(int b, bool early) {
  Renderer &r = renderer_;
  const BandTarget t = target(cur_);
  const int64_t c0 = now_us();
  PC_PHASE(3);
  if (!early) {
    clear_z(t.z);
    clear_color(t.color);
    r.begin_band(b);
    g_core1_tag = 4;
    workers.run([&](int p) { r.draw_continuing(b, p, 2, t); });
  } else {
    while (!early_.cleared) {}
    __sync_synchronize();
    r.draw_continuing(b, 0, 2, t);
  }
  const int64_t c1 = now_us();
  p_draw_ += c1 - c0;
  PC_PHASE(4);
  auto gen = [&](int p) { r.generate(b, p, t); };   /* lives until the join below */
  if (!early) {
    g_core1_tag = 5;
    workers.post(gen);
  }
  r.generate(b, 0, t);
  workers.join();   /* the early job too */
  const int64_t c2 = now_us();
  p_gen_ += c2 - c1;

  PC_PHASE(5);
  g_core1_tag = 6;
  workers.run([&](int p) { floor_.draw(t.color, t.z, b * N, N, p, 2); });
  p_floor_ += now_us() - c2;
}

void Player::present(int b) {
  const int64_t s0 = now_us();
  uint16_t *buf = color_[cur_];
  if (!BandPresenter::kFullSend) {
    PC_PHASE(6);
    g_core1_tag = 7;
    workers.run([&](int p) { presenter_.scan(buf, b, p ? BandPresenter::kSubs / 2 : 0, p ? BandPresenter::kSubs : BandPresenter::kSubs / 2); });
    kick_early(b);   /* after the scan, which needs core 1 */
  }
  lcd_rect_t rc[BandPresenter::kSubs];
  FT_PHASE(FT_BUILD);
  int nr = presenter_.build(b, buf, rc, &dma_bytes_);
  if (band_unsent(b)) nr = 0;   /* below the LCD: drawn and scanned, not sent */
  if (nr > 0) {
    FT_PHASE(FT_QUEUE);
    lcd_send_rects(rc, nr);
    buf_need_[cur_] = lcd_queued_seq();
  }
  FT_PHASE(FT_QUEUED);
  /* nothing sent: the buffer keeps its need (setting the newest queued send made its next use wait for
     everything queued so far) */
  p_spi_ += now_us() - s0;
}

void Player::run() {
  int64_t fps_last = now_us();
  int fps_frames = 0, worst = 0, slow = 0;
  int64_t prev_end = 0;
  /* every frame time of the second (10 us units) for the FT line: tools/device_fps.py derives 1% low and
     percentiles from it */
  static uint16_t ft_list[128];
  int nft = 0;
  float ft_t0 = 0.f;
  for (;;) {
#if FTRACE
    { /* FTRACE_FRAMES frames from animation time FTRACE_AT_S, then one dump (the loop stops meanwhile) */
      static int ft_frames = -1;
      if (ft_frames < 0 && g_anim_time_s >= FTRACE_AT_S) { ft_frames = 0; g_ft_on = 1; }
      if (ft_frames == FTRACE_FRAMES && g_ft_on) {
        lcd_keep_inflight(0);   /* the last sends' end events too */
        g_ft_on = 0;
        ftrace_dump(ft_frames);
      }
      if (g_ft_on) { g_ft_band = 0; FTR(FT_SRC_C0, FT_FRAME, 0, ft_frames); ft_frames++; }
    }
#endif
    const int64_t f0 = now_us();
#if PCPROF
    pcprof_frame_start();
#endif
    if (!anim_ready_) animate();
    anim_ready_ = false;
    floor_.prepare(vp_, scene_.shadow_center());   /* this frame's camera (an early animation moved vp_ on) */
    frame_dmawait_ = 0;
    anim_ahead_ = false;
    vertex_stage();

    for (int b = 0; b < NB; b++) {
#if FTRACE
      g_ft_band = (uint8_t)b;
#endif
      if (anim_ahead_ && b == BL_AHEAD_BAND) { animate(); anim_ready_ = true; }
      { /* a queue slot free for this band, and this buffer's own last send done (a band that sent
           nothing leaves the send in flight possibly this buffer's) */
        const int64_t w0 = now_us();
        PC_PHASE(8);
        if (!band_unsent(b)) lcd_keep_inflight(LCD_NBUF - 1);
        while ((int32_t)(lcd_done_seq - buf_need_[cur_]) < 0) {}
        const int64_t w = now_us() - w0;
        p_dmawait_ += w;
        frame_dmawait_ += w;
      }
      const bool early = b > 0 && !(anim_ahead_ && b == BL_AHEAD_BAND) && !(LCD_NSCR == 1 && band_unsent(b - 1) && band_unsent(b));
      band(b, early);
      if (BandPresenter::kFullSend) kick_early(b);   /* no scan: core 1 starts the next band right away */
      if (hud_.covers(b * N)) { FT_PHASE(FT_HUD); hud_.draw(color_[cur_], b * N, N, g_anim_time_s); }
      present(b);
      const int nb = next_buf(b);
      if (!band_unsent(b)) ring_ = (cur_ + 1) % LCD_NBUF;
      cur_ = nb;
    }
    const int64_t f3 = now_us();
    p_total_ += f3 - f0;
    p_frames_++;
    /* the wait this frame would have had without its early animation (which fills the wait) */
    prev_dmawait_ = frame_dmawait_ + (anim_ready_ ? last_anim_us_ : 0);
    PC_PHASE(7);
#if PCPROF
    pcprof_poll();
#endif
    hud_.frame_done(f3);
    if (p_frames_ >= 60) {
      const double n = p_frames_;
      con_printf("PROF bl=%.2f vert=%.2f draw=%.2f gen=%.2f spi=%.2f total=%.2f fps=%.1f dma=%.2f\n", p_bl_ / 1e3 / n,
                 p_vert_ / 1e3 / n, p_draw_ / 1e3 / n, p_gen_ / 1e3 / n, p_spi_ / 1e3 / n, p_total_ / 1e3 / n, n * 1e6 / p_total_,
                 dma_bytes_ * 8.0 / (LCD_PX_HZ / 1000.0) / n);
      con_printf("PROF2 dmawait=%.2f floor=%.2f\n", p_dmawait_ / 1e3 / n, p_floor_ / 1e3 / n);
      scene_.print_profile(p_frames_, con_printf);
      p_bl_ = p_vert_ = p_draw_ = p_gen_ = p_spi_ = p_total_ = p_dmawait_ = p_floor_ = dma_bytes_ = 0;
      p_frames_ = 0;
    }
    /* once a second: fps, the slowest frame and frames slower than 30 fps */
    const int64_t now = now_us();
    if (prev_end) {
      const int ft = (int)(now - prev_end);
      if (ft > worst) worst = ft;
      if (ft > 33333) slow++;
      if (nft == 0) ft_t0 = g_anim_time_s;
      if (nft < 128) ft_list[nft++] = (uint16_t)(ft / 10 > 65535 ? 65535 : ft / 10);
    }
    prev_end = now;
    fps_frames++;
    if (now - fps_last >= 1000000) {
      hud_.fps = fps_frames * 1e6f / (float)(now - fps_last);
      char line[96], a[16], w[16], t[16];
      fmt1(a, hud_.fps); fmt1(w, worst / 1000.f); fmt1(t, g_anim_time_s);
      const int n = snprintf(line, sizeof line, "FPS: %s worst=%sms slow=%d t=%s\n", a, w, slow, t);
      uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, line, n);
      { /* FT <t first> <t last> <frame times>: formatted by hand and handed to the UART driver in one call
           (printf of this line took ~6 ms, so one frame a second ran slow) */
        static char fl[32 + 128 * 6];
        int q = 0;
        auto put_u = [&](unsigned v) { char d[10]; int k = 0; do { d[k++] = (char)('0' + v % 10); v /= 10; } while (v); while (k) fl[q++] = d[--k]; };
        auto put_f2 = [&](float v) { if (v < 0) { fl[q++] = '-'; v = -v; } const unsigned c = (unsigned)(v * 100.f + 0.5f); put_u(c / 100); fl[q++] = '.'; fl[q++] = (char)('0' + c / 10 % 10); fl[q++] = (char)('0' + c % 10); };
        fl[q++] = 'F'; fl[q++] = 'T'; fl[q++] = ' ';
        put_f2(ft_t0); fl[q++] = ' '; put_f2(g_anim_time_s);
        for (int i = 0; i < nft; i++) { fl[q++] = ' '; put_u(ft_list[i]); }
        fl[q++] = '\n';
        uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, fl, q);
        nft = 0;
      }
      worst = slow = 0;
      fps_frames = 0;
      fps_last = now;
    }
  }
}

Player g_player;   /* ~10 KB of bookkeeping: internal RAM */

void helper_task(void *) { g_player.workers.helper_loop(1); vTaskDelete(NULL); }

}  // namespace
}  // namespace mmd

extern "C" void app_main(void) {
  board_led_off();
  printf("MMD: lcd\n");
  lcd_open();
  xTaskCreatePinnedToCore(mmd::helper_task, "mmd_core1", 8192, NULL, 5, NULL, 1);
  mmd::g_player.init();
  mmd::g_player.run();
}
