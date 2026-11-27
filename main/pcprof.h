/*
 * Dual-core PC sampling profiler (ESP32-S3).
 *
 * The ASSIST_DEBUG block keeps recording each core's PC (RCD_PDEBUGPC). A 1 ms gptimer on each
 * core reads the OTHER core's PC, so neither sample lands in the sampler itself. Each sample also
 * stores a one-byte tag read from *g_pc_tagsrc[core] (core 0: main-loop phase, core 1: vtaskstate).
 * After PCPROF_N samples per core, pcprof_poll() dumps them once over the console:
 *   PCPROF BEGIN n=<N> period_us=<P>
 *   PCP <core> <index> <tag><pc8> <tag><pc8> ...      (tag = 2 hex digits, pc = 8 hex digits)
 *   PCPROF END
 * tools/pcprof.py reads that and symbolizes with addr2line.
 */
#pragma once
#include <stdio.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "soc/assist_debug_reg.h"
#include "soc/system_reg.h"
#include "esp_heap_caps.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include <math.h>
#include "fastrecip.hpp"

#ifndef PCPROF_FRAME
#define PCPROF_FRAME 1            /* 1: capture exactly one frame (timers run only during it) */
#endif
#if PCPROF_FRAME
#ifndef PCPROF_N
#define PCPROF_N 4000             /* per core; 20 us x 4000 = 80 ms, more than one frame */
#endif
#ifndef PCPROF_PERIOD_US
#define PCPROF_PERIOD_US 20
#endif
#ifndef PCPROF_AT_S
#define PCPROF_AT_S 20.0f         /* capture the first frame at/after this animation time: a wide shot
                                     with the whole body and the floor, so runs compare the same scene */
#endif
extern float g_anim_time_s;
#else
#ifndef PCPROF_N
#define PCPROF_N 10000
#endif
#ifndef PCPROF_PERIOD_US
#define PCPROF_PERIOD_US 100
#endif
#endif
#ifndef PCPROF_DELAY_MS
#define PCPROF_DELAY_MS 15000     /* normal PROF windows first, then the capture */
#endif

static volatile uint8_t g_pc_phase;                 /* main loop phase (core 0) */
static const volatile uint8_t *g_pc_tagsrc[2];
static uint32_t *g_pcs[2];
static uint8_t *g_pctag[2];
static volatile int g_pcn[2];
static volatile int64_t g_pct0[2];          /* esp_timer time of each core's first sample */
static gptimer_handle_t g_pctimer[2];         /* [target core] */
static volatile int g_pcstate;                /* frame mode: 0 wait, 1 capturing, 2 done */
static int64_t g_pcf0, g_pcf1, g_pcprev;      /* captured frame start/end, the frame before it (us) */

static bool IRAM_ATTR pcprof_isr(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *arg) {
  int target = (int)(intptr_t)arg;
  int n = g_pcn[target];
  if (n < PCPROF_N) {
    if (n == 0) g_pct0[target] = esp_timer_get_time();
    g_pcs[target][n] = REG_READ(target ? ASSIST_DEBUG_CORE_1_RCD_PDEBUGPC_REG : ASSIST_DEBUG_CORE_0_RCD_PDEBUGPC_REG);
    g_pctag[target][n] = *g_pc_tagsrc[target];
    g_pcn[target] = n + 1;
  }
  return false;
}

/* runs pinned to the sampling core: the timer's interrupt is allocated on the calling core */
static void pcprof_setup_task(void *arg) {
  gptimer_handle_t t = NULL;
  gptimer_config_t c = {};
  c.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  c.direction = GPTIMER_COUNT_UP;
  c.resolution_hz = 1000000;
  ESP_ERROR_CHECK(gptimer_new_timer(&c, &t));
  gptimer_event_callbacks_t cb = {};
  cb.on_alarm = pcprof_isr;
  ESP_ERROR_CHECK(gptimer_register_event_callbacks(t, &cb, arg));
  gptimer_alarm_config_t a = {};
  a.alarm_count = PCPROF_PERIOD_US;
  a.reload_count = 0;
  a.flags.auto_reload_on_alarm = 1;
  ESP_ERROR_CHECK(gptimer_set_alarm_action(t, &a));
  ESP_ERROR_CHECK(gptimer_enable(t));
#if PCPROF_FRAME
  g_pctimer[(int)(intptr_t)arg] = t;          /* started / stopped by pcprof_frame_start() */
  printf("PCPROF: timer for core %d on core %d, %d us\n", (int)(intptr_t)arg, xPortGetCoreID(), PCPROF_PERIOD_US);
#else
  vTaskDelay(pdMS_TO_TICKS(PCPROF_DELAY_MS));
  ESP_ERROR_CHECK(gptimer_start(t));
  printf("PCPROF: sampling core %d from core %d\n", (int)(intptr_t)arg, xPortGetCoreID());
#endif
  vTaskDelete(NULL);
}

static void pcprof_bench(void);

/* tag1: what to record with core-1 samples (e.g. &clientps[0].vtaskstate, low byte) */
static void pcprof_init(const volatile void *tag1) {
  REG_SET_BIT(SYSTEM_CPU_PERI_CLK_EN_REG, SYSTEM_CLK_EN_ASSIST_DEBUG);
  REG_CLR_BIT(SYSTEM_CPU_PERI_RST_EN_REG, SYSTEM_RST_EN_ASSIST_DEBUG);
  REG_WRITE(ASSIST_DEBUG_CORE_0_RCD_PDEBUGENABLE_REG, 1);
  REG_WRITE(ASSIST_DEBUG_CORE_0_RCD_RECORDING_REG, 1);
  REG_WRITE(ASSIST_DEBUG_CORE_1_RCD_PDEBUGENABLE_REG, 1);
  REG_WRITE(ASSIST_DEBUG_CORE_1_RCD_RECORDING_REG, 1);
  pcprof_bench();
  g_pc_tagsrc[0] = &g_pc_phase;
  g_pc_tagsrc[1] = (const volatile uint8_t *)tag1;
  for (int c = 0; c < 2; c++) {
    g_pcs[c] = (uint32_t *)heap_caps_malloc(PCPROF_N * 4, MALLOC_CAP_SPIRAM);
    g_pctag[c] = (uint8_t *)heap_caps_malloc(PCPROF_N, MALLOC_CAP_SPIRAM);
    if (!g_pcs[c] || !g_pctag[c]) { printf("PCPROF: no PSRAM for buffers\n"); return; }
  }
  /* core 1 samples core 0 and vice versa; priority above vTask (5) so the setup runs on core 1 */
  xTaskCreatePinnedToCore(pcprof_setup_task, "pcprof1", 4096, (void *)0, 10, NULL, 1);
  xTaskCreatePinnedToCore(pcprof_setup_task, "pcprof0", 4096, (void *)1, 10, NULL, 0);
}

/* frecip accuracy against IEEE 1/x, and cycles per call of a/b (ROM __divsf3) vs frecip */
static void __attribute__((noinline)) pcprof_bench(void) {
  enum { N = 2048 };
  static float xs[N];
  uint32_t seed = 12345;
  for (int i = 0; i < N; i++) {          /* log-uniform 1e-4 .. 1e5, both signs */
    seed = seed * 1664525u + 1013904223u;
    float e = -4.f + 9.f * (seed >> 8) / 16777216.f;
    xs[i] = powf(10.f, e) * ((seed & 1) ? -1.f : 1.f);
  }
  float maxrel = 0, maxrel1 = 0;
  for (int i = 0; i < N; i++) {
    volatile float d = xs[i];
    float ref = 1.f / d, r = frecip(xs[i]), r1 = frecip1(xs[i]);
    float rel = fabsf((r - ref) / ref), rel1 = fabsf((r1 - ref) / ref);
    if (rel > maxrel) maxrel = rel;
    if (rel1 > maxrel1) maxrel1 = rel1;
  }
  volatile float sink = 0;
  float acc = 0;
  uint32_t c0 = esp_cpu_get_cycle_count();
  for (int i = 0; i < N; i++) { volatile float d = xs[i]; acc += 3.f / d; }
  uint32_t c1 = esp_cpu_get_cycle_count();
  sink = acc; acc = 0;
  for (int i = 0; i < N; i++) { volatile float d = xs[i]; acc += 3.f * frecip(d); }
  uint32_t c2 = esp_cpu_get_cycle_count();
  sink = acc; acc = 0;
  for (int i = 0; i < N; i++) { volatile float d = xs[i]; acc += 3.f * frecip1(d); }
  uint32_t c3 = esp_cpu_get_cycle_count();
  sink = acc; acc = 0;
  for (int i = 0; i < N; i++) { volatile float d = xs[i]; acc += 3.f * d; }
  uint32_t c4 = esp_cpu_get_cycle_count();
  sink = acc; (void)sink;
  printf("FRECIP max rel err: frecip %.3g (%.2f ulp), frecip1 %.3g | cycles/op: a/b %.1f  frecip %.1f  frecip1 %.1f  a*b %.1f (loop incl.)\n",
         maxrel, maxrel / 5.96e-8f, maxrel1, (c1 - c0) / (float)N, (c2 - c1) / (float)N, (c3 - c2) / (float)N, (c4 - c3) / (float)N);
}

/* frame mode: call at the very start of each frame (main loop, core 0) */
static void pcprof_frame_start(void) {
#if PCPROF_FRAME
  static int64_t last = 0; static float last_t = 1e9f;
  int64_t now = esp_timer_get_time();
  /* g_anim_time_s is the previous frame's animation time: start when it crosses PCPROF_AT_S */
  const bool crossing = last_t < PCPROF_AT_S && g_anim_time_s >= PCPROF_AT_S;
  last_t = g_anim_time_s;
  if (g_pcstate == 0 && g_pctimer[0] && g_pctimer[1] && g_pcs[0] && now > PCPROF_DELAY_MS * 1000LL && crossing) {
    g_pcprev = last ? now - last : 0;
    g_pcn[0] = g_pcn[1] = 0;
    g_pcf0 = now; g_pcstate = 1;
    gptimer_set_raw_count(g_pctimer[0], 0); gptimer_set_raw_count(g_pctimer[1], 0);
    gptimer_start(g_pctimer[0]); gptimer_start(g_pctimer[1]);
  } else if (g_pcstate == 1) {
    gptimer_stop(g_pctimer[0]); gptimer_stop(g_pctimer[1]);
    g_pcf1 = now; g_pcstate = 2;
  }
  last = now;
#endif
}

/* call once per frame from the main loop; dumps once when the capture is complete */
static void pcprof_poll(void) {
  static bool dumped = false;
#if PCPROF_FRAME
  if (dumped || g_pcstate != 2) return;
#else
  if (dumped || !g_pcs[0] || g_pcn[0] < PCPROF_N || g_pcn[1] < PCPROF_N) return;
#endif
  dumped = true;
  printf("PCPROF BEGIN n=%d period_us=%d\n", PCPROF_N, PCPROF_PERIOD_US);
  printf("PCPROF T0 %lld %lld\n", (long long)g_pct0[0], (long long)g_pct0[1]);
#if PCPROF_FRAME
  printf("PCPROF FRAME %lld %lld prev_us=%lld anim_s=%.2f\n", (long long)g_pcf0, (long long)g_pcf1, (long long)g_pcprev, (double)PCPROF_AT_S);
#endif
  char line[16 * 11 + 32];
  for (int c = 0; c < 2; c++)
    for (int i = 0; i < g_pcn[c]; i += 16) {
      int p = snprintf(line, sizeof(line), "PCP %d %d", c, i);
      for (int k = i; k < i + 16 && k < g_pcn[c]; k++)
        p += snprintf(line + p, sizeof(line) - p, " %02x%08lx", g_pctag[c][k], (unsigned long)g_pcs[c][k]);
      puts(line);
    }
  printf("PCPROF END\n");
}
