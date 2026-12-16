/* Frame trace recorder and dump (see ftrace.h). Empty unless FTRACE=1. */
#include "ftrace.h"
#include "lcd_ili9341.h"
#if FTRACE
#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

volatile uint8_t g_ft_on;
volatile uint8_t g_ft_band;
static uint32_t *s_buf[3];
static volatile int s_n[3], s_lost[3];

void ftrace_init(void) {
  for (int s = 0; s < 3; s++) {
    s_buf[s] = (uint32_t *)heap_caps_malloc(FTRACE_CAP * 8, MALLOC_CAP_SPIRAM);
    if (!s_buf[s]) printf("ftrace: no PSRAM for recorder %d\n", s);
  }
}

IRAM_ATTR void ftrace_rec(int src, uint32_t code) {
  uint32_t *b = s_buf[src];
  const int i = s_n[src];
  if (!b || i >= FTRACE_CAP) { s_lost[src]++; return; }
  b[2 * i] = (uint32_t)esp_timer_get_time();
  b[2 * i + 1] = code;
  s_n[src] = i + 1;
}

extern volatile uint8_t g_core1_tag;   /* app/esp32/player.cpp: the job Player handed to core 1 */
void ftrace_job(int begin) { FTR(FT_SRC_C1, begin ? FT_JOB : FT_JOB_END, 0, g_core1_tag); }

static void put(const char *s, int n) { uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, s, n); }

void ftrace_dump(int frames) {
  static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  char line[160];
  int q = snprintf(line, sizeof line, "FTRACE BEGIN frames=%d at_s=%.2f nbuf=%d bands=%d lines=%d\n", frames,
                   (double)FTRACE_AT_S, lcd_nbuf(), MMD_CFG_H / DRAW_NLINES, DRAW_NLINES);
  put(line, q);
  for (int s = 0; s < 3; s++) {
    q = snprintf(line, sizeof line, "FTRACE SRC %d n=%d lost=%d\n", s, s_n[s], s_lost[s]);
    put(line, q);
    const uint8_t *p = (const uint8_t *)s_buf[s];
    for (int i = 0; i < s_n[s]; i += 9) {   /* 9 events = 72 bytes = 96 base64 characters */
      const int ne = s_n[s] - i < 9 ? s_n[s] - i : 9, nb = ne * 8;
      q = snprintf(line, sizeof line, "FTE %d %d ", s, i);
      const uint8_t *d = p + (size_t)i * 8;
      for (int k = 0; k < nb; k += 3) {
        const uint32_t v = (uint32_t)d[k] << 16 | (k + 1 < nb ? (uint32_t)d[k + 1] << 8 : 0) | (k + 2 < nb ? d[k + 2] : 0);
        line[q++] = b64[v >> 18 & 63];
        line[q++] = b64[v >> 12 & 63];
        line[q++] = k + 1 < nb ? b64[v >> 6 & 63] : '=';
        line[q++] = k + 2 < nb ? b64[v & 63] : '=';
      }
      line[q++] = '\n';
      put(line, q);
    }
  }
  put("FTRACE END\n", 11);
  uart_wait_tx_done((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, 10000 / portTICK_PERIOD_MS);
}
#endif
