/*
 * ILI9341 SPI driver (see lcd_ili9341.h). Derived from the ESP-IDF spi_master LCD example; the band
 * rectangle path is this project's own:
 *   - a rectangle is one transaction per <= 30 KB of pixels; its CASET/RASET/RAMWR window commands are
 *     sent by the CPU from the first pixel transaction's pre-callback (5 sub-microsecond transfers
 *     instead of 5 queued transactions, each ~15 us of SPI ISR on core 0 with the wire idle)
 *   - commands at LCD_CMD_HZ, pixels at LCD_PX_HZ (the clock register is switched in the pre-callback)
 *   - finished pixel transactions are counted (lcd_done_seq) so the renderer knows when a draw buffer
 *     may be reused without waiting for the whole queue
 */
#include "lcd_ili9341.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/spi_ll.h"
#include "soc/gpio_struct.h"
#include "soc/spi_struct.h"
#include "core/config_defs.h"
#include "ftrace.h"

#define PIN_NUM_MOSI 11
#define PIN_NUM_CLK 12
#define PIN_NUM_CS 14
#define PIN_NUM_DC 10
#define PIN_NUM_RST 13
#define PIN_NUM_BL 9

#ifndef LCD_CMD_HZ
#define LCD_CMD_HZ (40 * 1000 * 1000)   /* 80 MHz: data errors on this panel (set-up/hold > 6.25 ns) */
#endif
#ifndef LCD_PX_HZ
#define LCD_PX_HZ LCD_CMD_HZ            /* 80 MHz pixels still left misplaced blocks on this panel */
#endif
#ifndef SPI_STATS
#define SPI_STATS 0
#endif
#define RECT_MAXTRANS LCD_MAXTRANS     /* transactions per band slot (config_defs.h) */

/* transaction user field: D/C level | counted (band pixels) | pixel clock */
#define LCD_USER_COUNTED 2
#define LCD_USER_PX 4
#define LCD_HDR_WINDOW 1   /* transaction cmd field: send the window commands from addr first */

static spi_device_handle_t s_spi;
static uint32_t s_clk_cmd, s_clk_px;    /* SPI2 clock register values (0: one clock for all) */
volatile uint32_t lcd_done_seq;         /* band transactions finished (SPI ISR) */
static uint32_t s_queued_seq;           /* ... and queued (core 0) */
uint32_t lcd_queued_seq(void) { return s_queued_seq; }
volatile uint32_t g_ss_busy, g_ss_gap, g_ss_starve, g_ss_n, g_ss_bits;
#if SPI_STATS
#include "esp_cpu.h"
static uint32_t s_ss_pre, s_ss_post;
#endif

typedef struct {
  uint8_t cmd;
  uint8_t data[16];
  uint8_t databytes;   /* bit 7: delay after; 0xFF: end */
} lcd_init_cmd_t;

DRAM_ATTR static const lcd_init_cmd_t ili_init_cmds[] = {
    {0xCF, {0x00, 0x83, 0X30}, 3},                       /* power control B */
    {0xED, {0x64, 0x03, 0X12, 0X81}, 4},                 /* power on sequence */
    {0xE8, {0x85, 0x01, 0x79}, 3},                       /* driver timing A */
    {0xCB, {0x39, 0x2C, 0x00, 0x34, 0x02}, 5},           /* power control A */
    {0xF7, {0x20}, 1},                                   /* pump ratio */
    {0xEA, {0x00, 0x00}, 2},                             /* driver timing B */
    {0xC0, {0x26}, 1},                                   /* power control 1 */
    {0xC1, {0x11}, 1},                                   /* power control 2 */
    {0xC5, {0x35, 0x3E}, 2},                             /* VCOM 1 */
    {0xC7, {0xBE}, 1},                                   /* VCOM 2 */
#if defined(TALL480) && TALL480
    {0x36, {0x28}, 1},                                   /* memory access: landscape 320 x 240 (MV, BGR) */
#else
    {0x36, {0x48}, 1},                                   /* memory access: portrait (MX, BGR) */
#endif
    {0x3A, {0x55}, 1},                                   /* 16 bit/pixel */
    {0xB1, {0x00, 0x1B}, 2},                             /* frame rate 70 Hz */
    {0xF2, {0x08}, 1},                                   /* 3-gamma off */
    {0x26, {0x01}, 1},                                   /* gamma curve 1 */
    {0xE0, {0x1F, 0x1A, 0x18, 0x0A, 0x0F, 0x06, 0x45, 0X87, 0x32, 0x0A, 0x07, 0x02, 0x07, 0x05, 0x00}, 15},
    {0XE1, {0x00, 0x25, 0x27, 0x05, 0x10, 0x09, 0x3A, 0x78, 0x4D, 0x05, 0x18, 0x0D, 0x38, 0x3A, 0x1F}, 15},
    {0x2A, {0x00, 0x00, 0x00, 0xEF}, 4},
    {0x2B, {0x00, 0x00, 0x01, 0x3f}, 4},
    {0x2C, {0}, 0},
    {0xB7, {0x07}, 1},                                   /* entry mode */
    {0xB6, {0x0A, 0x82, 0x27, 0x00}, 4},                 /* display function control */
    {0x11, {0}, 0x80},                                   /* sleep out */
    {0x29, {0}, 0x80},                                   /* display on */
    {0, {0}, 0xff},
};

static void lcd_cmd(uint8_t cmd) {
  spi_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.length = 8;
  t.flags = SPI_TRANS_USE_TXDATA;
  t.tx_data[0] = cmd;
  t.user = (void *)0;
  ESP_ERROR_CHECK(spi_device_transmit(s_spi, &t));
}
static void lcd_data(const uint8_t *data, int len) {
  static uint8_t buf[16] __attribute__((aligned(4)));   /* DMA-capable copy */
  if (len <= 0) return;
  if (len > 16) len = 16;
  memcpy(buf, data, len);
  spi_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.length = len * 8;
  t.tx_buffer = buf;
  t.user = (void *)1;
  ESP_ERROR_CHECK(spi_device_transmit(s_spi, &t));
}

IRAM_ATTR static void post_cb(spi_transaction_t *t) {
  if ((int)t->user & LCD_USER_COUNTED) {
    lcd_done_seq++;
    FTR(FT_SRC_ISR, FT_DMA_END, (int)t->user >> 8, t->length / 8);
  }
#if SPI_STATS
  uint32_t c = esp_cpu_get_cycle_count();
  g_ss_busy += c - s_ss_pre; s_ss_post = c; g_ss_n++; g_ss_bits += t->length;
#endif
}

/* one short transfer from the CPU buffer, waited for (1-4 bytes: under 1 us on the wire) */
static inline __attribute__((always_inline)) void cpu_xfer(spi_dev_t *hw, uint32_t word, int bits, int dc) {
  if (dc) GPIO.out_w1ts = 1u << PIN_NUM_DC;
  else GPIO.out_w1tc = 1u << PIN_NUM_DC;
  hw->data_buf[0] = word;
  hw->ms_dlen.ms_data_bitlen = bits - 1;
  hw->dma_int_clr.trans_done = 1;
  hw->cmd.update = 1;
  while (hw->cmd.update) {}
  hw->cmd.usr = 1;
  while (!hw->dma_int_raw.trans_done) {}
}
static inline __attribute__((always_inline)) uint32_t be16x2(int a, int b) {
  return (uint32_t)((a >> 8) & 0xff) | (uint32_t)(a & 0xff) << 8 | (uint32_t)((b >> 8) & 0xff) << 16 | (uint32_t)(b & 0xff) << 24;
}

/* SPI ISR, after the driver set the transaction up and before it starts it */
IRAM_ATTR static void pre_cb(spi_transaction_t *t) {
  if (t->cmd == LCD_HDR_WINDOW) {
    /* DMA armed and the length set but not started: send the window commands with DMA off first, then
       restore the length and DMA */
    spi_dev_t *hw = &GPSPI2;
    const uint64_t a = t->addr;
    if (s_clk_px) hw->clock.val = s_clk_cmd;
    hw->dma_conf.dma_tx_ena = 0;
    cpu_xfer(hw, 0x2A, 8, 0);
    cpu_xfer(hw, be16x2((int)(a & 0xffff), (int)((a >> 16) & 0xffff)), 32, 1);
    cpu_xfer(hw, 0x2B, 8, 0);
    cpu_xfer(hw, be16x2((int)((a >> 32) & 0xffff), (int)((a >> 48) & 0xffff)), 32, 1);
    cpu_xfer(hw, 0x2C, 8, 0);
    hw->ms_dlen.ms_data_bitlen = t->length - 1;
    hw->dma_conf.dma_tx_ena = 1;
    hw->dma_int_clr.trans_done = 1;
  }
  /* the clock register is latched by the start's config update */
  if (s_clk_px) GPSPI2.clock.val = ((int)t->user & LCD_USER_PX) ? s_clk_px : s_clk_cmd;
#if SPI_STATS
  {
    uint32_t c = esp_cpu_get_cycle_count(), g = c - s_ss_post;
    if (g < 240 * 60) g_ss_gap += g; else g_ss_starve += g;
    s_ss_pre = c;
  }
#endif
  /* no settle delay: the GPIO write lands before the driver's first clock (a 5 us wait here cost
     ~0.25 ms of core 0 per frame) */
  if ((int)t->user & 1) GPIO.out_w1ts = 1u << PIN_NUM_DC;
  else GPIO.out_w1tc = 1u << PIN_NUM_DC;
  if ((int)t->user & LCD_USER_COUNTED) FTR(FT_SRC_ISR, FT_DMA, (int)t->user >> 8, t->length / 8);
}

/* ---- band rectangles: one slot of transactions per band buffer ---- */
static spi_transaction_t s_trans[LCD_NBUF_MAX][RECT_MAXTRANS];
static int s_out, s_slot, s_slot_n[LCD_NBUF_MAX];
static int s_nbuf = LCD_NBUF;   /* band buffers in the ring (lcd_set_nbuf) */

void lcd_set_nbuf(int n) {
  lcd_keep_inflight(0);   /* the slots are renumbered: nothing may be in flight */
  s_nbuf = n < 2 ? 2 : n > LCD_NBUF_MAX ? LCD_NBUF_MAX : n;
  s_slot = 0;
}
int lcd_nbuf(void) { return s_nbuf; }

void lcd_keep_inflight(int n) {
  while (s_out > n) {
    const int s = (s_slot - s_out + s_nbuf) % s_nbuf;   /* oldest queued band */
    spi_transaction_t *r;
    for (int k = 0; k < s_slot_n[s]; k++) ESP_ERROR_CHECK(spi_device_get_trans_result(s_spi, &r, portMAX_DELAY));
    s_out--;
  }
}

/* one rectangle appended to trans[nt..max): pixel chunks, the first carrying the window */
static int rect_trans(spi_transaction_t *trans, int nt, int max, int y0, int x0, int x1, int rows, uint16_t *data) {
  const int w = x1 - x0 + 1, y1 = y0 + rows - 1;
  if (nt + 1 > max) return nt;
  const int first = nt;
  int rpc = RECT_CHUNK_BYTES / (w * 2);
  if (rpc < 1) rpc = 1;
  for (int r = 0; r < rows && nt < max; r += rpc) {
    int n = rows - r < rpc ? rows - r : rpc;
    if (nt == max - 1) n = rows - r;   /* never drop pixels (only very narrow windows reach this) */
    memset(&trans[nt], 0, sizeof(spi_transaction_t));
    trans[nt].tx_buffer = data + (size_t)r * w;
    trans[nt].length = n * w * 16;
    trans[nt].user = (void *)(intptr_t)(1 | LCD_USER_COUNTED | LCD_USER_PX
#if FTRACE
                                        | g_ft_band << 8   /* the band, for the trace's DMA events */
#endif
    );
    nt++;
    if (n != rpc) break;
  }
  if (nt > first) {
    trans[first].cmd = LCD_HDR_WINDOW;
    trans[first].addr = (uint64_t)x0 | ((uint64_t)x1 << 16) | ((uint64_t)y0 << 32) | ((uint64_t)y1 << 48);
  }
  return nt;
}

void lcd_send_rects(const lcd_rect_t *r, int n) {
  lcd_keep_inflight(s_nbuf - 1);
  spi_transaction_t *trans = s_trans[s_slot];
  int nt = 0;
  for (int i = 0; i < n; i++) nt = rect_trans(trans, nt, RECT_MAXTRANS, r[i].y, r[i].x0, r[i].x1, r[i].rows, r[i].px);
  for (int i = 0; i < nt; i++) {
    esp_err_t ret = spi_device_queue_trans(s_spi, &trans[i], portMAX_DELAY);
    if (ret != ESP_OK) { printf("lcd_send_rects: queue %d failed (0x%x)\n", i, ret); nt = i; break; }
  }
  s_queued_seq += nt;
  s_slot_n[s_slot] = nt;
  s_slot = (s_slot + 1) % s_nbuf;
  s_out++;
}

void lcd_open(void) {
  spi_bus_config_t bus = {
      .mosi_io_num = PIN_NUM_MOSI,
      .miso_io_num = -1,
      .sclk_io_num = PIN_NUM_CLK,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = 32 * 1024,
  };
  spi_device_interface_config_t dev = {
      .mode = 0,
      .clock_speed_hz = LCD_CMD_HZ,
      .spics_io_num = PIN_NUM_CS,
      .queue_size = LCD_NBUF_MAX * RECT_MAXTRANS,
      .pre_cb = pre_cb,
      .post_cb = post_cb,
  };
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
  ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &s_spi));

  gpio_set_direction(PIN_NUM_DC, GPIO_MODE_OUTPUT);
  gpio_set_direction(PIN_NUM_RST, GPIO_MODE_OUTPUT);
  gpio_set_level(PIN_NUM_RST, 0);
  vTaskDelay(100 / portTICK_PERIOD_MS);
  gpio_set_level(PIN_NUM_RST, 1);
  vTaskDelay(150 / portTICK_PERIOD_MS);
  for (const lcd_init_cmd_t *c = ili_init_cmds; c->databytes != 0xff; c++) {
    lcd_cmd(c->cmd);
    lcd_data(c->data, c->databytes & 0x1F);
    if (c->databytes & 0x80) vTaskDelay(100 / portTICK_PERIOD_MS);
  }

  /* pixel clock: commands keep the device clock set up above */
  spi_ll_clock_val_t r;
  s_clk_cmd = GPSPI2.clock.val;
  spi_ll_master_cal_clock(80 * 1000 * 1000, LCD_PX_HZ, 128, &r);
  s_clk_px = LCD_PX_HZ != LCD_CMD_HZ ? *(uint32_t *)&r : 0;
  printf("lcd: SPI clock cmd %08lx px %08lx (%d Hz)\n", (unsigned long)s_clk_cmd, (unsigned long)s_clk_px, (int)LCD_PX_HZ);

  gpio_set_direction(PIN_NUM_BL, GPIO_MODE_OUTPUT);
  gpio_set_level(PIN_NUM_BL, 1);
}
