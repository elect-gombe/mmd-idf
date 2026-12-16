/*
 * ILI9341 on SPI2 with DMA: band rectangles queued asynchronously, up to lcd_nbuf() bands in flight.
 *
 *   lcd_open()                 SPI bus + panel init + backlight
 *   lcd_send_rects(r, n)       queue the rectangles of one band (pixels already packed, see BandPresenter)
 *   lcd_keep_inflight(n)       wait until at most n bands are queued
 *   lcd_done_seq / lcd_queued_seq()   transaction counters: a draw buffer is free again once done_seq has
 *                              reached the queued_seq recorded when it was sent
 */
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { int16_t x0, x1, y, rows; uint16_t *px; } lcd_rect_t;   /* px: the rows back to back */

void lcd_open(void);
void lcd_send_rects(const lcd_rect_t *r, int n);
void lcd_keep_inflight(int n);
void lcd_set_nbuf(int n);   /* band buffers in the ring (2..LCD_NBUF_MAX, default LCD_NBUF), before the first send */
int lcd_nbuf(void);
uint32_t lcd_queued_seq(void);
extern volatile uint32_t lcd_done_seq;

/* SPI_STATS=1: per-frame SPI ISR timing (core 0 cycles) */
extern volatile uint32_t g_ss_busy, g_ss_gap, g_ss_starve, g_ss_n, g_ss_bits;

#ifdef __cplusplus
}
#endif
