/*
 * The DevKitC-1's on-board WS2812 RGB LED: switched off at start-up (it can come up lit).
 * Its data pin is GPIO38 on board v1.1 and GPIO48 on v1.0; both are free here, so black goes to both.
 * WS2812 bit "0": 0.4 us high, 0.85 us low; 24 bits of 0 (GRB) = off. Timed by the RMT.
 */
#include "board_led.h"
#include <stdio.h>
#include "driver/rmt_tx.h"
#include "esp_rom_sys.h"

#ifndef BOARD_LED_GPIOS
#define BOARD_LED_GPIOS {38, 48}
#endif

static void led_black(int pin) {
  rmt_channel_handle_t ch = NULL;
  rmt_tx_channel_config_t cfg = {
      .gpio_num = pin, .clk_src = RMT_CLK_SRC_DEFAULT, .resolution_hz = 10 * 1000 * 1000,   /* 0.1 us per tick */
      .mem_block_symbols = 48, .trans_queue_depth = 1};
  if (rmt_new_tx_channel(&cfg, &ch) != ESP_OK) { printf("board led: no RMT channel for GPIO%d\n", pin); return; }
  rmt_copy_encoder_config_t cc = {};
  rmt_encoder_handle_t enc = NULL;
  if (rmt_new_copy_encoder(&cc, &enc) != ESP_OK) { rmt_del_channel(ch); return; }
  rmt_symbol_word_t sym[24];
  for (int i = 0; i < 24; i++) { sym[i].level0 = 1; sym[i].duration0 = 4; sym[i].level1 = 0; sym[i].duration1 = 8; }
  rmt_transmit_config_t tc = {.loop_count = 0};
  rmt_enable(ch);
  for (int r = 0; r < 3; r++) {   /* a few times: the first frame after power-up can be misread */
    rmt_transmit(ch, enc, sym, sizeof sym, &tc);
    rmt_tx_wait_all_done(ch, 100);
    esp_rom_delay_us(100);        /* > 50 us low: latch */
  }
  rmt_disable(ch);
  rmt_del_encoder(enc);
  rmt_del_channel(ch);
}

void board_led_off(void) {
  static const int pins[] = BOARD_LED_GPIOS;
  for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; i++) led_black(pins[i]);
}
