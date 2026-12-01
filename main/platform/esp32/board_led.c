/*
 * The DevKitC-1's on-board WS2812 RGB LED: switched off at start-up (it can come up lit).
 * Its data pin is GPIO38 on board v1.1 (the bench board: BOARD_LED_TEST lit it blue) and GPIO48 on v1.0;
 * build with BOARD_LED_GPIOS={48} for a v1.0 board.
 * WS2812 bit "0": 0.4 us high, 0.85 us low; 24 bits of 0 (GRB) = off. Timed by the RMT.
 */
#include "board_led.h"
#include "core/config_defs.h"   /* BOARD_LED_GPIOS / BOARD_LED_TEST overrides (variant.h) */
#include <stdio.h>
#include "driver/rmt_tx.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef BOARD_LED_GPIOS
#define BOARD_LED_GPIOS {38}
#endif

/* one GRB colour to the LED on pin (bit 1: 0.8 us high / 0.45 us low, bit 0: 0.4 / 0.85) */
static void led_send(int pin, uint8_t r, uint8_t g, uint8_t b) {
  rmt_channel_handle_t ch = NULL;
  rmt_tx_channel_config_t cfg = {
      .gpio_num = pin, .clk_src = RMT_CLK_SRC_DEFAULT, .resolution_hz = 10 * 1000 * 1000,   /* 0.1 us per tick */
      .mem_block_symbols = 48, .trans_queue_depth = 1};
  if (rmt_new_tx_channel(&cfg, &ch) != ESP_OK) { printf("board led: no RMT channel for GPIO%d\n", pin); return; }
  rmt_copy_encoder_config_t cc = {};
  rmt_encoder_handle_t enc = NULL;
  if (rmt_new_copy_encoder(&cc, &enc) != ESP_OK) { rmt_del_channel(ch); return; }
  rmt_symbol_word_t sym[24];
  const uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
  for (int i = 0; i < 24; i++) {
    const int one = (grb >> (23 - i)) & 1;
    sym[i].level0 = 1; sym[i].duration0 = one ? 8 : 4; sym[i].level1 = 0; sym[i].duration1 = one ? 5 : 8;
  }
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

/* right after power-up the LED ignores the first frames (the black sent ~0.5 s after power-on left it lit,
   the same frames later turned it off), so a small task repeats them for the first seconds */
static void led_off_all(void) {
  static const int pins[] = BOARD_LED_GPIOS;
  for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; i++) led_send(pins[i], 0, 0, 0);
}
static void led_off_task(void *arg) {
  static const int at_ms[] = {100, 500, 1000, 2000, 5000};
  int prev = 0;
  for (unsigned i = 0; i < sizeof at_ms / sizeof at_ms[0]; i++) {
    vTaskDelay(pdMS_TO_TICKS(at_ms[i] - prev));
    prev = at_ms[i];
    led_off_all();
  }
  vTaskDelete(NULL);
}

void board_led_off(void) {
  led_off_all();
#if BOARD_LED_TEST
  /* which pin is the LED on? GPIO38 blue, GPIO48 green, 5 s each, three times */
  for (int k = 0; k < 3; k++) {
    printf("board led test: GPIO38 blue\n");  led_send(38, 0, 0, 40); vTaskDelay(pdMS_TO_TICKS(5000)); led_send(38, 0, 0, 0);
    printf("board led test: GPIO48 green\n"); led_send(48, 0, 40, 0); vTaskDelay(pdMS_TO_TICKS(5000)); led_send(48, 0, 0, 0);
  }
  printf("board led test: done\n");
#endif
  xTaskCreatePinnedToCore(led_off_task, "board_led", 3072, NULL, 2, NULL, 0);   /* above the player (1): it never blocks */
}
