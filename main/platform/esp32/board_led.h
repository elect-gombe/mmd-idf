#pragma once
#ifdef __cplusplus
extern "C" {
#endif
/* switch the DevKitC-1's WS2812 RGB LED off (GPIO38 / GPIO48, see board_led.c) */
void board_led_off(void);
#ifdef __cplusplus
}
#endif
