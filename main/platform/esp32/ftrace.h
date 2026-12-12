/*
 * Frame trace (FTRACE=1, off by default): timestamped events of a few hundred frames, for drawing a
 * frame's timeline. tools/ftrace.py captures and reads it.
 *
 * Three recorders, each written by one context only (no locks): core 0's main loop, core 1's worker
 * jobs, the SPI ISR (pixel transactions start/end). An event is the esp_timer time in us (low 32 bits)
 * and a code: type | band << 8 | aux << 16. The buffers are in PSRAM.
 *
 * Recording starts at the first frame at or after animation time FTRACE_AT_S, runs FTRACE_FRAMES
 * frames, then the main loop waits for the LCD queue to drain and dumps everything once:
 *   FTRACE BEGIN frames=<n> at_s=<t> nbuf=<LCD_NBUF> bands=<NB> lines=<N>
 *   FTRACE SRC <src> n=<events> lost=<events that did not fit>
 *   FTE <src> <first index> <base64 of 8-byte little-endian events: u32 time, u32 code> ...
 *   FTRACE END
 */
#pragma once
#include <stdint.h>
#include "core/config_defs.h"

#ifndef FTRACE
#define FTRACE 0
#endif
#ifndef FTRACE_FRAMES
#define FTRACE_FRAMES 400
#endif
#ifndef FTRACE_AT_S
#define FTRACE_AT_S 20.0f   /* the same wide shot as the PC sampling profiler's frame */
#endif
#ifndef FTRACE_CAP
#define FTRACE_CAP 60000    /* events per recorder (8 bytes each, PSRAM) */
#endif

/* event types (code & 0xff) */
enum {
  /* core 0 phases: 1..8 are the PC_PHASE ids of player.cpp */
  FT_BL = 1, FT_VERT = 2, FT_CLEAR = 3, FT_GEN = 4, FT_FLOOR = 5, FT_SCAN = 6, FT_TAIL = 7, FT_BUFWAIT = 8,
  FT_HUD = 9, FT_BUILD = 10, FT_QUEUE = 11, FT_QUEUED = 12, FT_FRAME = 13, FT_BIN = 14,
  /* core 1: a worker job (aux = the job tag), the early band's wait for its buffer */
  FT_JOB = 20, FT_JOB_END = 21, FT_EWAIT = 22, FT_EWAIT_END = 23,
  /* SPI ISR: a pixel transaction starts on the wire / is done (aux = bytes) */
  FT_DMA = 30, FT_DMA_END = 31,
};
enum { FT_SRC_C0 = 0, FT_SRC_C1 = 1, FT_SRC_ISR = 2 };

#ifdef __cplusplus
extern "C" {
#endif
#if FTRACE
extern volatile uint8_t g_ft_on;
extern volatile uint8_t g_ft_band;   /* band core 0 is on (read by the SPI ISR through the transaction) */
void ftrace_rec(int src, uint32_t code);
void ftrace_init(void);
void ftrace_dump(int frames);
#define FTR(src, type, band, aux) \
  do { if (g_ft_on) ftrace_rec((src), (uint32_t)(type) | ((uint32_t)(band) & 0xff) << 8 | (uint32_t)(aux) << 16); } while (0)
#else
#define FTR(src, type, band, aux) ((void)0)
#endif
#ifdef __cplusplus
}
#endif
