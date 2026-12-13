/*
 * Configuration macros (C-compatible part of config.hpp, also read by the C LCD driver).
 * Override any of them with -D<NAME>=<value> or through variant.h (tools/loop_iter.sh VARIANT).
 */
#pragma once
#if __has_include("variant.h")
#include "variant.h"   /* per-run overrides written by tools/loop_iter.sh */
#endif

/* ---- screen and bands --------------------------------------------------------------------------- */
#if defined(TALL480) && TALL480
#define MMD_CFG_W 320
#define MMD_CFG_H 480
#ifndef DRAW_NLINES
#define DRAW_NLINES 30
#endif
#ifndef LCD_ROWS_SENT
#define LCD_ROWS_SENT 240
#endif
#ifndef LCD_NBUF
#define LCD_NBUF 4
#endif
#ifndef LCD_NSCR
#define LCD_NSCR 1
#endif
#ifndef BL_AHEAD_BAND
#define BL_AHEAD_BAND 2
#endif
#ifndef BL_AHEAD_US
#define BL_AHEAD_US 2000
#endif
#ifndef BL_AHEAD_PREV_US
#define BL_AHEAD_PREV_US 3000
#endif
#else
#define MMD_CFG_W 240
#define MMD_CFG_H 320
#endif
#ifndef DRAW_NLINES
#define DRAW_NLINES 40
#endif
#ifndef LCD_NBUF
#define LCD_NBUF 4
#endif

/* ---- internal RAM reuse (docs/MEMORY.md) -------------------------------------------------------- */
/* MEM_LEAN=1 turns on both savings below (each can still be set on its own). Off by default: the same
   memory layout as before. LCD_NBUF=5 / 6 builds want it (MEM_LEAN=1 LCD_NBUF=6). */
#ifndef MEM_LEAN
#define MEM_LEAN 0
#endif
/* the physics solver's row scratch (26.6 KB) is not a member of the runtime but points into the z buffer's
   allocation, which is then max(z buffer, rows) bytes: the rows only live inside a physics step (inside
   Scene::update), the z buffer only inside a band, and the ESP32 frame loop never runs both at once */
#ifndef PHYS_ROWS_SHARED
#define PHYS_ROWS_SHARED MEM_LEAN
#endif
/* the renderer's per-vertex / per-face band arrays (nverts + nfaces bytes, 9.8 KB) in the same allocation:
   they only live inside the vertex stage (transform .. bin_scatter), where no band is drawn either */
#ifndef VERT_SCRATCH_SHARED
#define VERT_SCRATCH_SHARED MEM_LEAN
#endif
/* SPI transactions reserved per band buffer (a static slot + the driver's two queues: ~64 B each). A band
   sends at most kSubs rectangles of one transaction each; 64 is the bound from when every rectangle also
   queued 5 command transactions (they now go out from the pre-callback). */
#ifndef LCD_MAXTRANS
#if MEM_LEAN
#define LCD_MAXTRANS 8
#else
#define LCD_MAXTRANS (5 * 8 + 24)
#endif
#endif
#ifndef RECT_CHUNK_BYTES
#define RECT_CHUNK_BYTES 30000   /* bytes per pixel transaction (the S3 SPI moves at most 32 KB in one) */
#endif

/* ---- renderer ------------------------------------------------------------------------------------- */
#ifndef UNIQ_VERTS
#define UNIQ_VERTS 1        /* transform vertices that differ only in UV once */
#endif
#ifndef X_INSIDE
#define X_INSIDE 1          /* triangles 2 px inside the screen skip the per-row x clip */
#endif
#ifndef NOKEY_SPANS
#define NOKEY_SPANS 1       /* textures without key texels skip the alpha test */
#endif
#ifndef TEX_HALF_MASK
#define TEX_HALF_MASK 7     /* textures (bit per index) stored at 128 x 128 by halving their UVs */
#endif
#ifndef RC_GEN_CHUNK
#define RC_GEN_CHUNK 8      /* triangles a worker takes from the band's shared counter per step */
#endif
#ifndef MAXPROC_POLYNUM
#define MAXPROC_POLYNUM 512 /* triangles that can continue into the next band (pool size) */
#endif
#ifndef SPAN_ASM
#if defined(__XTENSA__)
#define SPAN_ASM 1          /* hand-scheduled LOOPGTZ span loop */
#else
#define SPAN_ASM 0
#endif
#endif
#ifndef FLOOR_SPAN
#define FLOOR_SPAN 32       /* floor: exact homography every N px, interpolated between */
#endif
