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
