/*
 * Compile-time configuration.
 *
 * Every knob is a constexpr in mmd::cfg, so the code branches on it with `if constexpr` (no #ifdef in the
 * hot loops) and dead variants cost nothing. Each one can still be overridden with -D<MACRO>=<value>
 * (tools/loop_iter.sh VARIANT, the host build's DEFS), which keeps the old experiment workflow.
 * docs/CONFIG.md lists them with their measured effect.
 */
#pragma once
#include <stdint.h>
#include "config_defs.h"

namespace mmd {
namespace cfg {

constexpr int kWidth = MMD_CFG_W;
constexpr int kHeight = MMD_CFG_H;
constexpr int kBandLines = DRAW_NLINES;
constexpr int kBands = (kHeight + kBandLines - 1) / kBandLines;
static_assert(kHeight % kBandLines == 0, "band height must divide the screen height");
static_assert(kBands <= 254, "band index is stored in a byte (255 = below the screen)");

constexpr float kZNear = 0.1f;
constexpr int kTexSize = 256;                 /* source texture edge (texels) */
constexpr uint16_t kTexKey = 0xF81F;          /* transparent texel written by tools/pmx2h.py */
constexpr uint16_t kBackground = 0x8410;      /* cleared colour, stored raw (as the LCD reads it: 0x1084) */

constexpr bool kUniqVerts = UNIQ_VERTS;
constexpr bool kXInside = X_INSIDE;
constexpr bool kNokeySpans = NOKEY_SPANS;
constexpr unsigned kTexHalfMask = TEX_HALF_MASK;
constexpr int kGenChunk = RC_GEN_CHUNK;
constexpr int kMaxLiveTris = MAXPROC_POLYNUM;
constexpr bool kSpanAsm = SPAN_ASM;
constexpr int kFloorSpan = FLOOR_SPAN;
constexpr int kMaxWorkers = 2;                /* cores the band / vertex passes are split over */

}  // namespace cfg

/* the draw buffer holds RGB565 byte-swapped (SPI sends the high byte first); this maps a plain value */
static constexpr uint16_t to_lcd(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }

}  // namespace mmd
