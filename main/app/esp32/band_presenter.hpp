/*
 * BandPresenter: decides what of a finished band goes over the SPI bus, and packs it for the DMA.
 *
 * A band is cut into RECT_SUB-row sub-bands. For each:
 *   scan()   x range of the non-background pixels, and a hash per TILE_W-wide tile (only tiles inside
 *            that range are read; the rest hash as plain background). Split over both cores.
 *   build()  the rectangle = this frame's range grown to last frame's (so those pixels get cleared),
 *            trimmed to the tiles whose hash changed (a still camera only sends where the model moved);
 *            neighbours merged when that costs few extra pixels; then packed back to back at the start
 *            of the band buffer itself, in place, so the DMA reads it without a staging copy (and with
 *            LCD_POOL_PACK the next band is drawn right after the packed bytes, see send_pool.hpp).
 * FULL_SEND (fast parallel buses): every band whole, no scan.
 * BBOX_DEBUG: a red column at each sent rectangle's left / right edge (erased again next frame).
 * HUD_SPLIT: tiles right of a zone edge (the HUD box, set_zone) are left out of the main rectangle and
 *            sent as one rectangle of their own per band (their changed tiles), so the HUD at the screen
 *            edge no longer stretches the model's rectangle to the right edge.
 */
#pragma once
#include <stdint.h>
#include "core/config.hpp"
#include "platform/esp32/lcd_ili9341.h"

#ifndef RECT_SUB
#define RECT_SUB 20          /* rows per sub-rectangle (16: more ISR load than DMA saved) */
#endif
#ifndef RECT_MERGE_PX
#define RECT_MERGE_PX 600    /* merge neighbours when that sends at most this many extra pixels */
#endif
#ifndef BBOX_DEBUG
#define BBOX_DEBUG 1
#endif
#ifndef HUD_SPLIT
#define HUD_SPLIT 1          /* the HUD box goes out as its own rectangle (set_zone) */
#endif

namespace mmd {

class BandPresenter {
public:
  static constexpr int kSubs = (cfg::kBandLines + RECT_SUB - 1) / RECT_SUB;
  static constexpr int kTileW = 16, kTiles = cfg::kWidth / kTileW;
#ifdef FULL_SEND
  static constexpr bool kFullSend = true;
#else
  static constexpr bool kFullSend = false;
#endif

  /* SPI transactions one band can need: each rectangle is cut into RECT_CHUNK_BYTES pieces, at worst full
     width (merged rectangles never need more pieces than their sub-bands would) */
  static constexpr int kRowsPerChunk = RECT_CHUNK_BYTES / (cfg::kWidth * 2) > 0 ? RECT_CHUNK_BYTES / (cfg::kWidth * 2) : 1;
  static constexpr int kZoneTiles = HUD_SPLIT ? 5 : 0;   /* widest zone (tiles), for the pack scratch */
  static constexpr int kMaxRects = kFullSend ? 1 : kSubs * (HUD_SPLIT ? 2 : 1);
  static constexpr int kMaxTrans = kFullSend ? (cfg::kBandLines + kRowsPerChunk - 1) / kRowsPerChunk
                                             : kSubs * ((RECT_SUB + kRowsPerChunk - 1) / kRowsPerChunk) + (HUD_SPLIT ? kSubs : 0);
  static_assert(kMaxTrans <= LCD_MAXTRANS, "LCD_MAXTRANS too small for a band's rectangles");

  void init(uint16_t *scratch_band);   /* scratch: any band buffer (overwritten) */
  /* sub-bands [j0, j1) of band `band` in buf (both cores take half) */
  void scan(const uint16_t *buf, int band, int j0, int j1);
  /* rectangles to send for the band (packed into buf, screen coordinates); returns how many */
  int build(int band, uint16_t *buf, lcd_rect_t *out, int64_t *bytes);
  /* build() in two steps: plan() decides the rectangles (band coordinates; BBOX_DEBUG paints its columns
     into buf), pack() moves their pixels to the start of buf and sets px / screen y. Between the two, the
     packed size (packed_bytes) is known, so SendPool can hand the rest of the area to the next band. */
  int plan(int band, uint16_t *buf, lcd_rect_t *out);
  int packed_bytes(const lcd_rect_t *rc, int nr) const;
  /* compact: full-width rectangles move up to the previous one's end too (an extra copy, a smaller pack) */
  void set_compact(bool c) { compact_ = c; }
  void pack(int band, uint16_t *buf, lcd_rect_t *rc, int nr, int64_t *bytes);
  /* HUD_SPLIT: screen rows [y0, y1), columns from x0 to the right edge (rounded down to a tile, at most
     kZoneTiles tiles) are sent apart from the rest. Call before the first scan. */
  void set_zone(int y0, int y1, int x0);

private:
  int sxmin_[cfg::kBands][kSubs], sxmax_[cfg::kBands][kSubs];   /* last frame's range */
  int dbgl_[cfg::kBands][kSubs], dbgr_[cfg::kBands][kSubs];     /* last frame's debug columns (-1: none) */
  volatile int slo_[kSubs], shi_[kSubs], tlo_[kSubs], thi_[kSubs], zlo_[kSubs], zhi_[kSubs];
  int zy0_ = 0, zy1_ = 0, zt0_ = kTiles;   /* zone rows and first zone tile (kTiles: no zone) */
  int nmain_ = 0;                          /* plan(): rectangles before the zone ones */
  bool zone_rows(int band, int j) const { return HUD_SPLIT && zt0_ < kTiles && band * cfg::kBandLines + (j + 1) * RECT_SUB > zy0_ && band * cfg::kBandLines + j * RECT_SUB < zy1_; }
  uint16_t zscratch_[HUD_SPLIT ? kZoneTiles * kTileW * cfg::kBandLines : 1];   /* zone pixels during pack() */
  uint32_t thash_[kFullSend ? 1 : cfg::kBands * kSubs][kTiles];
  uint32_t bg_hash_ = 0;
  bool compact_ = false;
};

}  // namespace mmd
