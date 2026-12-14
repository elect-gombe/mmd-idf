#include "band_presenter.hpp"
#include <string.h>
#include "core/platform.hpp"

namespace mmd {

namespace {
constexpr int W = cfg::kWidth, N = cfg::kBandLines;
constexpr uint32_t kBg2 = (uint32_t)cfg::kBackground << 16 | cfg::kBackground;   /* two background pixels */

MMD_HOT uint32_t tile_hash(const uint16_t *buf, int y0, int y1, int t) {
  uint32_t h0 = 0x811c9dc5u, h1 = 0x2545f491u;
  for (int y = y0; y < y1; y++) {
    const uint32_t *w = (const uint32_t *)(buf + y * W + t * BandPresenter::kTileW);
    /* a multiply alone only carries changes upwards (two flips of one high bit cancelled, seen on the
       device): fold the high half back after each word */
    for (int k = 0; k < BandPresenter::kTileW / 2; k += 2) {
      h0 = (h0 ^ w[k]) * 0x9E3779B1u; h0 ^= h0 >> 16;
      h1 = (h1 ^ w[k + 1]) * 0x85EBCA77u; h1 ^= h1 >> 16;
    }
  }
  return h0 ^ (h1 * 0xC2B2AE3Du) ^ (uint32_t)y0;
}

/* forward copy, d <= s (may overlap): words when both share 4-byte alignment */
MMD_HOT void copy_fwd16(uint16_t *d, const uint16_t *s, int n) {
  if ((((uintptr_t)d ^ (uintptr_t)s) & 2) == 0) {
    if (((uintptr_t)d & 2) && n > 0) { *d++ = *s++; n--; }
    uint32_t *dw = (uint32_t *)d;
    const uint32_t *sw = (const uint32_t *)s;
    const int nw = n >> 1;
    for (int i = 0; i < nw; i++) dw[i] = sw[i];
    d += nw * 2; s += nw * 2; n &= 1;
  }
  for (int i = 0; i < n; i++) d[i] = s[i];
}
}  // namespace

void BandPresenter::init(uint16_t *scratch) {
  for (int b = 0; b < cfg::kBands; b++)
    for (int j = 0; j < kSubs; j++) { sxmin_[b][j] = 0; sxmax_[b][j] = W - 1; dbgl_[b][j] = dbgr_[b][j] = -1; }
  for (int i = 0; i < W * RECT_SUB; i++) scratch[i] = cfg::kBackground;
  bg_hash_ = tile_hash(scratch, 0, RECT_SUB, 0);   /* a background tile, without the row term */
}

MMD_HOT void BandPresenter::scan(const uint16_t *buf, int band, int j0, int j1) {
  for (int j = j0; j < j1; j++) {
    int lo = W, hi = -1;
    const int y1 = (j + 1) * RECT_SUB > N ? N : (j + 1) * RECT_SUB;
    /* two pixels per word (rows start word aligned; pixel 2k is the low half) */
    for (int y = j * RECT_SUB; y < y1; y++) {
      const uint32_t *rw = (const uint32_t *)(buf + y * W);
      int xw = 0;
      const int lw = (lo + 1) >> 1;   /* words holding a pixel left of lo */
      while (xw + 4 <= lw && ((rw[xw] ^ kBg2) | (rw[xw + 1] ^ kBg2) | (rw[xw + 2] ^ kBg2) | (rw[xw + 3] ^ kBg2)) == 0) xw += 4;
      while (xw < lw && rw[xw] == kBg2) xw++;
      if (xw < lw) { const int x = 2 * xw + ((rw[xw] & 0xffff) == cfg::kBackground); if (x < lo) lo = x; }
      else if (lw == W / 2) continue;   /* the whole row is background */
      xw = W / 2 - 1;
      while (xw >= 3 && 2 * (xw - 3) + 1 > hi && ((rw[xw] ^ kBg2) | (rw[xw - 1] ^ kBg2) | (rw[xw - 2] ^ kBg2) | (rw[xw - 3] ^ kBg2)) == 0) xw -= 4;
      while (2 * xw + 1 > hi && rw[xw] == kBg2) xw--;   /* words holding a pixel right of hi */
      if (xw >= 0 && 2 * xw + 1 > hi) { const int x = 2 * xw + 1 - ((rw[xw] >> 16) == cfg::kBackground); if (x > hi) hi = x; }
    }
    slo_[j] = lo; shi_[j] = hi;
    if (kFullSend) continue;
    uint32_t *ph = thash_[band * kSubs + j];
    const int u0 = lo / kTileW, u1 = hi / kTileW, zt = zone_rows(band, j) ? zt0_ : kTiles;
    int clo = kTiles, chi = -1, zl = kTiles, zh = -1;
    for (int t = 0; t < kTiles; t++) {
      const uint32_t h = (hi < lo || t < u0 || t > u1) ? bg_hash_ ^ (uint32_t)(j * RECT_SUB) : tile_hash(buf, j * RECT_SUB, y1, t);
      if (h != ph[t]) {
        ph[t] = h;
        if (t >= zt) { if (t < zl) zl = t; zh = t; }
        else { if (t < clo) clo = t; chi = t; }
      }
    }
    tlo_[j] = clo * kTileW;
    thi_[j] = chi < 0 ? -1 : chi * kTileW + kTileW - 1;
    zlo_[j] = zl * kTileW;
    zhi_[j] = zh < 0 ? -1 : zh * kTileW + kTileW - 1;
  }
}

int BandPresenter::build(int band, uint16_t *buf, lcd_rect_t *rc, int64_t *bytes) {
  const int nr = plan(band, buf, rc);
  pack(band, buf, rc, nr, bytes);
  return nr;
}

int BandPresenter::packed_bytes(const lcd_rect_t *rc, int nr) const {
  int d = 0;   /* pixels: where pack() ends */
  for (int i = 0; i < nr; i++) {
    const int w = rc[i].x1 - rc[i].x0 + 1;
    d = (w == W && !compact_) ? (rc[i].y + rc[i].rows) * W : d + w * rc[i].rows;
  }
  return d * 2;
}

void BandPresenter::set_zone(int y0, int y1, int x0) {
  int t = x0 / kTileW;
  if (t < kTiles - kZoneTiles) t = kTiles - kZoneTiles;
  zy0_ = y0; zy1_ = y1; zt0_ = HUD_SPLIT ? t : kTiles;
}

int BandPresenter::plan(int band, uint16_t *buf, lcd_rect_t *rc) {
  int nr = 0;
  if (kFullSend) {
#ifndef FULL_SEND_ROWS
#define FULL_SEND_ROWS DRAW_NLINES   /* < band: times a faster bus (the picture is then wrong) */
#endif
    rc[0].x0 = 0; rc[0].x1 = W - 1; rc[0].y = 0; rc[0].rows = FULL_SEND_ROWS; nr = 1;
    nmain_ = 1;
  } else {
    for (int j = 0; j < kSubs; j++) {
      const int lo = slo_[j], hi = shi_[j], ry = j * RECT_SUB, rr = (j + 1) * RECT_SUB > N ? N - ry : RECT_SUB;
      int x0 = lo, x1 = hi;
      if (sxmax_[band][j] >= sxmin_[band][j]) {
        if (sxmin_[band][j] < x0) x0 = sxmin_[band][j];
        if (sxmax_[band][j] > x1) x1 = sxmax_[band][j];
      }
      sxmin_[band][j] = lo; sxmax_[band][j] = hi;
      if (tlo_[j] > x0) x0 = tlo_[j];   /* only the changed tiles of that range */
      if (thi_[j] < x1) x1 = thi_[j];
      const int zx = zone_rows(band, j) ? zt0_ * kTileW : W;   /* the zone's columns go out on their own */
      if (x1 > zx - 1) x1 = zx - 1;
      bool erase_only = false;
      if (x1 < x0) {   /* nothing changed: the LCD shows it already ... */
        if (BBOX_DEBUG && dbgl_[band][j] >= 0) {
          /* ... except last frame's debug columns, drawn after the hashes: send just that span */
          x0 = dbgl_[band][j]; x1 = dbgr_[band][j];
          dbgl_[band][j] = dbgr_[band][j] = -1;
          erase_only = true;
        } else {
          continue;
        }
      }
      if (!erase_only) {
        x0--; x1++;   /* the debug columns sit one pixel outside the range */
        if (x0 < 0) x0 = 0;
        if (x1 > zx - 1) x1 = zx - 1;
        if (BBOX_DEBUG) {
          for (int y = ry; y < ry + rr; y++) { buf[y * W + x0] = to_lcd(0xF800); buf[y * W + x1] = to_lcd(0xF800); }
          const int ol = dbgl_[band][j], orr = dbgr_[band][j];
          dbgl_[band][j] = x0; dbgr_[band][j] = x1;
          if (ol >= 0) { if (ol < x0) x0 = ol; if (orr > x1) x1 = orr; }   /* erase last frame's columns */
        }
      }
      if (nr > 0) {   /* merge with the previous sub-band when cheap */
        lcd_rect_t &p = rc[nr - 1];
        if (p.y + p.rows == ry) {
          const int mx0 = p.x0 < x0 ? p.x0 : x0, mx1 = p.x1 > x1 ? p.x1 : x1;
          const int sep = (p.x1 - p.x0 + 1) * p.rows + (x1 - x0 + 1) * rr, mer = (mx1 - mx0 + 1) * (p.rows + rr);
          if (mer - sep <= RECT_MERGE_PX) { p.x0 = mx0; p.x1 = mx1; p.rows += rr; continue; }
        }
      }
      rc[nr].x0 = x0; rc[nr].x1 = x1; rc[nr].y = ry; rc[nr].rows = rr; nr++;
    }
    nmain_ = nr;
    /* the zone: one rectangle over its changed tiles of every sub-band that changed (the sub-bands between
       included) */
    int zx0 = W, zx1 = -1, zr0 = N, zr1 = 0;
    for (int j = 0; HUD_SPLIT && j < kSubs; j++) {
      if (!zone_rows(band, j) || zhi_[j] < zlo_[j]) continue;
      const int ry = j * RECT_SUB, rr = (j + 1) * RECT_SUB > N ? N - ry : RECT_SUB;
      if (zlo_[j] < zx0) zx0 = zlo_[j];
      if (zhi_[j] > zx1) zx1 = zhi_[j];
      if (ry < zr0) zr0 = ry;
      if (ry + rr > zr1) zr1 = ry + rr;
    }
    if (zx1 >= zx0) { rc[nr].x0 = zx0; rc[nr].x1 = zx1; rc[nr].y = zr0; rc[nr].rows = zr1 - zr0; nr++; }
  }
  return nr;
}

void BandPresenter::pack(int band, uint16_t *buf, lcd_rect_t *rc, int nr, int64_t *bytes) {
  /* in place, back to back from the start of the buffer (packed_bytes() of it; SendPool hands the rest
     to the next band): a row's destination never lies past its source, so a forward pass is safe (the ROM
     memmove crawls on overlapping ranges). A full-width rectangle is one block (rows already adjacent):
     left where it is unless compact (then it moves up to the previous one's end). */
  /* zone rectangles (after nmain_) lie beside the main ones in the same rows, so the forward pass over
     the main ones can overwrite them: copy them out first, back after the main ones */
  uint16_t *z = zscratch_;
  for (int i = nmain_; i < nr; i++) {
    const int w = rc[i].x1 - rc[i].x0 + 1;
    for (int k = 0; k < rc[i].rows; k++) { memcpy(z, buf + (size_t)(rc[i].y + k) * W + rc[i].x0, w * 2); z += w; }
  }
  z = zscratch_;
  uint16_t *d = buf;
  for (int i = 0; i < nr; i++) {
    const int w = rc[i].x1 - rc[i].x0 + 1;
    rc[i].px = d;
    if (i >= nmain_) {
      memcpy(d, z, (size_t)w * rc[i].rows * 2); z += w * rc[i].rows; d += w * rc[i].rows;
      rc[i].y += band * N;
      *bytes += (int64_t)w * rc[i].rows * 2;
      continue;
    }
    if (w == W && !compact_) {
      rc[i].px = buf + (size_t)rc[i].y * W;
      d = rc[i].px + (size_t)rc[i].rows * W;
    } else if (w == W) {
      const uint16_t *sp = buf + (size_t)rc[i].y * W;
      if (d != sp) copy_fwd16(d, sp, W * rc[i].rows);
      d += (size_t)W * rc[i].rows;
    } else {
      for (int k = 0; k < rc[i].rows; k++) {
        const uint16_t *sp = buf + (size_t)(rc[i].y + k) * W + rc[i].x0;
        if (d != sp) copy_fwd16(d, sp, w);
        d += w;
      }
    }
    rc[i].y += band * N;
    *bytes += (int64_t)w * rc[i].rows * 2;
  }
}

}  // namespace mmd
