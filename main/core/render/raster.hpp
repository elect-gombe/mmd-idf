/*
 * Triangle rasteriser: affine texture mapping, 16-bit z, one band of rows at a time.
 *
 * RasterTri replaces the old `texturetriangle : public triangle` pair. The base class only contributed
 * fields (most of which the textured path did not use) and the derived class hid every method with a
 * different signature, so the hierarchy described nothing. RasterTri is a flat value type holding exactly
 * the state the edge walk needs; it is copied into the TrianglePool when it runs on into the next band.
 *
 * Per triangle:  setup()  snaps the vertices, sorts them by row, computes the edge slopes (x for both
 *                         edges, z / uv for the left one) and the z / uv plane gradient along x
 *                draw()   walks rows of one band: left edge carries z / uv, each row steps along x by the
 *                         plane gradient; returns true when the triangle is finished
 * The span loop is specialised (template) for "needs x clip" and "texture has key texels".
 */
#pragma once
#include <stdint.h>
#include "../config.hpp"
#include "../math/vec.hpp"
#include "../platform.hpp"

namespace mmd {

/* LCD-ready texture: texel (u, v) at tx[u + (v << 8)], already in draw-buffer byte order */
struct TexRef {
  const uint16_t *tx;
  bool nokey;   /* no texel is the transparent key: spans skip the alpha test */
};

class RasterTri {
public:
  /* v: screen-space vertices (x, y in pixels; their x, y are snapped to whole pixels in place, which the
     near-plane split relies on). Returns false when nothing of the triangle is on screen. */
  bool setup(Vec4 v[3], const TexRef &tex, const Vec2 uv[3]);
  /* draws the rows of band `band_y` (its first screen row) into z / color (the band's buffers, row 0 =
     band_y); returns true when the triangle has no rows left */
  bool draw(uint16_t *z, uint16_t *color, int band_y);
  /* triangle whose snapped vertices share one row: one span, no set-up. Returns false (touching nothing)
     when that row is not in this band; the caller then sets it up normally. */
  static bool draw_flat(const Vec4 v[3], const TexRef &tex, const Vec2 uv[3], uint16_t *z, uint16_t *color,
                                int band_y);

  /* the reciprocal table setup() / draw() index; call once before rendering */
  static void init_tables();

private:
  enum : uint8_t { kInside = 1, kNoKey = 2 };
  const uint16_t *tx_;
  float xr_, xl_;           /* right / left edge x at the next row to draw */
  Vec2 uvl_;                /* left edge uv */
  float dxr_[2], dxl_[2];   /* per phase (0: above the middle vertex, 1: below) */
  Vec2 duvl_[2];
  Vec2 guv_;                /* uv step along x (plane gradient) */
  int32_t gz_;              /* z step along x, 16.16 */
  int16_t dzl_[2];
  uint16_t zl_;             /* left edge z, 16 bit */
  int32_t ymid_;            /* middle vertex row (may lie above the screen) */
  uint16_t ymin_, ymax_, yno_;
  uint8_t phase_, flags_;
};

}  // namespace mmd
