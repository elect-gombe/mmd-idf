/*
 * Floor pass: a checkered stage disc on y = 0 with a soft rim and a blob shadow, painted into the pixels
 * the model left empty (z == 0xFFFF) after a band is rasterised.
 *
 * Screen -> floor is a homography (prepare() inverts it once per frame). draw() solves it exactly every
 * FLOOR_SPAN pixels and interpolates between; spans away from the shadow are filled as runs of checker
 * cells or through a rim table, so most pixels cost a compare and a store.
 */
#pragma once
#include <stdint.h>
#include "../config.hpp"
#include "../math/mat4.hpp"
#include "../platform.hpp"

namespace mmd {

class FloorPass {
public:
  static constexpr float kRadius = 14.f;   /* MMD units (the model is ~20 tall) */
  static constexpr float kCell = 2.f;

  FloorPass();
  bool enabled = true;
  /* vp: projection * view; shadow: the centre bone's world position */
  void prepare(const Mat4 &vp, Vec3 shadow);
  /* band of nlines rows starting at screen row y0; with nparts > 1 only rows with (y & 1) == part */
  MMD_NOINLINE void draw(uint16_t *color, const uint16_t *z, int y0, int nlines, int part = 0, int nparts = 1) const;

private:
  static constexpr int kRimLut = 128, kLutN = kRimLut + 2, kShLut = 256;
  bool on_ = false;
  float hi_[9];                 /* inverse homography: (nx, nz, d) = hi * (sx, sy, 1) */
  float w_[3];                  /* clip w = w0*X + w1*Z + w2 */
  int x0_, x1_, y0_, y1_;       /* screen rectangle of the disc */
  float scx_, scz_, srad2_;     /* shadow centre and radius^2 */
  uint16_t lut_[2 * kLutN];     /* per checker parity: [0] plain, [1..kRimLut] rim, [last] background */
  uint8_t g6_[2][kRimLut + 1];  /* grey level per parity and r^2 bin (shadow spans) */
  uint16_t shq_[kShLut];        /* shadow darkening (Q8) per normalised distance^2 */
  uint16_t grey_[64];           /* draw-buffer colour per grey level */
};

}  // namespace mmd
