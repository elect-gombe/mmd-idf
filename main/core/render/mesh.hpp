/*
 * Start-up preparation of the model for the renderer (all done once, nothing here runs per frame).
 *
 *   TextureSet   LCD-ready texture copies: index flipped to tx[u + (v << 8)], draw-buffer byte order, the
 *                TEX_HALF_MASK textures replaced by their 2 x 2 average tiled 2 x 2 (sampled through halved
 *                UVs, a quarter of the cache lines), and a per-texture "has no key texel" flag.
 *   RenderMesh   faces repacked to 8 bytes (3 indices + material), vertices that differ only in their UV
 *                merged into one transform slot, per-vertex UVs in texels.
 */
#pragma once
#include <stdint.h>
#include "../model/model.hpp"
#include "../platform.hpp"
#include "raster.hpp"

namespace mmd {

class TextureSet {
public:
  /* requested_half: bit t = store texture t at half resolution. A texture sharing a vertex with a
     full-size one cannot be halved (the vertex has one UV) and is dropped from the mask. */
  bool build(const ModelData &m, unsigned requested_half);
  TexRef ref(int t) const { return TexRef{tex_[t], nokey_[t]}; }
  unsigned half_mask() const { return half_; }
  int count() const { return n_; }

private:
  static constexpr int kMax = 32;
  const uint16_t *tex_[kMax] = {};
  bool nokey_[kMax] = {};
  unsigned half_ = 0;
  int n_ = 0;
};

struct Face { uint16_t v[3]; uint16_t mat; };

class RenderMesh {
public:
  bool build(const ModelData &m, unsigned half_mask, bool merge_uv_splits);

  int nfaces = 0, nverts = 0;
  int nslots = 0;                  /* transform slots (== nverts without merging) */
  Face *faces = nullptr;           /* PSRAM: read once per face per frame */
  uint16_t *slot_of = nullptr;     /* vertex -> transform slot (internal RAM: 3 random reads per face) */
  uint16_t *slot_src = nullptr;    /* transform slot -> source vertex (read in order) */
  Vec2 *uv = nullptr;              /* per vertex, in texels */
  const uint16_t *mat_tex = nullptr;   /* material -> texture index */
};

}  // namespace mmd
