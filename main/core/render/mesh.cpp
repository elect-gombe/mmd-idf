#include "mesh.hpp"
#include <stdio.h>
#include <string.h>

namespace mmd {

namespace {
constexpr uint16_t kKeyLcd = to_lcd(cfg::kTexKey);

/* material of each face, in face order (materials own consecutive face ranges) */
template <class F> void for_each_face_material(const ModelData &m, F &&f) {
  int mat = 0, next = m.materials[0].num;
  for (int i = 0; i < m.nfaces; i++) {
    while (i >= next) { mat++; next += m.materials[mat].num; }
    f(i, mat);
  }
}

/* 2 x 2 average of a 256 x 256 source (flipped index 65535 - (u + (v << 8))) at (u, v), key wins */
uint16_t avg2x2(const uint16_t *src, int u, int v) {
  int r = 0, g = 0, b = 0;
  bool key = false;
  for (int k = 0; k < 4; k++) {
    const uint16_t c = src[65535 - ((u + (k & 1)) + ((v + (k >> 1)) << 8))];
    if (c == cfg::kTexKey) key = true;
    r += c >> 11; g += (c >> 5) & 63; b += c & 31;
  }
  return key ? cfg::kTexKey : (uint16_t)((((r + 2) >> 2) << 11) | (((g + 2) >> 2) << 5) | ((b + 2) >> 2));
}
}  // namespace

bool TextureSet::build(const ModelData &m, unsigned requested_half) {
  n_ = m.ntextures;
  if (n_ > kMax) { printf("TextureSet: %d textures, at most %d\n", n_, kMax); return false; }

  /* textures used per vertex; drop half-size textures that share a vertex with a full-size one */
  uint8_t *vm = (uint8_t *)mem::zalloc(m.nverts, Region::Large);   /* (internal scratch fragments the heap) */
  if (!vm) return false;
  for_each_face_material(m, [&](int i, int mat) {
    for (int j = 0; j < 3; j++) vm[m.faces[i][j]] |= (uint8_t)(1u << m.materials[mat].texture);
  });
  unsigned mask = requested_half;
  for (bool changed = true; changed;) {
    changed = false;
    for (int v = 0; v < m.nverts; v++)
      if ((vm[v] & mask) && (vm[v] & ~mask)) { mask &= ~(unsigned)vm[v]; changed = true; }
  }
  mem::free(vm);
  half_ = mask;
  printf("TEX_HALF_MASK %x -> %x\n", requested_half, mask);

  for (int t = 0; t < n_; t++) {
    const uint16_t *src = m.textures[t];
    uint16_t *dst = mem::alloc_array<uint16_t>(65536, Region::Large);
    if (!dst) { printf("TextureSet: no memory\n"); return false; }
    if (half_ >> t & 1) {
      /* the half-size texture tiled 2 x 2 over 256 x 256: the halved UVs sample it with the usual index */
      for (int v = 0; v < 256; v += 2)
        for (int u = 0; u < 256; u += 2) {
          const uint16_t c = to_lcd(avg2x2(src, u, v));
          const int hx = u >> 1, hy = v >> 1;
          for (int qy = 0; qy < 2; qy++)
            for (int qx = 0; qx < 2; qx++) dst[(hx + 128 * qx) + ((hy + 128 * qy) << 8)] = c;
        }
    } else {
      for (int i = 0; i < 65536; i++) dst[i] = to_lcd(src[65535 - i]);
    }
    bool nokey = true;
    for (int i = 0; i < 65536 && nokey; i++) nokey = dst[i] != kKeyLcd;
    tex_[t] = dst;
    nokey_[t] = nokey;
  }
  return true;
}

bool RenderMesh::build(const ModelData &m, unsigned half_mask, bool merge_uv_splits) {
  if (m.nverts > 65535 || m.nfaces > 65535) { printf("RenderMesh: model too large for 16-bit indices\n"); return false; }
  nfaces = m.nfaces;
  nverts = m.nverts;

  faces = mem::alloc_array<Face>(nfaces, Region::Large);
  uint16_t *mt = mem::alloc_array<uint16_t>(m.nmaterials, Region::Large);
  uv = mem::alloc_array<Vec2>(nverts, Region::Large);
  slot_of = mem::alloc_array<uint16_t>(nverts, Region::FastOrLarge);
  slot_src = mem::alloc_array<uint16_t>(nverts, Region::Large);
  if (!faces || !mt || !uv || !slot_of || !slot_src) return false;
  for (int i = 0; i < m.nmaterials; i++) mt[i] = m.materials[i].texture;
  mat_tex = mt;
  for_each_face_material(m, [&](int i, int mat) {
    for (int j = 0; j < 3; j++) faces[i].v[j] = (uint16_t)m.faces[i][j];
    faces[i].mat = (uint16_t)mat;
  });

  /* texel UVs ((1 - u) * 256, v * 256), halved for the half-size textures */
  for (int i = 0; i < nverts; i++) {
    uv[i].x = (1.f - m.uvs[i].x) * cfg::kTexSize;
    uv[i].y = (m.uvs[i].y) * cfg::kTexSize;
  }
  if (half_mask) {
    uint8_t *vm = (uint8_t *)mem::zalloc(nverts, Region::Large);
    if (!vm) return false;
    for (int i = 0; i < nfaces; i++)
      if (half_mask >> mat_tex[faces[i].mat] & 1) for (int j = 0; j < 3; j++) vm[faces[i].v[j]] = 1;
    for (int i = 0; i < nverts; i++) if (vm[i]) { uv[i].x *= 0.5f; uv[i].y *= 0.5f; }
    mem::free(vm);
  }

  /* transform slots. Vertices split only for their UVs (same rest position, skin index and morph offsets:
     the same screen position every frame) share one: 2314 slots for 5036 vertices in the bundled model. */
  nslots = 0;
  if (!merge_uv_splits) {
    for (int i = 0; i < nverts; i++) { slot_of[i] = (uint16_t)i; slot_src[i] = (uint16_t)i; }
    nslots = nverts;
    return true;
  }
  uint64_t *sig = mem::alloc_array<uint64_t>(nverts, Region::Large);
  int hb = 1;
  while ((1 << hb) < 2 * nverts) hb++;
  const int hn = 1 << hb;
  uint16_t *tab = mem::alloc_array<uint16_t>(hn, Region::Large);
  if (!sig || !tab) return false;
  for (int i = 0; i < nverts; i++) sig[i] = 1469598103934665603ull;
  for (int mo = 0; mo < m.nmorphs; mo++)   /* morph membership and offsets, FNV-folded per vertex */
    for (uint32_t k = 0; k < m.morphs[mo].count; k++) {
      const mmd_morph_item_t &it = m.morph_items[m.morphs[mo].start + k];
      uint32_t w[4] = {(uint32_t)mo, 0, 0, 0};
      memcpy(&w[1], it.d, 12);
      for (int q = 0; q < 4; q++) { sig[it.v] ^= w[q]; sig[it.v] *= 1099511628211ull; }
    }
  for (int i = 0; i < hn; i++) tab[i] = 0xFFFF;
  const Vec3 *p = m.rest_positions;
  for (int i = 0; i < nverts; i++) {
    uint32_t pb[3];
    memcpy(pb, &p[i], 12);
    const uint64_t h = sig[i] ^ (pb[0] * 0x9E3779B97F4A7C15ull) ^ ((uint64_t)pb[1] << 21) ^ ((uint64_t)pb[2] << 42) ^
                       ((uint64_t)m.skin_index[i] * 0xC2B2AE3D27D4EB4Full);
    uint32_t s = (uint32_t)(h ^ (h >> 29)) & (hn - 1);
    for (;;) {
      const uint16_t r = tab[s];
      if (r == 0xFFFF) { tab[s] = (uint16_t)i; slot_src[nslots] = (uint16_t)i; slot_of[i] = (uint16_t)nslots++; break; }
      if (sig[r] == sig[i] && m.skin_index[r] == m.skin_index[i] && !memcmp(&p[r], &p[i], 12)) { slot_of[i] = slot_of[r]; break; }
      s = (s + 1) & (hn - 1);
    }
  }
  mem::free(sig);
  mem::free(tab);
  printf("uniq verts: %d of %d\n", nslots, nverts);
  return true;
}

}  // namespace mmd
