#include "renderer.hpp"
#include <stdio.h>
#include "../math/fastmath.hpp"

namespace mmd {

namespace {
constexpr int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines, NB = cfg::kBands;
constexpr float kZNear = cfg::kZNear;

/* band of a screen y: the first b with (b + 1) * N >= y; 255 below the screen; NaN -> 0 */
MMD_FORCEINLINE uint8_t band_of(float y) {
  if (y > (float)H) return 255;
  if (!(y > 0.f)) return 0;
  const float t = y * (1.f / N);
  int b = (int)t;
  if ((float)b < t) b++;   /* ceil without libm */
  b--;
  return (uint8_t)(b < 0 ? 0 : (b > NB - 1 ? NB - 1 : b));
}

struct XV { float x, y, z, w; uint8_t band; };
MMD_FORCEINLINE XV project(const Mat4 &M, const Vec3 &p) {
  XV o;
  const float x = p.x * M.m[0] + M.m[4] * p.y + p.z * M.m[8] + M.m[12];
  const float y = p.x * M.m[1] + M.m[5] * p.y + p.z * M.m[9] + M.m[13];
  const float z = p.x * M.m[2] + M.m[6] * p.y + p.z * M.m[10] + M.m[14];
  const float w = p.x * M.m[3] + M.m[7] * p.y + p.z * M.m[11] + M.m[15];
  const float rw = frecip(w);
  o.x = x * rw * W + W / 2;
  o.y = y * rw * H + H / 2;
  o.z = z * rw;
  o.w = w;
  o.band = band_of(o.y);
  return o;
}

/* entirely left / right of the screen, or back-facing */
MMD_FORCEINLINE bool invisible(const Vec4 *a, const Vec4 *b, const Vec4 *c) {
  if ((0 > a->x && 0 > b->x && 0 > c->x) || (W <= a->x && W <= b->x && W <= c->x)) return true;
  const float p1x = b->x - a->x, p1y = b->y - a->y, p2x = c->x - a->x, p2y = c->y - a->y;
  return p1x * p2y - p1y * p2x < 0;
}

MMD_FORCEINLINE int part_begin(int n, int part, int nparts) { return part * n / nparts; }
}  // namespace

/* ---------------------------------------------------------------- pool */
bool TrianglePool::init(long fast_reserve) {
  constexpr int ng = (kSlots + kGroup - 1) / kGroup;
  for (int n = 0; n < ng; n++) {
    /* internal groups taken alternately from both ends: worker 0 fills from the bottom, worker 1 from
       the top, so both find their first slots in fast RAM */
    const int i = (n & 1) ? ng - 1 - n / 2 : n / 2;
    RasterTri *g = nullptr;
    if (fast_reserve >= 0 && mem::fast_free() > (size_t)fast_reserve)
      g = mem::alloc_array<RasterTri>(kGroup, Region::Fast);
    if (!g) g = mem::alloc_array<RasterTri>(kGroup, Region::Large);
    if (!g) return false;
    group_[i] = g;
  }
  return true;
}
int TrianglePool::fast_groups() const {
  int n = 0;
  for (RasterTri *g : group_) n += mem::is_fast(g);
  return n;
}

/* ---------------------------------------------------------------- set-up */
bool Renderer::init(const ModelData &m, const RenderOptions &opt) {
  model_ = &m;
  RasterTri::init_tables();
  /* the per-frame index arrays first, while internal RAM is still in one piece */
  if (!opt.external_vertex_scratch) {
    vband_ = mem::alloc_array<uint8_t>(m.nverts, Region::FastOrLarge);
    fband_ = mem::alloc_array<uint8_t>(m.nfaces, Region::FastOrLarge);
    if (!vband_ || !fband_) return false;
  }
  bin_idx_ = mem::alloc_array<uint16_t>(m.nfaces, Region::FastOrLarge);
  if (!bin_idx_) return false;
  if (!tex_.build(m, opt.tex_half_mask)) return false;
  if (!mesh_.build(m, tex_.half_mask(), opt.merge_uv_splits)) return false;
  xv_ = mem::alloc_array<Vec4>(mesh_.nslots, Region::Large, 64);
  if (!xv_) return false;
  return !opt.allocate_pool || pool_.init(opt.pool_fast_reserve);
}

/* ---------------------------------------------------------------- per frame */
/* two vertices per iteration: their transform / reciprocal / band chains are independent, so one hides
   the FPU latencies of the other; all loads before the stores (xv_ could alias them for the compiler) */
MMD_HOT void Renderer::transform(const Vec3 *pos, const Mat4 *skin, int part, int nparts) {
  const uint16_t *src = mesh_.slot_src, *bone = model_->skin_index;
  const int kb = part_begin(mesh_.nslots, part, nparts), ke = part_begin(mesh_.nslots, part + 1, nparts);
  int k = kb;
  for (; k + 1 < ke; k += 2) {
    const unsigned sa = src[k], sb = src[k + 1];
    const XV a = project(skin[bone[sa]], pos[sa]);
    const XV b = project(skin[bone[sb]], pos[sb]);
    Vec4 *o = &xv_[k];
    o[0].x = a.x; o[0].y = a.y; o[0].z = a.z; o[0].w = a.w;
    o[1].x = b.x; o[1].y = b.y; o[1].z = b.z; o[1].w = b.w;
    vband_[k] = a.band; vband_[k + 1] = b.band;
  }
  if (k < ke) {
    const unsigned sa = src[k];
    const XV a = project(skin[bone[sa]], pos[sa]);
    xv_[k].x = a.x; xv_[k].y = a.y; xv_[k].z = a.z; xv_[k].w = a.w;
    vband_[k] = a.band;
  }
}

/* counting sort of the faces into bands, split over the workers; worker 0's faces come first in a band */
MMD_HOT void Renderer::bin_count(int part, int nparts) {
  int *cnt = bin_cnt_[part];
  for (int b = 0; b < NB; b++) cnt[b] = 0;
  const Face *f = mesh_.faces;
  const uint16_t *slot = mesh_.slot_of;
  for (int i = part_begin(mesh_.nfaces, part, nparts), e = part_begin(mesh_.nfaces, part + 1, nparts); i < e; i++) {
    uint8_t b = vband_[slot[f[i].v[0]]];
    const uint8_t b1 = vband_[slot[f[i].v[1]]], b2 = vband_[slot[f[i].v[2]]];
    if (b1 < b) b = b1;
    if (b2 < b) b = b2;
    fband_[i] = b;
    if (b < NB) cnt[b]++;
  }
}
void Renderer::bin_offsets(int nparts) {
  int pos = 0;
  for (int b = 0; b < NB; b++) {
    bin_start_[b] = (uint16_t)pos;
    for (int p = 0; p < nparts; p++) { bin_pos_[p][b] = pos; pos += bin_cnt_[p][b]; }
  }
  bin_start_[NB] = (uint16_t)pos;
}
MMD_HOT void Renderer::bin_scatter(int part, int nparts) {
  int *pos = bin_pos_[part];
  for (int i = part_begin(mesh_.nfaces, part, nparts), e = part_begin(mesh_.nfaces, part + 1, nparts); i < e; i++) {
    const uint8_t b = fband_[i];
    if (b < NB) bin_idx_[pos[b]++] = (uint16_t)i;
  }
}

/* ---------------------------------------------------------------- per band */
MMD_HOT void Renderer::draw_continuing(int band, int part, int nparts, const BandTarget &t) {
  /* only triangles made in an earlier band: with band pipelining the other worker may already be
     generating this band, and a triangle it made here has drawn its rows of this band already */
  const uint8_t made_here = (uint8_t)(band + 1);
  for (int i = part; i < TrianglePool::kSlots; i += nparts) {
    const uint8_t lv = pool_.live[i];
    if (lv && lv != made_here && pool_.at(i).draw(t.z, t.color, band * N)) pool_.live[i] = 0;
  }
}

/* a new triangle is set up and drawn in a local object (internal RAM, the stack): most end inside the
   band and never touch the pool; one that runs on is copied into a free slot */
MMD_FORCEINLINE bool Renderer::set_and_draw(int &slot, int dir, int band, Vec4 v[3], const TexRef &tex, const Vec2 uv[3],
                                            const BandTarget &t) {
  RasterTri tri;
  if (!tri.setup(v, tex, uv)) return true;
  if (tri.draw(t.z, t.color, band * N)) return true;
  while (slot >= 0 && slot < TrianglePool::kSlots && pool_.live[slot]) slot += dir;
  if (slot < 0 || slot >= TrianglePool::kSlots) {
    if (!overflow_) printf("TrianglePool: more than %d triangles cross a band\n", TrianglePool::kSlots);
    overflow_ = true;
    return false;
  }
  pool_.at(slot) = tri;
  pool_.live[slot] = (uint8_t)(band + 1);
  return true;
}

MMD_HOT void Renderer::generate(int band, int part, const BandTarget &t) {
  const int dir = part ? -1 : 1;
  int slot = part ? TrianglePool::kSlots - 1 : 0;
  const int kend = bin_start_[band + 1];
  const Face *faces = mesh_.faces;
  const uint16_t *slot_of = mesh_.slot_of;
  for (;;) {
    const int kc = __atomic_fetch_add(&gen_next_, cfg::kGenChunk, __ATOMIC_RELAXED);
    if (kc >= kend) return;
    const int kce = kc + cfg::kGenChunk < kend ? kc + cfg::kGenChunk : kend;
    for (int k = kc; k < kce; k++) {
      const Face f = faces[bin_idx_[k]];
      /* tests on the transformed vertices in place: only drawn faces are copied (half are culled) */
      const Vec4 *q0 = &xv_[slot_of[f.v[0]]], *q1 = &xv_[slot_of[f.v[1]]], *q2 = &xv_[slot_of[f.v[2]]];
      const int behind = (q0->w < kZNear) + (q1->w < kZNear) + (q2->w < kZNear);
      if (behind == 3) continue;
      if (behind == 0 && invisible(q0, q1, q2)) continue;
      Vec4 v[3] = {*q0, *q1, *q2};
      Vec2 uv[3];
      for (int j = 0; j < 3; j++) uv[j] = mesh_.uv[f.v[j]];
      const TexRef tex = tex_.ref(mesh_.mat_tex[f.mat]);

      if (behind == 1) {
        /* one vertex in front of the near plane: two triangles */
        int i1, i2, i3;
        if (v[0].w < kZNear) { i1 = 0; i2 = 1; i3 = 2; }
        else if (v[1].w < kZNear) { i1 = 1; i2 = 0; i3 = 2; }
        else { i1 = 2; i2 = 0; i3 = 1; }
        const Vec2 uv_near = uv[i1];
        Vec4 v_near = v[i1];
        v_near.unproject();
        const float t1 = 1.f - (v[i1].w - kZNear) / (v[i1].w - v[i2].w);
        const float t2 = 1.f - (v[i1].w - kZNear) / (v[i1].w - v[i3].w);
        v[i2].unproject();
        v[i1] = v_near * t1 + v[i2] * (1.f - t1);
        v[i2].project();
        v[i1].project();
        uv[i1] = uv_near * t1 + uv[i2] * (1.f - t1);
        if (!set_and_draw(slot, dir, band, v, tex, uv, t)) return;
        /* second: v[] now holds the first one's snapped vertices, as it always did */
        v[i3].unproject();
        v[i2] = v_near * t2 + v[i3] * (1.f - t2);
        v[i2].project();
        v[i3].project();
        uv[i2] = uv_near * t2 + uv[i3] * (1.f - t2);
      } else if (behind == 2) {
        /* two vertices in front of the near plane: the triangle shrinks to its visible tip */
        int i1, i2, i3;
        if (v[0].w > kZNear) { i1 = 0; i2 = 1; i3 = 2; }
        else if (v[1].w > kZNear) { i1 = 1; i2 = 0; i3 = 2; }
        else { i1 = 2; i2 = 0; i3 = 1; }
        const float t1 = 1.f - (v[i1].w - kZNear) / (v[i1].w - v[i2].w);
        const float t2 = 1.f - (v[i1].w - kZNear) / (v[i1].w - v[i3].w);
        v[i1].unproject();
        v[i2].unproject();
        v[i3].unproject();
        v[i2] = v[i1] * t1 + v[i2] * (1.f - t1);
        uv[i2] = uv[i1] * t1 + uv[i2] * (1.f - t1);
        v[i3] = v[i1] * t2 + v[i3] * (1.f - t2);
        uv[i3] = uv[i1] * t2 + uv[i3] * (1.f - t2);
        v[i1].project();
        v[i2].project();
        v[i3].project();
      }
      if (behind == 0 && (int)(v[0].y + 0.5f) == (int)(v[1].y + 0.5f) && (int)(v[1].y + 0.5f) == (int)(v[2].y + 0.5f) &&
          RasterTri::draw_flat(v, tex, uv, t.z, t.color, band * N))
        continue;   /* one row: no set-up */
      if (!set_and_draw(slot, dir, band, v, tex, uv, t)) return;
    }
  }
}

}  // namespace mmd
