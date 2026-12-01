/*
 * Triangle set-up and the band-limited edge walk (see raster.hpp).
 *
 * The arithmetic is the measured-fastest variant of the old texturepoly.cpp (TRI_GRAD, X_INSIDE,
 * NOKEY_SPANS, hand-written LOOPGTZ span on Xtensa) with every expression kept in its original order:
 * the host regression (tools/regress.py) checks the output is pixel-identical to the pre-refactor code.
 */
#include "raster.hpp"
#include <type_traits>
#include "../math/fastmath.hpp"

namespace mmd {

namespace {
constexpr int W = cfg::kWidth, H = cfg::kHeight, N = cfg::kBandLines;
constexpr uint16_t kKeyLcd = to_lcd(cfg::kTexKey);

/* 1/n for whole n: span widths (rows average ~3 px, the reciprocal chain cost more than the pixels) and
   the row counts of triangle edges (vertex rows are snapped to integers) */
constexpr int kRcpN = (W > H ? W : H) + 2;
float g_rcp[kRcpN];

MMD_FORCEINLINE float rcp_rows(float d) {
  const int n = (int)d;
  return n < kRcpN ? g_rcp[n] : frecip(d);
}

/* texel index: textures are 256 x 256 (TEX_HALF_MASK halves UVs instead of the texture size) */
#define MMD_TEX_IDX_ASM "slli %[t0], %[t0], 8\n" "extui %[t0], %[t0], 0, 16\n" "extui %[t1], %[t1], 0, 8\n"

/* pixels sx .. ex-1 of one row; z / uv are those of the pixel before sx and step by dz / duv per pixel.
   CLIP: clip to the screen (false when the caller knows the row is inside). KEY: alpha test. */
template <bool CLIP, bool KEY>
MMD_FORCEINLINE void span(uint16_t *zrow, uint16_t *crow, int sx, int ex, int zv, Vec2 uv, int dz, const Vec2 &duv,
                          const uint16_t *tx) {
  if (CLIP) {
    if (sx >= W) return;
    if (sx < 0) {
      zv -= sx * dz;
      uv -= duv * sx;
      sx = 0;
    }
    if (ex < 0) return;
    if (ex >= W) ex = W - 1;
  }
#if defined(__XTENSA__)
  if constexpr (cfg::kSpanAsm) {
    /* LOOPGTZ on the pixel count (GCC derived it from an end pointer in six instructions a row and
       branched around empty rows); otherwise the instructions GCC emits for the C loop below */
    uint16_t *zp = zrow + sx, *bp = crow + sx;
    const int n = ex - sx;
    float ux = uv.x, uy = uv.y;
    int t0, t1;
    if (KEY) {
      __asm__ volatile(
          "loopgtz %[n], 1f\n"
          "l16ui %[t0], %[zp], 0\n"
          "add %[zv], %[zv], %[dz]\n"
          "add.s %[ux], %[ux], %[du]\n"
          "add.s %[uy], %[uy], %[dv]\n"
          "bge %[zv], %[t0], 2f\n"
          "trunc.s %[t0], %[uy], 0\n"
          "trunc.s %[t1], %[ux], 0\n"
          MMD_TEX_IDX_ASM
          "add %[t0], %[t0], %[t1]\n"
          "addx2 %[t0], %[t0], %[tx]\n"
          "l16ui %[t0], %[t0], 0\n"
          "beq %[t0], %[key], 2f\n"
          "s16i %[zv], %[zp], 0\n"
          "s16i %[t0], %[bp], 0\n"
          "2:\n"
          "addi %[zp], %[zp], 2\n"
          "addi %[bp], %[bp], 2\n"
          "1:\n"
          : [zp] "+r"(zp), [bp] "+r"(bp), [zv] "+r"(zv), [ux] "+f"(ux), [uy] "+f"(uy), [t0] "=&r"(t0), [t1] "=&r"(t1)
          : [n] "r"(n), [dz] "r"(dz), [du] "f"(duv.x), [dv] "f"(duv.y), [tx] "r"(tx), [key] "r"((int)kKeyLcd)
          : "memory");
    } else {
      __asm__ volatile(
          "loopgtz %[n], 1f\n"
          "l16ui %[t0], %[zp], 0\n"
          "add %[zv], %[zv], %[dz]\n"
          "add.s %[ux], %[ux], %[du]\n"
          "add.s %[uy], %[uy], %[dv]\n"
          "bge %[zv], %[t0], 2f\n"
          "trunc.s %[t0], %[uy], 0\n"
          "trunc.s %[t1], %[ux], 0\n"
          MMD_TEX_IDX_ASM
          "add %[t0], %[t0], %[t1]\n"
          "addx2 %[t0], %[t0], %[tx]\n"
          "l16ui %[t0], %[t0], 0\n"
          "s16i %[zv], %[zp], 0\n"
          "s16i %[t0], %[bp], 0\n"
          "2:\n"
          "addi %[zp], %[zp], 2\n"
          "addi %[bp], %[bp], 2\n"
          "1:\n"
          : [zp] "+r"(zp), [bp] "+r"(bp), [zv] "+r"(zv), [ux] "+f"(ux), [uy] "+f"(uy), [t0] "=&r"(t0), [t1] "=&r"(t1)
          : [n] "r"(n), [dz] "r"(dz), [du] "f"(duv.x), [dv] "f"(duv.y), [tx] "r"(tx)
          : "memory");
    }
    return;
  }
#endif
#pragma GCC unroll 1
  for (int x = sx; x < ex; x++) {   /* rows average ~3 px: unrolling cost more in loop entry than it saved */
    zv += dz;
    uv += duv;
    if (zv < zrow[x]) {
      const int u = (int)(uv.x) & 0xFF, v = (int)(uv.y) & 0xFF;
      const uint16_t c = tx[u + (v << 8)];
      if (KEY && c == kKeyLcd) continue;
      zrow[x] = (uint16_t)zv;
      crow[x] = c;
    }
  }
}

/* one row between end points px1 (left) and px0 (right), z / uv sloped by the row's own width: only the
   one-row triangles of draw_flat() take this path */
MMD_FORCEINLINE void span_row(uint16_t *zrow, uint16_t *crow, float px0, float px1, uint16_t pz0, uint16_t pz1,
                              const Vec2 &pt0, const Vec2 &pt1, const uint16_t *tx) {
  const int sx = (int)(px1 - 0.01f), ex = (int)(px0 + 0.01f);
  int dz = 0;
  Vec2 duv{0, 0};
  const int w = ex - sx;
  if ((unsigned)w <= (unsigned)W + 1 && w != 0) {
    const float d = g_rcp[w];
    dz = (int)((pz0 - pz1) * d);
    duv = (pt0 - pt1) * d;
  } else if (w != 0) {   /* off-screen extremes: rows wider than the table */
    const float d = frecip1((float)w);
    dz = (int)((pz0 - pz1) * d);
    duv = (pt0 - pt1) * d;
  }
  span<true, true>(zrow, crow, sx, ex, pz1 - (dz >> 1), pt1 - duv * 0.5f, dz, duv, tx);
}
}  // namespace

void RasterTri::init_tables() {
  g_rcp[0] = 0.f;
  for (int w = 1; w < kRcpN; w++) g_rcp[w] = 1.f / (float)w;
}

MMD_HOT bool RasterTri::draw_flat(const Vec4 v[3], const TexRef &tex, const Vec2 uv[3], uint16_t *z, uint16_t *color,
                                  int band_y) {
  const float y0 = (int)(v[0].y + 0.5f);
  if (y0 >= H - 1) return true;   /* set-up would reject it: nothing to draw */
  if (y0 <= 0) return true;
  const int ymn = (int)y0;
  const int i = ymn > band_y ? ymn - band_y : 0;
  if (i >= N) return false;
  const float x0 = (int)(v[0].x + 0.5f), x1 = (int)(v[1].x + 0.5f), x2 = (int)(v[2].x + 0.5f);
  float px0, px1;
  uint16_t pz0, pz1;
  Vec2 pt0, pt1;
  if (x1 >= x2) {
    px0 = x1; px1 = x0;
    pz0 = (uint16_t)(v[1].z * 65536); pz1 = (uint16_t)(v[0].z * 65536);
    pt0 = uv[1]; pt1 = uv[0];
  } else {
    px0 = x0; px1 = x1;
    pz0 = (uint16_t)(v[0].z * 65536); pz1 = (uint16_t)(v[1].z * 65536);
    pt0 = uv[0]; pt1 = uv[1];
  }
  span_row(z + W * i, color + W * i, px0, px1, pz0, pz1, pt0, pt1, tex.tx);
  return true;
}

MMD_HOT bool RasterTri::setup(Vec4 px[3], const TexRef &tex, const Vec2 puv[3]) {
  tx_ = tex.tx;
  yno_ = 0;
  phase_ = 0;
  for (int i = 0; i < 3; i++) {   /* snapped to pixels, written back (the near-plane split reuses them) */
    px[i].x = (int)(px[i].x + 0.5f);
    px[i].y = (int)(px[i].y + 0.5f);
  }
  int a = 0, b = 1, c = 2, t;     /* top to bottom */
  if (px[a].y > px[b].y) { t = a; a = b; b = t; }
  if (px[a].y > px[c].y) { t = a; a = c; c = t; }
  if (px[b].y > px[c].y) { t = b; b = c; c = t; }
  const float x0 = px[a].x, y0 = px[a].y, z0 = px[a].z;
  const float x1 = px[b].x, y1 = px[b].y, z1 = px[b].z;
  const float x2 = px[c].x, y2 = px[c].y, z2 = px[c].z;
  const Vec2 uv0 = puv[a], uv1 = puv[b], uv2 = puv[c];

  if (y0 >= H - 1) return false;
  if (y2 <= 0) return false;
  ymin_ = y0 < 0 ? 0 : (uint16_t)y0;
  ymax_ = (uint16_t)(y2 >= H ? H - 1 : y2);

  /* edge start points at the first drawn row (the top vertex, or the screen's top edge) */
  float top_btm_x = x0, top_mid_x = x0, top_btm_z = z0, top_mid_z = z0;
  Vec2 top_mid_uv = uv0, top_btm_uv = uv0;
  if (y0 == y1) {
    phase_ = 1;
    top_mid_x = x1; top_mid_z = z1; top_mid_uv = uv1;
  }
  if (y0 < 0) {
    if (y1 >= 0) {
      if (y0 != y1) {
        const float d_y = y1 * frecip(y0 - y1);
        top_mid_x = (x1 - x0) * d_y + x1;
        top_mid_z = (z1 - z0) * d_y + z1;
        top_mid_uv = (uv1 - uv0) * d_y + uv1;
      }
    } else if (y1 != y2) {
      const float d_y = y2 * frecip(y1 - y2);
      top_mid_x = (x2 - x1) * d_y + x2;
      top_mid_z = (z2 - z1) * d_y + z2;
      top_mid_uv = (uv2 - uv1) * d_y + uv2;
    }
    if (y0 != y2) {
      const float d_y = y2 * frecip(y0 - y2);
      top_btm_x = (x2 - x0) * d_y + x2;
      top_btm_z = (z2 - z0) * d_y + z2;
      top_btm_uv = (uv2 - uv0) * d_y + uv2;
    }
  }

  /* x slopes of all three edges; z / uv slopes only for the left edge(s) */
  const float iy_tm = y2 != y1 ? -rcp_rows(y2 - y1) : 0.f;   /* b -> c */
  const float iy_mb = y1 != y0 ? rcp_rows(y1 - y0) : 0.f;    /* a -> b */
  const float iy_tb = y2 != y0 ? rcp_rows(y2 - y0) : 0.f;    /* a -> c */
  const float d_tm = (x1 - x2) * iy_tm, d_mb = (x1 - x0) * iy_mb, d_tb = (x2 - x0) * iy_tb;
  const float split_x = y2 != y0 ? (x2 - x0) * (y1 - y0) * iy_tb + x0 : x2;
  if (x1 >= split_x) {   /* middle vertex on the right: the long edge a -> c is the left one */
    xr_ = top_mid_x;
    xl_ = top_btm_x;
    zl_ = (uint16_t)(top_btm_z * 65536);
    uvl_ = top_btm_uv;
    dxr_[1] = d_tm; dxl_[1] = d_tb;
    dxr_[0] = d_mb; dxl_[0] = d_tb;
    dzl_[1] = dzl_[0] = (int16_t)((z2 - z0) * iy_tb * 65536);
    duvl_[1] = duvl_[0] = (uv2 - uv0) * iy_tb;
  } else {               /* middle vertex on the left: a -> b, then b -> c */
    xr_ = top_btm_x;
    xl_ = top_mid_x;
    zl_ = (uint16_t)(top_mid_z * 65536);
    uvl_ = top_mid_uv;
    dxr_[1] = d_tb; dxl_[1] = d_tm;
    dxr_[0] = d_tb; dxl_[0] = d_mb;
    dzl_[1] = (int16_t)((z1 - z2) * iy_tm * 65536);
    dzl_[0] = (int16_t)((z1 - z0) * iy_mb * 65536);
    duvl_[1] = (uv1 - uv2) * iy_tm;
    duvl_[0] = (uv1 - uv0) * iy_mb;
  }

  /* plane gradient along x from the snapped vertices */
  {
    const float ax = x1 - x0, ay = y1 - y0, bx = x2 - x0, by = y2 - y0, den = ax * by - bx * ay;
    float gu = 0.f, gv = 0.f, gz = 0.f;
    if (den != 0.f) {
      const float id = frecip(den);
      gu = ((uv1.x - uv0.x) * by - (uv2.x - uv0.x) * ay) * id;
      gv = ((uv1.y - uv0.y) * by - (uv2.y - uv0.y) * ay) * id;
      gz = ((z1 - z0) * by - (z2 - z0) * ay) * id * 65536.f;
    }
    guv_ = Vec2{gu, gv};
    gz_ = (int32_t)gz;
    float xl = x0 < x1 ? x0 : x1, xr = x0 < x1 ? x1 : x0;
    if (x2 < xl) xl = x2;
    if (x2 > xr) xr = x2;
    flags_ = (uint8_t)(((xl >= 2.f && xr <= W - 3) ? kInside : 0) | (tex.nokey ? kNoKey : 0));
  }
  ymid_ = (int32_t)y1;
  return true;
}

MMD_HOT bool RasterTri::draw(uint16_t *zb, uint16_t *cb, int band_y) {
  /* walk state in locals (the pooled object may sit in PSRAM); written back only when the triangle runs
     on into the next band */
  int ph = phase_, yn = yno_;
  const int ymn = ymin_, ymx = ymax_, ymid = ymid_;
  float dxr = dxr_[ph], dxl = dxl_[ph];
  int16_t dzl = dzl_[ph];
  Vec2 duvl = duvl_[ph];
  const uint16_t *tx = tx_;
  const Vec2 guv = guv_;
  const int gz = gz_;

  int i = 0;   /* first row of the band this call draws */
  if (ymn + yn > band_y) {
    i = ymn - band_y;
    zb += W * i;
    cb += W * i;
  }
  /* row ends carried with their rounding bias, z / uv half a step back: a row starts with two
     conversions and no arithmetic */
  float lx = xl_ - 0.01f, rx = xr_ + 0.01f;
  int zs = zl_ - (gz >> 1);
  Vec2 us = uvl_ - guv * 0.5f;

  auto rows = [&](auto clipc, auto keyc) __attribute__((always_inline)) -> bool {
    constexpr bool C = decltype(clipc)::value, K = decltype(keyc)::value;
    const int y = ymn + yn;
    const int total = ymx - y + 1 > 1 ? ymx - y + 1 : 1;   /* rows left in the triangle (>= 1) */
    const int room = N - i;
    const bool finishes = total <= room;
    int left = finishes ? total : room;
    auto run = [&](int n) __attribute__((always_inline)) {
      for (; n > 0; n--) {
        span<C, K>(zb, cb, (int)lx, (int)rx, zs, us, gz, guv, tx);
        rx += dxr; lx += dxl; zs += dzl; us += duvl;
        zb += W; cb += W;
      }
    };
    if (ph == 0) {
      int n0 = ymid - y + 1;   /* rows up to and including the middle vertex's */
      if (n0 < 1) n0 = 1;
      if (n0 <= left) {
        run(n0 - 1);
        span<C, K>(zb, cb, (int)lx, (int)rx, zs, us, gz, guv, tx);
        ph = 1;                /* the step after the middle row takes the lower edges' slopes */
        dxr = dxr_[1]; dxl = dxl_[1]; dzl = dzl_[1]; duvl = duvl_[1];
        rx += dxr; lx += dxl; zs += dzl; us += duvl;
        zb += W; cb += W;
        yn += n0; left -= n0;
      }
    }
    run(left);
    yn += left;
    return finishes;
  };

  using T = std::true_type;
  using F = std::false_type;
  const bool inside = cfg::kXInside && (flags_ & kInside);
  bool done;
  if (cfg::kNokeySpans && (flags_ & kNoKey)) done = inside ? rows(F{}, F{}) : rows(T{}, F{});
  else done = inside ? rows(F{}, T{}) : rows(T{}, T{});
  if (done) return true;

  xr_ = rx - 0.01f; xl_ = lx + 0.01f;
  zl_ = (uint16_t)(zs + (gz >> 1));
  uvl_ = us + guv * 0.5f;
  phase_ = (uint8_t)ph;
  yno_ = (uint16_t)yn;
  return false;
}

}  // namespace mmd
