#include "floor.hpp"
#include <math.h>
#include "../math/fastmath.hpp"

namespace mmd {

namespace {
constexpr int W = cfg::kWidth;
constexpr float R2 = FloorPass::kRadius * FloorPass::kRadius;
constexpr float kBg = 0.516f;   /* grey of the cleared background (0x8410) */

/* checker coordinates step in 16.16 with wrap-around (near the horizon the steps are huge; signed
   overflow would be undefined, the wrapped bits are what the parity test reads) */
MMD_FORCEINLINE int32_t wadd(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }
MMD_FORCEINLINE int32_t wmul(int32_t a, int32_t b) { return (int32_t)((uint32_t)a * (uint32_t)b); }

MMD_FORCEINLINE uint16_t grey565(int g6) { return (uint16_t)(((g6 >> 1) << 11) | (g6 << 5) | (g6 >> 1)); }

/* steps until u + i*d leaves its 1.0 cell (16.16; |d| < 1.0); more than any span when d == 0 */
MMD_FORCEINLINE int cell_steps(int32_t u, int32_t d) {
  if (d > 0) return (int)((((uint32_t)u | 0xFFFFu) + 1u - (uint32_t)u + (uint32_t)d - 1u) / (uint32_t)d);
  if (d < 0) return (int)((uint32_t)(u & 0xFFFF) / (uint32_t)-d) + 1;
  return 1 << 30;
}

/* plain checker over [x, xe) as runs of one colour up to the next cell edge (parity = bit 16 of Uf ^ Vf) */
MMD_FORCEINLINE void plain_runs(uint16_t *br, const uint16_t *zr, bool open, int x, int xe, int32_t Uf, int32_t Vf,
                                int32_t dUf, int32_t dVf, uint16_t c_even, uint16_t c_odd) {
  if (dUf >= 0x10000 || dUf <= -0x10000 || dVf >= 0x10000 || dVf <= -0x10000) {   /* cells under a pixel */
    for (; x < xe; x++, Uf = wadd(Uf, dUf), Vf = wadd(Vf, dVf))
      if (open || zr[x] == 0xFFFF) br[x] = (Uf ^ Vf) & 0x10000 ? c_odd : c_even;
    return;
  }
  while (x < xe) {
    const int n = xe - x;
    int m = n;
    const int32_t ul = wadd(Uf, wmul(n - 1, dUf)), vl = wadd(Vf, wmul(n - 1, dVf));
    if ((ul ^ Uf) >> 16) { const int c = cell_steps(Uf, dUf); if (c < m) m = c; }
    if ((vl ^ Vf) >> 16) { const int c = cell_steps(Vf, dVf); if (c < m) m = c; }
    const uint16_t c = (Uf ^ Vf) & 0x10000 ? c_odd : c_even;
    uint16_t *p = br + x;
    if (open) for (int i = 0; i < m; i++) p[i] = c;
    else for (int i = 0; i < m; i++) if (zr[x + i] == 0xFFFF) p[i] = c;
    x += m; Uf = wadd(Uf, wmul(m, dUf)); Vf = wadd(Vf, wmul(m, dVf));
  }
}
}  // namespace

FloorPass::FloorPass() {
  const float R2in = 0.55f * R2, lk = kRimLut / (R2 - R2in), ir2 = 1.f / R2;
  for (int p = 0; p < 2; p++) {
    const float base = p ? 0.80f : 0.68f;
    uint16_t *l = lut_ + p * kLutN;
    l[0] = to_lcd(grey565((int)(base * 63.f)));
    g6_[p][0] = (uint8_t)(int)(base * 63.f);
    for (int i = 0; i < kRimLut; i++) {   /* rim colour at the bin centre */
      const float t = (R2in + (i + 0.5f) / lk) * ir2;
      const float v = kBg + (base - kBg) * (1.f - (t - 0.55f) * (1.f / 0.45f));
      const int g6 = (int)(v * 63.f);
      l[1 + i] = to_lcd(grey565(g6));
      g6_[p][1 + i] = (uint8_t)g6;
    }
    l[kRimLut + 1] = cfg::kBackground;   /* raw, as the band clear stores it */
  }
  for (int i = 0; i < kShLut; i++) {
    const float sd = 1.f - (i + 0.5f) * (1.f / kShLut);
    shq_[i] = (uint16_t)((1.f - 0.55f * sd * (2.f - sd)) * 256.f + 0.5f);
  }
  for (int g = 0; g < 64; g++) grey_[g] = to_lcd(grey565(g));
}

void FloorPass::prepare(const Mat4 &m, Vec3 shadow) {
  on_ = false;
  if (!enabled) return;
  const float Wf = cfg::kWidth, Hf = cfg::kHeight;
  /* (X, Z, 1) -> (sx*w, sy*w, w) */
  const float h[9] = {Wf * m[0] + Wf / 2 * m[3], Wf * m[8] + Wf / 2 * m[11], Wf * m[12] + Wf / 2 * m[15],
                      Hf * m[1] + Hf / 2 * m[3], Hf * m[9] + Hf / 2 * m[11], Hf * m[13] + Hf / 2 * m[15],
                      m[3], m[11], m[15]};
  const float det = h[0] * (h[4] * h[8] - h[5] * h[7]) - h[1] * (h[3] * h[8] - h[5] * h[6]) + h[2] * (h[3] * h[7] - h[4] * h[6]);
  if (fabsf(det) < 1e-12f) return;
  const float id = 1.f / det;
  float *o = hi_;
  o[0] = (h[4] * h[8] - h[5] * h[7]) * id; o[1] = (h[2] * h[7] - h[1] * h[8]) * id; o[2] = (h[1] * h[5] - h[2] * h[4]) * id;
  o[3] = (h[5] * h[6] - h[3] * h[8]) * id; o[4] = (h[0] * h[8] - h[2] * h[6]) * id; o[5] = (h[2] * h[3] - h[0] * h[5]) * id;
  o[6] = (h[3] * h[7] - h[4] * h[6]) * id; o[7] = (h[1] * h[6] - h[0] * h[7]) * id; o[8] = (h[0] * h[4] - h[1] * h[3]) * id;
  w_[0] = m[3]; w_[1] = m[11]; w_[2] = m[15];
  /* screen rectangle of the disc; any rim point behind the eye -> the whole screen */
  float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
  bool behind = false;
  for (int i = 0; i < 24; i++) {
    const float a = i * (6.2831853f / 24), X = kRadius * 1.06f * cosf(a), Z = kRadius * 1.06f * sinf(a);
    const float cw = h[6] * X + h[7] * Z + h[8];
    if (cw <= 1e-4f) { behind = true; break; }
    const float sx = (h[0] * X + h[1] * Z + h[2]) / cw, sy = (h[3] * X + h[4] * Z + h[5]) / cw;
    x0 = fminf(x0, sx); x1 = fmaxf(x1, sx); y0 = fminf(y0, sy); y1 = fmaxf(y1, sy);
  }
  if (behind) { x0 = 0; y0 = 0; x1 = Wf - 1; y1 = Hf - 1; }
  x0_ = x0 < 0 ? 0 : (int)x0; x1_ = x1 > Wf - 1 ? (int)Wf - 1 : (int)x1 + 1;
  y0_ = y0 < 0 ? 0 : (int)y0; y1_ = y1 > Hf - 1 ? (int)Hf - 1 : (int)y1 + 1;
  if (x0_ > x1_ || y0_ > y1_) return;
  scx_ = shadow.x; scz_ = shadow.z;
  const float hgt = fmaxf(0.f, shadow.y - 8.f);   /* jumps shrink / soften the shadow */
  srad2_ = (3.2f + hgt * 0.15f) * (3.2f + hgt * 0.15f);
  on_ = true;
}

MMD_HOT void FloorPass::draw(uint16_t *buf, const uint16_t *zbuf, int y0, int nlines, int part, int nparts) const {
  if (!on_) return;
  int ya = y0 > y0_ ? y0 : y0_;
  const int yb = y0 + nlines - 1 < y1_ ? y0 + nlines - 1 : y1_;
  if (nparts > 1) while ((ya & 1) != part) ya++;
  const float *o = hi_, is2 = 1.f / srad2_, icell = 1.f / kCell;
  const float w0 = w_[0], w1 = w_[1], w2 = w_[2], scx = scx_, scz = scz_;
  const float R2in = 0.55f * R2, rs2 = srad2_;   /* inside R2in: no rim fade; outside rs2: no shadow */
  const float lk = kRimLut / (R2 - R2in);
  const uint16_t *lut = lut_;
  const uint16_t c_even = lut[0], c_odd = lut[kLutN];
  constexpr int SPAN = cfg::kFloorSpan;
  const float inv_span = frecip1((float)SPAN);
  typedef uint32_t __attribute__((may_alias)) u32a;
  for (int y = ya; y <= yb; y += nparts) {
    const uint16_t *zr = zbuf + (y - y0) * W;
    uint16_t *br = buf + (y - y0) * W;
    const float ny0 = o[1] * y + o[2], nz0 = o[4] * y + o[5], d0 = o[7] * y + o[8];
    int cx = -1;
    float cd = 0, cid = 0, cX = 0, cZ = 0;   /* the last span's far end: the next span's near end */
    for (int xs = x0_; xs <= x1_; xs += SPAN) {
      int xe = xs + SPAN;
      if (xe > x1_ + 1) xe = x1_ + 1;
      int k;
      for (k = xs; k < xe && zr[k] != 0xFFFF; k++) {}
      if (k == xe) continue;   /* span fully covered by the model */
      /* nothing of the model in the span (the common case): skip the per-pixel z test. Checked a word at
         a time over the enclosing even-aligned range (a superset: a false result only costs the test) */
      bool open = false;
      if (k == xs) {
        const u32a *w = (const u32a *)(zr + (xs & ~1)), *we = (const u32a *)(zr + ((xe + 1) & ~1));
        uint32_t a = 0xFFFFFFFFu;
        while (w < we) a &= *w++;
        open = a == 0xFFFFFFFFu;
      }
      float da, ida, Xa, Za;
      if (xs == cx) { da = cd; ida = cid; Xa = cX; Za = cZ; }
      else { da = o[6] * xs + d0; ida = frecip1(da); Xa = (o[0] * xs + ny0) * ida; Za = (o[3] * xs + nz0) * ida; }
      const float db = o[6] * xe + d0, idb = frecip1(db);
      const float Xb = (o[0] * xe + ny0) * idb, Zb = (o[3] * xe + nz0) * idb;
      cx = xe; cd = db; cid = idb; cX = Xb; cZ = Zb;
      if (!(w0 * Xa + w1 * Za + w2 > 0.f && w0 * Xb + w1 * Zb + w2 > 0.f && (da > 0.f) == (db > 0.f)))
        continue;   /* horizon / behind the eye: background stays */
      const float inv = xe - xs == SPAN ? inv_span : frecip1((float)(xe - xs)), dX = (Xb - Xa) * inv, dZ = (Zb - Za) * inv;
      const float X = Xa + dX * (k - xs), Z = Za + dZ * (k - xs);
      /* checker cell in 16.16: (int)(X / cell + 1000) without a float->int per pixel */
      int32_t Uf = (int32_t)((X * icell + 1000.f) * 65536.f), Vf = (int32_t)((Z * icell + 1000.f) * 65536.f);
      const int32_t dUf = (int32_t)(dX * icell * 65536.f), dVf = (int32_t)(dZ * icell * 65536.f);
      /* the span is the segment A-B on the floor. Clear of the shadow: plain runs (both ends in the plain
         disc, which is convex) or r^2 stepped as a quadratic into the rim table; outside the disc: skip */
      const float ex = Xb - Xa, ez = Zb - Za, ee = ex * ex + ez * ez, iee = ee > 0.f ? frecip1(ee) : 0.f;
      const float ra0 = Xa * Xa + Za * Za, rb0 = Xb * Xb + Zb * Zb;
      if (!(ra0 <= R2in && rb0 <= R2in)) {
        float to = -(Xa * ex + Za * ez) * iee;   /* closest point to the disc centre */
        to = to < 0.f ? 0.f : (to > 1.f ? 1.f : to);
        const float ox = Xa + to * ex, oz = Za + to * ez;
        if (ox * ox + oz * oz >= R2) continue;
      }
      const float ax = scx - Xa, az = scz - Za;
      float tt = (ax * ex + az * ez) * iee;
      tt = tt < 0.f ? 0.f : (tt > 1.f ? 1.f : tt);
      const float qx = ax - tt * ex, qz = az - tt * ez;
      if (qx * qx + qz * qz >= rs2 * 1.02f) {
        if (ra0 <= R2in && rb0 <= R2in) {
          plain_runs(br, zr, open, k, xe, Uf, Vf, dUf, dVf, c_even, c_odd);
          continue;
        }
        const float dd = dX * dX + dZ * dZ;
        float q = (X * X + Z * Z - R2in) * lk + 1.f, dq = (2.f * (X * dX + Z * dZ) + dd) * lk;
        const float ddq = 2.f * dd * lk;
        for (int x = k; x < xe; x++, Uf = wadd(Uf, dUf), Vf = wadd(Vf, dVf), q += dq, dq += ddq)
          if (open || zr[x] == 0xFFFF) {
            int li = (int)q;
            li = li < 0 ? 0 : (li > kRimLut + 1 ? kRimLut + 1 : li);
            br[x] = lut[((Uf ^ Vf) & 0x10000 ? kLutN : 0) + li];
          }
        continue;
      }
      /* shadow span: r^2 and the shadow distance^2 as quadratics (forward differences) into tables */
      const float dd = dX * dX + dZ * dZ, sx0 = X - scx, sz0 = Z - scz;
      float r2 = X * X + Z * Z, dr2 = 2.f * (X * dX + Z * dZ) + dd;
      float s2 = sx0 * sx0 + sz0 * sz0, ds2 = 2.f * (sx0 * dX + sz0 * dZ) + dd;
      const float ddd = 2.f * dd, sk = kShLut * is2;
      for (int x = k; x < xe; x++, Uf = wadd(Uf, dUf), Vf = wadd(Vf, dVf), r2 += dr2, dr2 += ddd, s2 += ds2, ds2 += ddd) {
        if (zr[x] != 0xFFFF || r2 >= R2) continue;
        const int odd = ((Uf ^ Vf) >> 16) & 1;
        int li = r2 <= R2in ? 0 : 1 + (int)((r2 - R2in) * lk);
        if (li > kRimLut) li = kRimLut;
        int g6 = g6_[odd][li];
        if (s2 < rs2) {
          int si = (int)(s2 * sk);
          si = si < 0 ? 0 : (si > kShLut - 1 ? kShLut - 1 : si);
          g6 = (g6 * shq_[si]) >> 8;
        }
        br[x] = grey_[g6];
      }
    }
  }
}

}  // namespace mmd
