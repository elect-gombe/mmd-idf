/*
 * Per-frame glue between the MMD runtime and the scanline renderer (shared by PC and ESP32).
 * Needs before inclusion: model1052.h, mmd_runtime.hpp, Matrix4/loadPerspective/translation,
 * ZNEAR, window_width/window_height, float g_anim_speed, int64_t mmd_now_us().
 */
#pragma once
#include <math.h>

static mmdrt::Runtime g_rt;
static Matrix4 boneworld[MMD_NB + MMD_NMIX];
static fvector3_t *g_vpos;                 /* morphed rest positions (renderer reads these) */
static float g_mmd_start_s = 0.f;
static bool g_use_vmd_camera = true;
static int g_expr = -1;                    /* demo expression, -1 = auto cycle */
static int64_t g_prof_motion, g_prof_skel, g_prof_phys, g_prof_skin, g_prof_floor;
static bool g_floor_on = true;
static bool g_floor_in_update = true;   /* false: the caller runs mmd_floor_prepare() for the frame it draws */

static const char *const g_expr_sets[][3] = {
  {NULL, NULL, NULL},
  {"笑い", "にこり", "ω"},
  {"はぅ", "困る", "う"},
  {"ウィンク", "にやり", "にこ"},
  {"びっくり", "驚き", "お"},
  {"じと目", "不機嫌", "▲"},
};
#define MMD_NEXPR int(sizeof(g_expr_sets) / sizeof(g_expr_sets[0]))
static int16_t g_expr_idx[MMD_NEXPR][3];
static int16_t g_m_blink, g_m_a;

static void mmd_glue_init(fvector3_t *vpos_buf) {
  g_rt.clock_us = mmd_now_us;
  g_rt.init();
  g_vpos = vpos_buf;
  memcpy(g_vpos, pointvec, sizeof(fvector3_t) * MMD_NV);
  for (int e = 0; e < MMD_NEXPR; e++)
    for (int k = 0; k < 3; k++) g_expr_idx[e][k] = g_expr_sets[e][k] ? g_rt.find_morph(g_expr_sets[e][k]) : -1;
  g_m_blink = g_rt.find_morph("まばたき");
  g_m_a = g_rt.find_morph("あ");
}

/* the motion has no morph keys: blink, a sing-along mouth and cycling expressions */
static void mmd_demo_morphs(float t) {
  for (int i = 0; i < MMD_NMORPH; i++) g_rt.morph_w[i] = 0;
  int e = g_expr >= 0 ? g_expr : (int)(t / 4.f) % MMD_NEXPR;
  float in = g_expr >= 0 ? 1.f : fminf(1.f, fmodf(t, 4.f) * 4.f);
  for (int k = 0; k < 3; k++) if (g_expr_idx[e][k] >= 0) g_rt.morph_w[g_expr_idx[e][k]] = in;
  float ph = fmodf(t, 3.3f);
  if (e != 1 && e != 3 && ph < 0.24f && g_m_blink >= 0) g_rt.morph_w[g_m_blink] = 1.f - fabsf(ph - 0.12f) / 0.12f;
  if (e == 0 && g_m_a >= 0) { float s = sinf(t * 9.f) * 0.5f + 0.5f; g_rt.morph_w[g_m_a] = 0.15f + 0.5f * s * s; }
}

static void mmd_key(int k) {
  if (k == 'p') { g_rt.physics_on = !g_rt.physics_on; if (g_rt.physics_on) g_rt.physics_reset(); printf("physics %s\n", g_rt.physics_on ? "on" : "off"); }
  if (k == 'c') { g_use_vmd_camera = !g_use_vmd_camera; printf("vmd camera %s\n", g_use_vmd_camera ? "on" : "off"); }
  if (k == 'e') { g_expr = g_expr + 1 >= MMD_NEXPR ? -1 : g_expr + 1; printf("expression %d\n", g_expr); }
  if (k == 'f') { g_floor_on = !g_floor_on; printf("floor %s\n", g_floor_on ? "on" : "off"); }
  if (k == 's') { g_anim_speed = g_anim_speed == 1.f ? 0.25f : 1.f; }
}

static Matrix4 mmd_view(mmdrt::V3 eye, mmdrt::V3 goal, mmdrt::V3 up) {
  using namespace mmdrt;
  V3 t = nrm(eye - goal), r = nrm(crossv(up * -1.f, t)), s = crossv(t, r);
  Matrix4 m;
  m.set(0, r.x); m.set(4, r.y); m.set(8, r.z);
  m.set(1, s.x); m.set(5, s.y); m.set(9, s.z);
  m.set(2, t.x); m.set(6, t.y); m.set(10, t.z);
  return m * translation(fvector3(-eye.x, -eye.y, -eye.z));
}

/* ---- floor: a checkered stage disc on y=0 with a blob shadow, painted into empty pixels ----
   Screen (sx,sy) -> floor (X,Z) is a homography; per pixel one divide. Only pixels the model
   left empty (z == 0xFFFF) are touched, inside the disc's screen rectangle. */
#define FLOOR_R 14.f        /* disc radius (MMD units; the model is ~20 tall) */
#define FLOOR_CELL 2.f
#define FLOOR_BG 0x8410
static struct {
  bool on;
  float hi[9];             /* inverse homography: (nx, nz, d) = hi * (sx, sy, 1) */
  float w[3];              /* clip w = w0*X + w1*Z + w2 */
  int x0, x1, y0, y1;      /* screen rect */
  float scx, scz, srad2;   /* shadow centre and radius^2 */
} g_floor;

static void mmd_floor_prepare(const Matrix4 &m) {
  g_floor.on = false;
  if (!g_floor_on) return;
  const float W = window_width, H = window_height;
  /* (X, Z, 1) -> (sx*w, sy*w, w); mul_fv4 layout: x = X*m[0] + Y*m[4] + Z*m[8] + m[12] */
#ifdef MMD_SCREEN_FLIP_Y
  const float HY = -H;
#else
  const float HY = H;
#endif
  float h[9] = {
    W * m[0] + W / 2 * m[3], W * m[8] + W / 2 * m[11], W * m[12] + W / 2 * m[15],
    HY * m[1] + H / 2 * m[3], HY * m[9] + H / 2 * m[11], HY * m[13] + H / 2 * m[15],
    m[3], m[11], m[15]};
  float det = h[0] * (h[4] * h[8] - h[5] * h[7]) - h[1] * (h[3] * h[8] - h[5] * h[6]) + h[2] * (h[3] * h[7] - h[4] * h[6]);
  if (fabsf(det) < 1e-12f) return;
  float id = 1.f / det, *o = g_floor.hi;
  o[0] = (h[4] * h[8] - h[5] * h[7]) * id; o[1] = (h[2] * h[7] - h[1] * h[8]) * id; o[2] = (h[1] * h[5] - h[2] * h[4]) * id;
  o[3] = (h[5] * h[6] - h[3] * h[8]) * id; o[4] = (h[0] * h[8] - h[2] * h[6]) * id; o[5] = (h[2] * h[3] - h[0] * h[5]) * id;
  o[6] = (h[3] * h[7] - h[4] * h[6]) * id; o[7] = (h[1] * h[6] - h[0] * h[7]) * id; o[8] = (h[0] * h[4] - h[1] * h[3]) * id;
  g_floor.w[0] = m[3]; g_floor.w[1] = m[11]; g_floor.w[2] = m[15];
  /* screen rect of the disc; any rim point behind the eye -> whole screen */
  float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f; bool behind = false;
  for (int i = 0; i < 24; i++) {
    float a = i * (6.2831853f / 24), X = FLOOR_R * 1.06f * cosf(a), Z = FLOOR_R * 1.06f * sinf(a);
    float cw = h[6] * X + h[7] * Z + h[8];
    if (cw <= 1e-4f) { behind = true; break; }
    float sx = (h[0] * X + h[1] * Z + h[2]) / cw, sy = (h[3] * X + h[4] * Z + h[5]) / cw;
    x0 = fminf(x0, sx); x1 = fmaxf(x1, sx); y0 = fminf(y0, sy); y1 = fmaxf(y1, sy);
  }
  if (behind) { x0 = 0; y0 = 0; x1 = W - 1; y1 = H - 1; }
  g_floor.x0 = x0 < 0 ? 0 : (int)x0; g_floor.x1 = x1 > W - 1 ? (int)W - 1 : (int)x1 + 1;
  g_floor.y0 = y0 < 0 ? 0 : (int)y0; g_floor.y1 = y1 > H - 1 ? (int)H - 1 : (int)y1 + 1;
  if (g_floor.x0 > g_floor.x1 || g_floor.y0 > g_floor.y1) return;
  /* blob shadow under the センター bone (index 1 in PMX convention) */
  mmdrt::V3 c = g_rt.wpos[MMD_NB > 1 ? 1 : 0];
  g_floor.scx = c.x; g_floor.scz = c.z;
  float hgt = fmaxf(0.f, c.y - 8.f);            /* jumps shrink/soften the shadow */
  g_floor.srad2 = (3.2f + hgt * 0.15f) * (3.2f + hgt * 0.15f);
  g_floor.on = true;
}

/* buf/zbuf: one band of window_width x nlines starting at screen row y0; rows with
   (y & 1) == part when split across two workers (nparts = 2).
   Floor coords are exact every FLOOR_SPAN px and interpolated in between (one divide per span). */
#ifndef FLOOR_SPAN
#define FLOOR_SPAN 32   /* default since the "light" set (16: the exact old checker edges) */
#endif
#ifndef FLOOR_FAST
#define FLOOR_FAST 1    /* shadow spans by tables (0: the per-pixel float shading) */
#endif
#define FLOOR_RIM_LUT 128
static uint16_t g_floor_rim[2][FLOOR_RIM_LUT];
/* per checker parity, in draw-buffer order: [0] plain tile, [1..FLOOR_RIM_LUT] rim bins, [last] the
   cleared background (outside the disc: writing it leaves the pixel as it was) */
#define FLOOR_LUT_N (FLOOR_RIM_LUT + 2)
static uint16_t g_floor_lut[2 * FLOOR_LUT_N];
#if FLOOR_FAST
/* shadow pixels by tables (experiment): the grey level g6 (0..63) per checker parity and r^2 bin (0: plain,
   1..: rim), the shadow's darkening per normalised distance^2 in Q8, and the draw-buffer colour per g6 */
#define FLOOR_SH_LUT 256
static uint8_t g_floor_g6[2][FLOOR_RIM_LUT + 1];
static uint16_t g_floor_shq[FLOOR_SH_LUT];
static uint16_t g_floor_grey[64];
#endif
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
/* pixels a (a < b): u + i*d leaves its 1.0 cell (16.16) first at step i (|d| < 1.0); > any span when d == 0 */
static inline int floor_cell_steps(int32_t u, int32_t d) {
  if (d > 0) return (int)(((uint32_t)((u | 0xFFFF) + 1 - u) + (uint32_t)d - 1) / (uint32_t)d);
  if (d < 0) return (int)((uint32_t)(u & 0xFFFF) / (uint32_t)-d) + 1;
  return 1 << 30;
}
/* plain checker tiles over [x, xe): runs of one colour up to the next cell edge in U or V, the same
   pixels as stepping Uf/Vf per pixel (parity ((Uf >> 16) + (Vf >> 16)) & 1 = bit 16 of Uf ^ Vf) */
static inline void floor_plain_runs(uint16_t *br, const uint16_t *zr, bool open, int x, int xe, int32_t Uf, int32_t Vf,
                                    int32_t dUf, int32_t dVf, uint16_t c_even, uint16_t c_odd) {
  if (dUf >= 0x10000 || dUf <= -0x10000 || dVf >= 0x10000 || dVf <= -0x10000) {   /* cells under a pixel */
    for (; x < xe; x++, Uf += dUf, Vf += dVf)
      if (open || zr[x] == 0xFFFF) br[x] = (Uf ^ Vf) & 0x10000 ? c_odd : c_even;
    return;
  }
  while (x < xe) {
    const int n = xe - x;
    int m = n;
    const int32_t ul = Uf + (n - 1) * dUf, vl = Vf + (n - 1) * dVf;
    if ((ul ^ Uf) >> 16) { int c = floor_cell_steps(Uf, dUf); if (c < m) m = c; }   /* a U edge inside */
    if ((vl ^ Vf) >> 16) { int c = floor_cell_steps(Vf, dVf); if (c < m) m = c; }
    const uint16_t c = (Uf ^ Vf) & 0x10000 ? c_odd : c_even;
    uint16_t *p = br + x;
    if (open) for (int i = 0; i < m; i++) p[i] = c;
    else for (int i = 0; i < m; i++) if (zr[x + i] == 0xFFFF) p[i] = c;
    x += m; Uf += m * dUf; Vf += m * dVf;
  }
}

/* one out-of-line copy in IRAM: inlined into main3d (core 0) and vTask (core 1) from flash, the
   core 0 copy ran up to 8x slower than core 1's on the same rows */
__attribute__((noinline)) IRAM_ATTR
static void mmd_floor_draw(uint16_t *buf, const uint16_t *zbuf, int y0, int nlines, int part = 0, int nparts = 1) {
  if (!g_floor.on) return;
  int ya = y0 > g_floor.y0 ? y0 : g_floor.y0, yb = y0 + nlines - 1 < g_floor.y1 ? y0 + nlines - 1 : g_floor.y1;
  if (nparts > 1) while ((ya & 1) != part) ya++;
  const float *o = g_floor.hi, R2 = FLOOR_R * FLOOR_R, ir2 = 1.f / R2, is2 = 1.f / g_floor.srad2, icell = 1.f / FLOOR_CELL;
  const float w0 = g_floor.w[0], w1 = g_floor.w[1], w2 = g_floor.w[2], scx = g_floor.scx, scz = g_floor.scz;
  const float bg = 0.516f;                       /* 0x8410 */
  const float R2in = 0.55f * R2, rs2 = g_floor.srad2;   /* inside: no rim fade; outside rs2: no shadow */
  const uint16_t c_light = (uint16_t)((((int)(0.80f * 63.f) >> 1) << 11) | ((int)(0.80f * 63.f) << 5) | ((int)(0.80f * 63.f) >> 1));
  const uint16_t c_dark = (uint16_t)((((int)(0.68f * 63.f) >> 1) << 11) | ((int)(0.68f * 63.f) << 5) | ((int)(0.68f * 63.f) >> 1));
  const float lk = FLOOR_RIM_LUT / (R2 - R2in);
  if (!g_floor_rim[0][0])                         /* rim colours per (checker parity, r^2 bin centre) */
    for (int p = 0; p < 2; p++)
      for (int i = 0; i < FLOOR_RIM_LUT; i++) {
        float t = (R2in + (i + 0.5f) / lk) * ir2, v = p ? 0.80f : 0.68f;
        v = bg + (v - bg) * (1.f - (t - 0.55f) * (1.f / 0.45f));
        int g6 = (int)(v * 63.f), r5 = g6 >> 1;
        g_floor_rim[p][i] = (uint16_t)((r5 << 11) | (g6 << 5) | r5);
      }
  if (!g_floor_lut[0])
    for (int p = 0; p < 2; p++) {
      uint16_t *l = g_floor_lut + p * FLOOR_LUT_N;
      putpixel(l, 0, p ? c_light : c_dark);
      for (int i = 0; i < FLOOR_RIM_LUT; i++) putpixel(l, 1 + i, g_floor_rim[p][i]);
      l[FLOOR_RIM_LUT + 1] = 0x8410;              /* raw, as initialize_g_draw_buffer stores it */
    }
#if FLOOR_FAST
  if (!g_floor_grey[63]) {
    for (int p = 0; p < 2; p++) {
      g_floor_g6[p][0] = (uint8_t)(int)((p ? 0.80f : 0.68f) * 63.f);
      for (int i = 0; i < FLOOR_RIM_LUT; i++) g_floor_g6[p][1 + i] = (uint8_t)((g_floor_rim[p][i] >> 5) & 63);
    }
    for (int i = 0; i < FLOOR_SH_LUT; i++) {
      const float sd = 1.f - (i + 0.5f) * (1.f / FLOOR_SH_LUT);
      g_floor_shq[i] = (uint16_t)((1.f - 0.55f * sd * (2.f - sd)) * 256.f + 0.5f);
    }
    for (int g = 0; g < 64; g++) putpixel(g_floor_grey, g, (uint16_t)(((g >> 1) << 11) | (g << 5) | (g >> 1)));
  }
#endif
  const uint16_t *lut = g_floor_lut;
  const uint16_t c_even = lut[0], c_odd = lut[FLOOR_LUT_N];
  const float inv_span = frecip1((float)FLOOR_SPAN);
  typedef uint32_t __attribute__((may_alias)) u32a;
  for (int y = ya; y <= yb; y += nparts) {
    const uint16_t *zr = zbuf + (y - y0) * window_width;   /* 4-byte aligned: aligned buffer, even width */
    int base = (y - y0) * window_width;
    uint16_t *br = buf + base;
    float ny0 = o[1] * y + o[2], nz0 = o[4] * y + o[5], d0 = o[7] * y + o[8];
    int cx = -1; float cd = 0, cid = 0, cX = 0, cZ = 0;   /* the last span's far end: the next span's near end */
    for (int xs = g_floor.x0; xs <= g_floor.x1; xs += FLOOR_SPAN) {
      int xe = xs + FLOOR_SPAN; if (xe > g_floor.x1 + 1) xe = g_floor.x1 + 1;
      int k;
      for (k = xs; k < xe && zr[k] != 0xFFFF; k++);
      if (k == xe) continue;                       /* span fully covered by the model */
      /* nothing of the model in the span (the common case): the pixel loops skip the z test. Checked
         a word at a time over the enclosing even-aligned range (a superset: false only costs the test) */
      bool open = false;
      if (k == xs) {
        const u32a *w = (const u32a *)(zr + (xs & ~1)), *we = (const u32a *)(zr + ((xe + 1) & ~1));
        uint32_t a = 0xFFFFFFFFu;
        while (w < we) a &= *w++;
        open = a == 0xFFFFFFFFu;
      }
      float da, ida, Xa, Za;
      if (xs == cx) { da = cd; ida = cid; Xa = cX; Za = cZ; }   /* the same expressions as at xe below */
      else { da = o[6] * xs + d0; ida = frecip1(da); Xa = (o[0] * xs + ny0) * ida; Za = (o[3] * xs + nz0) * ida; }
      float db = o[6] * xe + d0, idb = frecip1(db);
      float Xb = (o[0] * xe + ny0) * idb, Zb = (o[3] * xe + nz0) * idb;
      cx = xe; cd = db; cid = idb; cX = Xb; cZ = Zb;
      bool ok = w0 * Xa + w1 * Za + w2 > 0.f && w0 * Xb + w1 * Zb + w2 > 0.f && (da > 0.f) == (db > 0.f);
      if (!ok) continue;                           /* horizon / behind the eye: leave background */
      float inv = xe - xs == FLOOR_SPAN ? inv_span : frecip1((float)(xe - xs)), dX = (Xb - Xa) * inv, dZ = (Zb - Za) * inv;
      float X = Xa + dX * (k - xs), Z = Za + dZ * (k - xs);
      /* checker cell in 16.16 fixed point: (int)(X/cell + 1000) without a float->int per pixel */
      int32_t Uf = (int32_t)((X * icell + 1000.f) * 65536.f), Vf = (int32_t)((Z * icell + 1000.f) * 65536.f);
      const int32_t dUf = (int32_t)(dX * icell * 65536.f), dVf = (int32_t)(dZ * icell * 65536.f);
      /* the span's points lie on the segment A-B. Segment clear of the shadow circle -> no per-pixel
         float work: plain tiles when both ends are inside the plain disc (convex), otherwise r^2 runs
         along the segment as a quadratic (forward differences) and indexes g_floor_lut (plain / rim /
         untouched background). Segment wholly outside the disc -> nothing to draw. */
      {
        float ex = Xb - Xa, ez = Zb - Za, ee = ex * ex + ez * ez, iee = ee > 0.f ? frecip1(ee) : 0.f;
        /* both ends in the plain disc -> the span is inside it (convex): skip the closest-point test */
        const float ra0 = Xa * Xa + Za * Za, rb0 = Xb * Xb + Zb * Zb;
        if (!(ra0 <= R2in && rb0 <= R2in)) {
        float to = -(Xa * ex + Za * ez) * iee;           /* closest point to the disc centre */
        to = to < 0.f ? 0.f : (to > 1.f ? 1.f : to);
        float ox = Xa + to * ex, oz = Za + to * ez;
        if (ox * ox + oz * oz >= R2) continue;            /* whole span outside the disc */
        }
        float ax = scx - Xa, az = scz - Za;
        float tt = (ax * ex + az * ez) * iee;
        tt = tt < 0.f ? 0.f : (tt > 1.f ? 1.f : tt);
        float qx = ax - tt * ex, qz = az - tt * ez;
        if (qx * qx + qz * qz >= rs2 * 1.02f) {
          float ra = Xa * Xa + Za * Za, rb = Xb * Xb + Zb * Zb;
          if (ra <= R2in && rb <= R2in) {
            floor_plain_runs(br, zr, open, k, xe, Uf, Vf, dUf, dVf, c_even, c_odd);
            continue;
          }
          float dd = dX * dX + dZ * dZ;
          float q = (X * X + Z * Z - R2in) * lk + 1.f, dq = (2.f * (X * dX + Z * dZ) + dd) * lk, ddq = 2.f * dd * lk;
          for (int x = k; x < xe; x++, Uf += dUf, Vf += dVf, q += dq, dq += ddq)
            if (open || zr[x] == 0xFFFF) {
              int li = (int)q; li = li < 0 ? 0 : (li > FLOOR_RIM_LUT + 1 ? FLOOR_RIM_LUT + 1 : li);
              br[x] = lut[((Uf ^ Vf) & 0x10000 ? FLOOR_LUT_N : 0) + li];
            }
          continue;
        }
      }
#if FLOOR_FAST
      { /* shadow span by tables: r^2 and the shadow distance^2 step as quadratics (forward differences) */
        const float dd = dX * dX + dZ * dZ, sx0 = X - scx, sz0 = Z - scz;
        float r2 = X * X + Z * Z, dr2 = 2.f * (X * dX + Z * dZ) + dd;
        float s2 = sx0 * sx0 + sz0 * sz0, ds2 = 2.f * (sx0 * dX + sz0 * dZ) + dd;
        const float ddd = 2.f * dd, sk = FLOOR_SH_LUT * is2;
        for (int x = k; x < xe; x++, Uf += dUf, Vf += dVf, r2 += dr2, dr2 += ddd, s2 += ds2, ds2 += ddd) {
          if (zr[x] != 0xFFFF || r2 >= R2) continue;
          const int odd = ((Uf ^ Vf) >> 16) & 1;
          int li = r2 <= R2in ? 0 : 1 + (int)((r2 - R2in) * lk); if (li > FLOOR_RIM_LUT) li = FLOOR_RIM_LUT;
          int g6 = g_floor_g6[odd][li];
          if (s2 < rs2) { int si = (int)(s2 * sk); si = si < 0 ? 0 : (si > FLOOR_SH_LUT - 1 ? FLOOR_SH_LUT - 1 : si); g6 = (g6 * g_floor_shq[si]) >> 8; }
          br[x] = g_floor_grey[g6];
        }
        continue;
      }
#endif
      for (int x = k; x < xe; x++, X += dX, Z += dZ, Uf += dUf, Vf += dVf) {
        if (zr[x] != 0xFFFF) continue;
        float r2 = X * X + Z * Z;
        if (r2 >= R2) continue;
        const int odd = ((Uf >> 16) + (Vf >> 16)) & 1;
        float sx = X - scx, sz = Z - scz, s2 = sx * sx + sz * sz;
        if (s2 >= rs2) {                                                           /* no shadow */
          if (r2 <= R2in) { putpixel(buf, base + x, odd ? c_light : c_dark); continue; }   /* plain tile */
          int li = (int)((r2 - R2in) * lk); if (li > FLOOR_RIM_LUT - 1) li = FLOOR_RIM_LUT - 1;
          putpixel(buf, base + x, g_floor_rim[odd][li]); continue;                 /* rim from the LUT */
        }
        float v = odd ? 0.80f : 0.68f;                                             /* checker */
        float t = r2 * ir2;
        if (t > 0.55f) v = bg + (v - bg) * (1.f - (t - 0.55f) * (1.f / 0.45f));   /* soft rim */
        float sd = 1.f - s2 * is2;
        if (sd > 0.f) v *= 1.f - 0.55f * sd * (2.f - sd);                         /* blob shadow */
        int g6 = (int)(v * 63.f), r5 = g6 >> 1;
        putpixel(buf, base + x, (uint16_t)((r5 << 11) | (g6 << 5) | r5));
      }
    }
  }
}

/* ---- work split over both cores through the runtime's `par` hook (sequential when there is none) ---- */
static float g_par_f;
static const Matrix4 *g_par_root;
static void par2(void (*fn)(void *, int)) {
  if (g_rt.par) g_rt.par(fn, nullptr);
  else { fn(nullptr, 0); fn(nullptr, 1); }
}
static void par_motion(void *, int part) { g_rt.eval_motion_part(g_par_f, part, 2); }
static volatile int g_skel_pass_done;
static void par_skel_morph(void *, int part) {   /* morphs only need the weights: run beside the skeleton */
  if (part == 0) {
    g_rt.update_skeleton_pass();
    g_skel_pass_done = 1;
    g_rt.update_skeleton_side(0);               /* one leg here ... */
  } else {
    g_rt.apply_morphs(g_vpos, pointvec);
    while (!g_skel_pass_done) {}
    g_rt.update_skeleton_side(1);               /* ... the other on the second core */
  }
}
static void par_skin_bones(void *, int part) { g_rt.write_skin_bones(boneworld, *g_par_root, part, 2); }
static void par_skin_mix(void *, int part) { g_rt.write_skin_mix(boneworld, part, 2); }

/* m: orbit camera (projection*view); replaced by the VMD camera when the motion has one.
   fixed_dt > 0: deterministic stepping (PNG renders). */
static float mmd_frame_update(Matrix4 &m, float fixed_dt) {
  static float t_s = -1.f; static int64_t last = 0;
  int64_t now = mmd_now_us();
  float dt = fixed_dt > 0 ? fixed_dt : (last ? (now - last) / 1e6f : 0.f);
  last = now;
  if (dt > 0.1f) dt = 0.1f;
  bool reset = false, first = false;
  static int warm_left = 0;   /* physics warmup steps still to run after a loop restart */
  if (t_s < 0.f) { t_s = g_mmd_start_s; reset = true; first = true; }
  else if (warm_left == 0) t_s += dt * g_anim_speed;   /* hold the first pose while warming up */
  float f = t_s * 30.f;
  if (f > MMD_LAST_FRAME) {
    t_s = 0; f = 0; reset = true;
    /* key cursors straight back to the start (stepping each track back key by key from the end made
       the restart frame ~10 ms longer); the forward search from 0 finds the same keys */
    memset(g_rt.cur, 0, sizeof(g_rt.cur)); memset(g_rt.mcur, 0, sizeof(g_rt.mcur)); g_rt.ccur = 0;
  }
  int64_t a = mmd_now_us();
  g_par_f = f;
  par2(par_motion);
  if (!g_rt.has_morph_track) mmd_demo_morphs(t_s);
  int64_t b = mmd_now_us();
  g_skel_pass_done = 0;
  par2(par_skel_morph);   /* update_skeleton on one core, apply_morphs + one leg's IK on the other */
  int64_t c = mmd_now_us();
  if (reset) {
    g_rt.physics_reset();
    /* MMDAnimationHelper: warmup 60 x 1/60 s in the current pose. At start-up in one go; at a loop
       restart 3 steps a frame over 20 frames (all 60 at once was a 124 ms frame on the ESP32) */
    if (first) g_rt.physics_warmup(60);
    else warm_left = 60;
  }
  /* real-time: at most 2 sub-steps (2 x 1/65 s covers frames up to 31 ms); a third one on a slow
     frame only made the next frame slower too. Fixed-step renders keep 3. */
  g_rt.max_steps = fixed_dt > 0 ? 3 : 2;
  if (reset && !first) {
    /* the restart frame only resets (and re-reads the first keys); warmup starts next frame */
  } else if (warm_left > 0) {
    const int n = warm_left < 3 ? warm_left : 3;
    g_rt.physics_warmup(n);
    warm_left -= n;
  } else {
    g_rt.physics(dt * g_anim_speed);
  }
#ifdef PHYS_HASH
  { /* every 60th frame: hash of the rigid body state, for bit-exactness checks with MMD_FIXED_DT.
       Compare builds made with -ffp-contract=off: with GCC's default FMA fusion any rebuild (even
       SLOWDBG) can round differently by an ulp, and the physics then drifts apart. */
    static int n = 0;
    if (++n % 60 == 0) {
      uint32_t h = 2166136261u;
      const void *ps[4] = {g_rt.bp, g_rt.bq, g_rt.bv, g_rt.bw};
      const size_t ns[4] = {sizeof g_rt.bp, sizeof g_rt.bq, sizeof g_rt.bv, sizeof g_rt.bw};
      for (int k = 0; k < 4; k++) { const uint8_t *q = (const uint8_t *)ps[k]; for (size_t i = 0; i < ns[k]; i++) { h ^= q[i]; h *= 16777619u; } }
      printf("PHASH %d %08lx\n", n, (unsigned long)h);
    }
  }
#endif
  int64_t d = mmd_now_us();
  mmdrt::Camera cam = g_rt.camera(f);
  if (cam.valid && g_use_vmd_camera) {
    using namespace mmdrt;
    /* rotation as three.js MMDLoader derives it (Euler XYZ of the negated VMD angles, mapped back
       to MMD's left-handed space); the eye orbits the interest point like MMD does */
    Q r = mul(mul(axis_angle(v3(1, 0, 0), -cam.rot.x), axis_angle(v3(0, 1, 0), -cam.rot.y)), axis_angle(v3(0, 0, 1), -cam.rot.z));
    V3 eye = cam.center + rot(r, v3(0, 0, cam.dist));
    float fovy = atanf(2.f * tanf(cam.fov_deg * 3.14159265f / 360.f)) / 3.14159265f;
    m = loadPerspective(fovy, float(window_height) / window_width, ZNEAR, 200.f, 0, 0) * mmd_view(eye, cam.center, rot(r, v3(0, 1, 0)));
  }
  g_par_root = &m;
  par2(par_skin_bones);
  par2(par_skin_mix);
  if (g_floor_in_update) mmd_floor_prepare(m);
  int64_t e = mmd_now_us();
  g_prof_motion += b - a; g_prof_skel += c - b; g_prof_phys += d - c; g_prof_skin += e - d;
  return t_s;
}

#ifndef MMD_PRINTF
#define MMD_PRINTF printf
#endif
static void mmd_prof_print(int frames) {
  MMD_PRINTF("MMD_PROF2 pass=%.3f ik0=%.3f ik1=%.3f step0=%.3f step1=%.3f ms\n", g_rt.pass_us / 1e3 / frames,
             g_rt.side_us[0] / 1e3 / frames, g_rt.side_us[1] / 1e3 / frames, g_rt.step_us[0] / 1e3 / frames, g_rt.step_us[1] / 1e3 / frames);
  g_rt.pass_us = g_rt.side_us[0] = g_rt.side_us[1] = g_rt.step_us[0] = g_rt.step_us[1] = 0;
  MMD_PRINTF("MMD_PROF motion=%.3f skel+ik=%.3f phys=%.3f morph+skin=%.3f floor=%.3f ms\n", g_prof_motion / 1e3 / frames,
         g_prof_skel / 1e3 / frames, g_prof_phys / 1e3 / frames, g_prof_skin / 1e3 / frames, g_prof_floor / 1e3 / frames);
  g_prof_motion = g_prof_skel = g_prof_phys = g_prof_skin = g_prof_floor = 0;
}
