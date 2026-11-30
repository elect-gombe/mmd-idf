#include <type_traits>
/**
Copyright (c) 2018 Gombe.

This software is released under the MIT License.
http://opensource.org/licenses/mit-license.php
*/
#include "texturepoly.hpp"
#include "fastrecip.hpp"
#include "3dconfig.hpp"
TEX_LCD_DECL

/* z / uv slopes along x solved once per triangle (as a3d does) by default: 4.5 % faster on the device than
   each row dividing its end-to-end difference by its rounded pixel width, which ROW_SLOPES brings back */
#if !defined(ROW_SLOPES) && !defined(TRI_GRAD)
#define TRI_GRAD 1
#endif

/* 1/w for a row's integer pixel width w (rows average ~3 px: the per-row reciprocal chain cost more
   than the pixels); filled on first use (both cores write the same values) */
/* the table also covers row counts, for triangle_set's 1/(y difference) */
#define RCP_N ((window_width > window_height ? window_width : window_height) + 2)
static float g_rcp_w[RCP_N];
static bool g_rcp_ok;
static void rcp_init(void) {
  g_rcp_w[0] = 0.f;
  for (int w = 1; w < RCP_N; w++) g_rcp_w[w] = 1.f / (float)w;
  g_rcp_ok = true;
}
/* 1/d for a positive whole number d (snapped vertex rows): a table load instead of the reciprocal chain
   (0.7 % faster on the device, and exact like the PC build's division) */
static inline __attribute__((always_inline)) float rcp_rows(float d) {
  const int n = (int)d;
  return n < RCP_N ? g_rcp_w[n] : frecip(d);
}
#define RCP_ROWS(d) rcp_rows(d)

#ifdef TEX_KEY
#define SPAN_KEY_ARG , uint16_t key
#define SPAN_KEY , key
#else
#define SPAN_KEY_ARG
#define SPAN_KEY
#endif

/* fill pixels sx .. ex-1 of one scanline: z and uv start half a step before the left end point and step by
   deltaz / deltauv per pixel */
/* TEX_HALF (experiment, changes the picture): textures kept at 128 x 128 (2 x 2 averages, a block with the
   key colour stays key), a quarter of the cache lines; the index costs the same instructions */
#ifdef TEX_HALF
#define TEX_IDX_ASM "extui %[t0], %[t0], 1, 7\n" "slli %[t0], %[t0], 7\n" "extui %[t1], %[t1], 1, 7\n"
#else
#define TEX_IDX_ASM "slli %[t0], %[t0], 8\n" "extui %[t0], %[t0], 0, 16\n" "extui %[t1], %[t1], 0, 8\n"
#endif
#ifndef SPAN_ASM
#if defined(__XTENSA__)
#define SPAN_ASM 1
#else
#define SPAN_ASM 0
#endif
#endif
template<bool CLIP = true, bool KEY = true>
static inline __attribute__((always_inline)) void span_fill2(uint16_t *zlinebuf, uint16_t *buff, int sx, int ex,
    int zv, fvector2 uv, int deltaz, const fvector2 &deltauv, const uint16_t *txl SPAN_KEY_ARG){

    //xのクリップ (CLIP false: the caller knows every row lies inside the screen, see X_INSIDE)
    if(CLIP){
    if(sx >= window_width) return;
    if(sx < 0){
      zv -= sx * deltaz;
      uv -= deltauv*sx;
      sx=0;
    }
    if(ex < 0) return;
    if(ex >= window_width){
      ex = window_width-1;
    }
    }
    /* rows average ~3 pixels: GCC's 4x unrolled loop spent more on its entry (trip count, jump into
       the body) than on the pixels */
#if SPAN_ASM
    /* the same pixel loop by hand: LOOPGTZ takes the pixel count (GCC derived it from an end pointer in six
       instructions a row and branched around empty rows); every operation is the one GCC emitted */
    {
      uint16_t *zp = zlinebuf + sx, *bp = buff + sx;
      const int n = ex - sx;
      float ux = uv.x, uy = uv.y;
      int t0, t1;
#ifdef TEX_KEY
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
          TEX_IDX_ASM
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
          : [zp]"+r"(zp), [bp]"+r"(bp), [zv]"+r"(zv), [ux]"+f"(ux), [uy]"+f"(uy), [t0]"=&r"(t0), [t1]"=&r"(t1)
          : [n]"r"(n), [dz]"r"(deltaz), [du]"f"(deltauv.x), [dv]"f"(deltauv.y), [tx]"r"(txl), [key]"r"((int)key)
          : "memory");
        return;
      }
#endif
      __asm__ volatile(
        "loopgtz %[n], 1f\n"
        "l16ui %[t0], %[zp], 0\n"
        "add %[zv], %[zv], %[dz]\n"
        "add.s %[ux], %[ux], %[du]\n"
        "add.s %[uy], %[uy], %[dv]\n"
        "bge %[zv], %[t0], 2f\n"
        "trunc.s %[t0], %[uy], 0\n"
        "trunc.s %[t1], %[ux], 0\n"
        TEX_IDX_ASM
        "add %[t0], %[t0], %[t1]\n"
        "addx2 %[t0], %[t0], %[tx]\n"
        "l16ui %[t0], %[t0], 0\n"
        "s16i %[zv], %[zp], 0\n"
        "s16i %[t0], %[bp], 0\n"
        "2:\n"
        "addi %[zp], %[zp], 2\n"
        "addi %[bp], %[bp], 2\n"
        "1:\n"
        : [zp]"+r"(zp), [bp]"+r"(bp), [zv]"+r"(zv), [ux]"+f"(ux), [uy]"+f"(uy), [t0]"=&r"(t0), [t1]"=&r"(t1)
        : [n]"r"(n), [dz]"r"(deltaz), [du]"f"(deltauv.x), [dv]"f"(deltauv.y), [tx]"r"(txl)
        : "memory");
      return;
    }
#endif
#pragma GCC unroll 1
    for(int x=sx;x<ex;x++){
      zv += deltaz;
      uv += deltauv;
      if(zv < zlinebuf[x]){
        int u = (int)(uv.x) & 0xFF;
        int v = (int)(uv.y) & 0xFF;
        uint16_t dtx = txl[TEX_IDX(u, v)];
#ifdef TEX_KEY
        if(KEY && dtx == key) continue;   /* alpha test (前髪など) */
#endif
        zlinebuf[x] = zv;
        buff[x] = dtx;   /* already in buffer byte order */
      }
    }
}
static inline __attribute__((always_inline)) void span_fill(uint16_t *zlinebuf, uint16_t *buff, int sx, int ex,
    uint16_t pz1, const fvector2 &pt1, int deltaz, const fvector2 &deltauv, const uint16_t *txl SPAN_KEY_ARG){
#ifdef FAST_Z
    deltaz = 0;
#endif
    span_fill2(zlinebuf, buff, sx, ex, pz1 - (deltaz>>1), pt1 - deltauv*0.5f, deltaz, deltauv, txl SPAN_KEY);
}

/* one scanline between the edge points (px1 left, px0 right): z and uv interpolated across it. Shared by
   draw() and draw_flat() so both write exactly the same pixels. */
static inline __attribute__((always_inline)) void span_row(uint16_t *zlinebuf, uint16_t *buff, float px0, float px1,
    uint16_t pz0, uint16_t pz1, const fvector2 &pt0, const fvector2 &pt1, const uint16_t *txl SPAN_KEY_ARG){
    int sx = (px1-0.01f);
    int ex = (px0+0.01f);
    int deltaz = 0;
    fvector2 deltauv(0,0);
    {
      const int w = ex - sx;
      if((unsigned)w <= (unsigned)window_width + 1 && w != 0){
        const float d_x = g_rcp_w[w];
        deltaz = (pz0-pz1)*d_x;
        deltauv = (pt0-pt1)*d_x;
      }else if(w != 0){                 /* off-screen extremes: rows wider than the table */
        const float d_x = frecip1((float)w);
        deltaz = (pz0-pz1)*d_x;
        deltauv = (pt0-pt1)*d_x;
      }
    }
    span_fill(zlinebuf, buff, sx, ex, pz1, pt1, deltaz, deltauv, txl SPAN_KEY);
}

/* Affine scanline rasteriser: edges step x per row and the left edge also z / uv; each row steps z / uv
   along x by the triangle's slopes (TRI_GRAD) or by its end-to-end difference over its width (ROW_SLOPES).
   z stays interpolated per pixel either way: near-coplanar decals such as the tie keep their order with it. */
IRAM_ATTR int texturetriangle::draw(uint16_t *zlinebuf,uint16_t *buff,int dry){
  /* per-scanline state kept in locals: the triangle object sits in PSRAM. Written back only when the
     triangle continues into the next band. */
  float px0 = pdx[0], px1 = pdx[1];
  uint16_t pz0 = pdz[0], pz1 = pdz[1];
  fvector2 pt1 = pdt[1];
  fvector2 pt0 = pdt[0];
  int ph = phase, yn = yno;
  const int ymn = ymin, ymx = ymax;
  const int ymid = (int)ymiddle;   /* vertex rows are snapped to integers */
  if (!g_rcp_ok) rcp_init();
  float dx0 = delta[ph][0], dx1 = delta[ph][1];
  int16_t dz0 = zdelta[ph][0], dz1 = zdelta[ph][1];
  fvector2 dt0 = uvdelta[ph][0], dt1 = uvdelta[ph][1];

  const uint16_t *txl = tx;
#ifdef TEX_KEY
  const uint16_t key = tex_lcd(TEX_KEY);
#endif

  int i=0;
  if(ymn+yn > dry){
    i = ymn-dry;
    zlinebuf += window_width*(i);
    buff += window_width*(i);
  }

#ifdef TRI_GRAD
  /* z / uv slopes along x solved once per triangle (triangle_set keeps them in the right edge's slots):
     only the left edge carries z and uv from row to row */
  const fvector2 guv = uvdelta[0][0];
  const int gz = (int)uvdelta[1][0].x;
  (void)pz0; (void)pt0; (void)dz0; (void)dt0;
  /* the row ends carried with their rounding bias and z / uv already half a step back, so a row starts
     with two conversions and no arithmetic (1.5 % faster on the device, same pixels on the PC) */
  float lx = px1 - 0.01f, rx = px0 + 0.01f;
  int zs = pz1 - (gz >> 1);
  fvector2 us = pt1 - guv * 0.5f;
#endif
#ifdef TRI_GRAD
  /* the rows of this call counted up front (up to the middle vertex's row, then the rest, to the band's or
     the triangle's end) instead of three tests per row (0.4 % faster on the device, same pixels) */
#ifndef X_INSIDE
#define X_INSIDE 1
#endif
#ifndef NOKEY_SPANS
#define NOKEY_SPANS 1   /* triangles on textures with no key texel draw without the alpha test */
#endif
  /* X_INSIDE: a triangle whose snapped x range keeps 2 pixels inside both screen edges (triangle_set flags
     it in the unused uvdelta[1][0].y) skips the per-row x clip: its row ends cannot leave the screen */
  auto rows = [&](auto clipc, auto keyc) __attribute__((always_inline)) -> bool {
    constexpr bool C = decltype(clipc)::value, K = decltype(keyc)::value;
    {
      const int y = ymn + yn;
      const int total = ymx - y + 1 > 1 ? ymx - y + 1 : 1;       /* rows left in the triangle (>= 1 drawn) */
      const int room = DRAW_NLINES - i;
      const bool finishes = total <= room;
      int left = finishes ? total : room;
      auto run = [&](int n) __attribute__((always_inline)) {
        for (; n > 0; n--) {
          span_fill2<C, K>(zlinebuf, buff, (int)lx, (int)rx, zs, us, gz, guv, txl SPAN_KEY);
          rx += dx0; lx += dx1; zs += dz1; us += dt1;
          zlinebuf += window_width; buff += window_width;
        }
      };
      if (ph == 0) {
        int n0 = ymid - y + 1; if (n0 < 1) n0 = 1;              /* rows up to and including the middle row */
        if (n0 <= left) {
          run(n0 - 1);
          span_fill2<C, K>(zlinebuf, buff, (int)lx, (int)rx, zs, us, gz, guv, txl SPAN_KEY);
          ph = 1;   /* the step after the middle row already takes the lower edges' slopes */
          dx0 = delta[1][0]; dx1 = delta[1][1]; dz1 = zdelta[1][1]; dt1 = uvdelta[1][1];
          rx += dx0; lx += dx1; zs += dz1; us += dt1;
          zlinebuf += window_width; buff += window_width;
          yn += n0; left -= n0;
        }
      }
      run(left); yn += left;
      return finishes;
    }
    return false;
  };
  /* flags from triangle_set in the unused uvdelta[1][0].y: 1 = inside (X_INSIDE), 2 = texture without key texels */
  const int fl = (int)uvdelta[1][0].y;
#if defined(TEX_KEY) && NOKEY_SPANS
  if (fl & 2) {
#if X_INSIDE
    if (fl & 1) { if (rows(std::false_type{}, std::false_type{})) return 1; }
    else
#endif
    if (rows(std::true_type{}, std::false_type{})) return 1;
  } else
#endif
  {
#if X_INSIDE
    if (fl & 1) { if (rows(std::false_type{}, std::true_type{})) return 1; }
    else
#endif
    if (rows(std::true_type{}, std::true_type{})) return 1;
  }
#else
  while(i<DRAW_NLINES){
    span_row(zlinebuf,buff,px0,px1,pz0,pz1,pt0,pt1,txl SPAN_KEY);
    //三角型の真ん中のところに達したか？
    if(yn+ymn >= ymid && ph == 0){
      ph=1;
      dx0 = delta[1][0]; dx1 = delta[1][1];
      dz0 = zdelta[1][0]; dt0 = uvdelta[1][0];
      dz1 = zdelta[1][1]; dt1 = uvdelta[1][1];
    }
    yn++;

    px0 += dx0; px1 += dx1;
    pz0 += dz0; pz1 += dz1;
    pt0 += dt0; pt1 += dt1;

    if(yn+ymn > ymx)return 1;
    zlinebuf += window_width;
    buff += window_width;
    i++;
  }
#endif
  //to be continued.
#ifdef TRI_GRAD
  px0 = rx - 0.01f; px1 = lx + 0.01f; pz1 = (uint16_t)(zs + (gz >> 1)); pt1 = us + guv * 0.5f;
#endif
  pdx[0] = px0; pdx[1] = px1;
  pdz[0] = pz0; pdz[1] = pz1;
  pdt[0] = pt0; pdt[1] = pt1;
  phase = ph; yno = yn;
  return 0;
}

/* A triangle whose snapped vertices all lie on one row. triangle_set() would leave every slope at zero
   and draw() would fill one span between the first two vertices (in the order given: the y sort swaps
   nothing); this draws that span straight away, without the triangle object. Returns false, touching
   nothing, when the row is not in this band (binned by the unsnapped y, it can round into the next):
   then the caller takes the usual way, which carries it over. */
IRAM_ATTR bool texturetriangle::draw_flat(const fvector4 px[3],const texture_t *tex,const fvector2 puv[3],
                                          uint16_t *zlinebuf,uint16_t *buff,int dry){
  const float y0 = (int)(px[0].y+0.5f);
  if(y0>=window_height-1) return true;   /* triangle_set: nothing to draw */
  if(y0 <= 0) return true;
  const int ymn = y0;
  const int i = ymn > dry ? ymn - dry : 0;
  if(i >= DRAW_NLINES) return false;
  if(!g_rcp_ok) rcp_init();
  const float x0 = (int)(px[0].x+0.5f), x1 = (int)(px[1].x+0.5f), x2 = (int)(px[2].x+0.5f);
  float px0, px1; uint16_t pz0, pz1; fvector2 pt0, pt1;
  if(x1 >= x2){
    px0 = x1; px1 = x0;
    pz0 = px[1].z*65536; pz1 = px[0].z*65536;
    pt0 = puv[1]; pt1 = puv[0];
  }else{
    px0 = x0; px1 = x1;
    pz0 = px[0].z*65536; pz1 = px[1].z*65536;
    pt0 = puv[0]; pt1 = puv[1];
  }
#ifdef FAST_Z
  pz0 = pz1 = (px[0].z + px[1].z + px[2].z) * (65536.f / 3.f);
#endif
#ifdef TEX_KEY
  const uint16_t key = tex_lcd(TEX_KEY);
#endif
  span_row(zlinebuf+window_width*i,buff+window_width*i,px0,px1,pz0,pz1,pt0,pt1,tex->tx SPAN_KEY);
  return true;
}

IRAM_ATTR int texturetriangle::triangle_set(fvector4 px[3],const float col,const texture_t *tex,const fvector2 puv[3]){
  tx = tex->tx;
  if(!g_rcp_ok) rcp_init();
  yno=0;
  phase = 0;
  this->col = col;

  /* screen positions snapped to pixels (written back: the near-clip split reuses them) */
  for(int i=0;i<3;i++){
    px[i].x = (int)(px[i].x+0.5f);
    px[i].y = (int)(px[i].y+0.5f);
  }
#ifdef FAST_Z   /* experiment: one depth per triangle (the mean), so every z slope is zero */
  { const float zc = (px[0].z + px[1].z + px[2].z) * (1.f / 3.f); px[0].z = px[1].z = px[2].z = zc; }
#endif
  /* sort top to bottom by index */
  int a=0,b=1,c=2,t;
  if(px[a].y > px[b].y){ t=a; a=b; b=t; }
  if(px[a].y > px[c].y){ t=a; a=c; c=t; }
  if(px[b].y > px[c].y){ t=b; b=c; c=t; }
  const float x0=px[a].x, y0=px[a].y, z0=px[a].z;
  const float x1=px[b].x, y1=px[b].y, z1=px[b].z;
  const float x2=px[c].x, y2=px[c].y, z2=px[c].z;
  const fvector2 uv0=puv[a], uv1=puv[b], uv2=puv[c];

  if(y0>=window_height-1) return -1;
  if(y2 <= 0) return -1;

  ymin = y0;
  ymax = y2>=window_height ? window_height-1 : y2;

  float top_btm_x = x0, top_mid_x = x0;
  float top_btm_z = z0, top_mid_z = z0;
  fvector2 top_mid_uv = uv0, top_btm_uv = uv0;

  if(y0==y1){
    phase=1;
    top_mid_x = x1;
    top_mid_z = z1;
    top_mid_uv = uv1;
  }

  if (y0 < 0) {
    ymin = 0;
    if (y1 >= 0) {
      if(y0 != y1){
        float d_y = y1 * frecip(y0 - y1);
        top_mid_x = (x1 - x0) * d_y + x1;
        top_mid_z = (z1 - z0) * d_y + z1;
        top_mid_uv = (uv1-uv0) * d_y + uv1;
      }
    }else{
      if(y1!=y2){
        float d_y = y2 * frecip(y1 - y2);
        top_mid_x = (x2 - x1) * d_y + x2;
        top_mid_z = (z2 - z1) * d_y + z2;
        top_mid_uv = (uv2-uv1) * d_y + uv2;
      }
    }
    if(y0 != y2){
      float d_y = y2 * frecip(y0 - y2);
      top_btm_x = (x2 - x0) * d_y + x2;
      top_btm_z = (z2 - z0) * d_y + z2;
      top_btm_uv = (uv2-uv0) * d_y + uv2;
    }
  }

#ifdef TRI_GRAD
  /* only the left edge(s) carry z and uv (draw() takes the x slopes from the plane), so the right edge
     gets x alone: the edge's 1/(row count) once, x slopes for all three edges, z / uv slopes for the left */
  const float iy_tm = y2 != y1 ? -RCP_ROWS(y2-y1) : 0.f;   /* b -> c */
  const float iy_mb = y1 != y0 ? RCP_ROWS(y1-y0) : 0.f;    /* a -> b */
  const float iy_tb = y2 != y0 ? RCP_ROWS(y2-y0) : 0.f;    /* a -> c */
  const float delta_top_mid = (x1-x2)*iy_tm, delta_mid_btm = (x1-x0)*iy_mb, delta_top_btm = (x2-x0)*iy_tb;
  const float split_x = y2 != y0 ? (x2-x0)*(y1-y0)*iy_tb + x0 : x2;
  if(x1 >= split_x){            /* middle vertex on the right: the long edge a -> c is the left one */
    pdx[0] = top_mid_x;
    pdx[1] = top_btm_x;
    pdz[1] = top_btm_z*65536;
    pdt[1] = top_btm_uv;
    delta[1][0]=delta_top_mid;
    delta[1][1]=delta_top_btm;
    delta[0][0]=delta_mid_btm;
    delta[0][1]=delta_top_btm;
    zdelta[1][1]=zdelta[0][1]=(z2-z0)*iy_tb*65536;
    uvdelta[1][1]=uvdelta[0][1]=(uv2-uv0)*iy_tb;
  }else{                        /* middle vertex on the left: a -> b, then b -> c */
    pdx[0] = top_btm_x;
    pdx[1] = top_mid_x;
    pdz[1] = top_mid_z*65536;
    pdt[1] = top_mid_uv;
    delta[1][0]=delta_top_btm;
    delta[1][1]=delta_top_mid;
    delta[0][0]=delta_top_btm;
    delta[0][1]=delta_mid_btm;
    zdelta[1][1]=(z1-z2)*iy_tm*65536;
    zdelta[0][1]=(z1-z0)*iy_mb*65536;
    uvdelta[1][1]=(uv1-uv2)*iy_tm;
    uvdelta[0][1]=(uv1-uv0)*iy_mb;
  }
#else
  float delta_top_mid = 0, zdelta_top_mid = 0;
  float delta_mid_btm = 0, zdelta_mid_btm = 0;
  float delta_top_btm = 0, zdelta_top_btm = 0;
  fvector2 uvdelta_top_mid(0,0), uvdelta_mid_btm(0,0), uvdelta_top_btm(0,0);

  if(y2!=y1){
    float iy = -RCP_ROWS(y2-y1);
    delta_top_mid = (x1-x2)*iy;
    zdelta_top_mid = (z1-z2)*iy;
    uvdelta_top_mid = (uv1-uv2)*iy;
  }
  if(y1!=y0){
    float iy = RCP_ROWS(y1-y0);
    delta_mid_btm = (x1-x0)*iy;
    zdelta_mid_btm = (z1-z0)*iy;
    uvdelta_mid_btm = (uv1-uv0)*iy;
  }
  float split_x = x2;
  if(y2!=y0){
    float iy = RCP_ROWS(y2-y0);
    delta_top_btm = (x2-x0)*iy;
    zdelta_top_btm = (z2-z0)*iy;
    uvdelta_top_btm = (uv2-uv0)*iy;
    split_x = (x2-x0)*(y1-y0)*iy + x0;
  }

  if(x1 >= split_x){
    pdx[0] = top_mid_x;
    pdx[1] = top_btm_x;
    pdz[0] = top_mid_z*65536;
    pdz[1] = top_btm_z*65536;
    pdt[0] = top_mid_uv;
    pdt[1] = top_btm_uv;
    delta[1][0]=delta_top_mid;
    delta[1][1]=delta_top_btm;
    delta[0][0]=delta_mid_btm;
    delta[0][1]=delta_top_btm;
    zdelta[1][0]=zdelta_top_mid*65536;
    zdelta[1][1]=zdelta_top_btm*65536;
    zdelta[0][0]=zdelta_mid_btm*65536;
    zdelta[0][1]=zdelta_top_btm*65536;
    uvdelta[1][0]=uvdelta_top_mid;
    uvdelta[1][1]=uvdelta_top_btm;
    uvdelta[0][0]=uvdelta_mid_btm;
    uvdelta[0][1]=uvdelta_top_btm;
  }else{
    pdx[0] = top_btm_x;
    pdx[1] = top_mid_x;
    pdz[0] = top_btm_z*65536;
    pdz[1] = top_mid_z*65536;
    pdt[0] = top_btm_uv;
    pdt[1] = top_mid_uv;
    delta[1][0]=delta_top_btm;
    delta[1][1]=delta_top_mid;
    delta[0][0]=delta_top_btm;
    delta[0][1]=delta_mid_btm;
    zdelta[1][0]=zdelta_top_btm*65536;
    zdelta[1][1]=zdelta_top_mid*65536;
    zdelta[0][0]=zdelta_top_btm*65536;
    zdelta[0][1]=zdelta_mid_btm*65536;
    uvdelta[1][0]=uvdelta_top_btm;
    uvdelta[1][1]=uvdelta_top_mid;
    uvdelta[0][0]=uvdelta_top_btm;
    uvdelta[0][1]=uvdelta_mid_btm;
  }
#endif
#ifdef TRI_GRAD
  { /* plane slopes along x from the snapped vertices; draw() steps only the left edge */
    const float ax = x1 - x0, ay = y1 - y0, bx = x2 - x0, by = y2 - y0, den = ax * by - bx * ay;
    float gu = 0.f, gv = 0.f, gz = 0.f;
    if (den != 0.f) {
      const float id = frecip(den);
      gu = ((uv1.x - uv0.x) * by - (uv2.x - uv0.x) * ay) * id;
      gv = ((uv1.y - uv0.y) * by - (uv2.y - uv0.y) * ay) * id;
      gz = ((z1 - z0) * by - (z2 - z0) * ay) * id * 65536.f;
    }
    uvdelta[0][0] = fvector2(gu, gv);
    float xl = x0 < x1 ? x0 : x1, xr = x0 < x1 ? x1 : x0;
    if (x2 < xl) xl = x2;
    if (x2 > xr) xr = x2;
    uvdelta[1][0] = fvector2(gz, (float)(((xl >= 2.f && xr <= window_width - 3) ? 1 : 0) | (tex->nokey ? 2 : 0)));
  }
#endif
  ymiddle = y1;
  isexisting = 1;

  return 0;
}
