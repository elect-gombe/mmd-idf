/**
Copyright (c) 2018 Gombe.

This software is released under the MIT License.
http://opensource.org/licenses/mit-license.php
*/
#ifndef __TEXTURE_POLY_H
#define __TEXTURE_POLY_H

#include "triangle.hpp"
#include "fvector2.hpp"
#include "fvector4.hpp"

#ifdef PC_PNG
#define IRAM_ATTR
#else
#define IRAM_ATTR __attribute__((section(".iram1")))
#endif

/* Textures are kept "LCD ready" (render_core.hpp rc_tex_prepare): texel (u,v) at tx[u + (v<<8)] (the
   old lookup read tx[65535 - that]) and already in the draw buffer's byte order, so the span loops store
   it as is. tex_lcd(c) maps a plain RGB565 value to that order (whatever putpixel does). */
/* texel (u, v) (both 0..255) in the LCD-ready texture; TEX_HALF keeps 128 x 128 textures (see texturepoly.cpp) */
#ifdef TEX_HALF
#define TEX_IDX(u, v) (((u) >> 1) + (((v) >> 1) << 7))
#define TEX_TEXELS 16384
#else
#define TEX_IDX(u, v) ((u) + ((v) << 8))
#define TEX_TEXELS 65536
#endif
#define TEX_LCD_DECL static inline uint16_t tex_lcd(uint16_t c) { uint16_t b; putpixel(&b, 0, c); return b; }

//テクスチャ型
struct texture_t{
  const uint16_t *tx;
  bool nokey;   /* no texel of this texture is the transparent key: the span loops skip the alpha test */
  // vector2 size;//未実装
};


//テクスチャのついた三角形描画はtriangleを継承しますが、ほとんどオーバーライドしています。速度の問題とかあるんで
class texturetriangle:public triangle{
private:
  //テクスチャデータ
  const uint16_t *tx;
  //テクスチャ内座標
  fvector2 pdt[2];
  fvector2 uvdelta[2][2];
public:
  texturetriangle(){}
  int triangle_set(fvector4 px[3],float c,const texture_t *t,const fvector2 puv[3]);
  int draw(uint16_t *zlinebuf,uint16_t *buff,int dry);
  static bool draw_flat(const fvector4 px[3],const texture_t *t,const fvector2 puv[3],uint16_t *zlinebuf,uint16_t *buff,int dry);
  static bool LessZ(const texturetriangle& rLeft, const texturetriangle& rRight) ;
};

#endif
