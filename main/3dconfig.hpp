#include <stdint.h>
#if __has_include("variant.h")
#include "variant.h"
#endif
/**
Copyright (c) 2018 Gombe.

This software is released under the MIT License.
http://opensource.org/licenses/mit-license.php
*/

#ifndef _3DCONFIG
#define _3DCONFIG

#if TALL480   /* experiment: render 320 x 480, the LCD turned to landscape (320 x 240) shows the top half */
const static int window_width = 320;
const static int window_height = 480;
#ifndef LCD_ROWS_SENT
#define LCD_ROWS_SENT 240   /* bands below this are drawn but not sent (480: all sent, e.g. a fast bus) */
#endif
/* measured best for this mode (min 28.9 fps): 30-line bands, 4 transfer buffers + 1 scratch for the unsent
   bands, the next frame's bl run at band 2 whenever the last frame waited 3 ms for DMA (counting the wait
   its own early bl filled) */
#ifndef DRAW_NLINES
#define DRAW_NLINES 30
#endif
#ifndef LCD_NBUF
#define LCD_NBUF 4
#endif
#ifndef LCD_NSCR
#define LCD_NSCR 1
#endif
#ifndef BL_AHEAD_BAND
#define BL_AHEAD_BAND 2
#endif
#ifndef BL_AHEAD_US
#define BL_AHEAD_US 2000
#endif
#ifndef BL_AHEAD_PREV_US
#define BL_AHEAD_PREV_US 3000
#endif
#else
const static int window_width = 240;
const static int window_height = 320;
#endif
#define NBANDS (window_height / DRAW_NLINES)
const static int window_y_offset = 0;

#define ENDIAN_LITTLE

//#define DISABLE_ANIMATION


#ifndef DRAW_NLINES
#define DRAW_NLINES (40)   /* band height: 40 lines x 4 buffers (frees RAM for the extra buffers; 80 x 2 left
                              frames that were heavy on both CPU and LCD transfer past 33 ms) */
#endif

#ifndef SPI_STATS
#define SPI_STATS 0   /* 1: per-frame SPI ISR timing (FS lines) */
#endif
#ifndef LCD_NBUF
#define LCD_NBUF 4   /* band buffers in rotation: one being drawn, up to LCD_NBUF-1 queued to the LCD */
#endif

#ifndef USE_PSRAM_TEXTURES
#define USE_PSRAM_TEXTURES 1
#endif
#ifdef MMD_NEW
#define MAXPROC_POLYNUM (512)
#define TEX_KEY 0xF81F   /* transparent texel written by tools/pmx2h.py */
#else
#define MAXPROC_POLYNUM (300)
#endif

#ifndef PC
  #define OMIT_ZBUFFER_CONFLICT
//comment out if U use M5Stack.
  #define ILI9341
  #define PROCESSNUM 2
#else
//  #define OUTPUTTERMINAL
  #define USE_SDL
  #define PROCESSNUM 1
#endif

// DO NOT CHANGE HERE
#ifdef OUTPUTTERMINAL
#undef ENDIAN_LITTLE
#endif

#endif

#ifndef PUTPIXEL_DEFINED
#define PUTPIXEL_DEFINED
// RGB565のバイト順を整えて1ピクセル格納する（両描画パス共通）
static inline void putpixel(uint16_t *buff,int idx,uint16_t dtx){
#ifdef ENDIAN_LITTLE
  buff[idx]=(uint16_t)((dtx>>8)|(dtx<<8));
#else
  buff[idx]=dtx;
#endif
}
#endif
