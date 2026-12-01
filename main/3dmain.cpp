/**
Copyright (c) 2018 Gombe.

This software is released under the MIT License.
http://opensource.org/licenses/mit-license.php
*/

#include "fvector4.hpp"
#include "matrix4.hpp"
#include "quaternion.hpp"
#include "texturepoly.hpp"
#include "variant.h"   /* MEM_* switches for placement experiments (empty = defaults) */
#include "3dconfig.hpp"
#ifndef MEM_BUF_PSRAM
#define MEM_BUF_PSRAM 0      /* 1: draw buffers + z buffer in PSRAM instead of internal RAM */
#endif
#ifndef MEM_TEX_FLASH
#define MEM_TEX_FLASH 0      /* 1: textures read from flash (no PSRAM copy) */
#endif
#ifndef MEM_MODEL_FLASH
#define MEM_MODEL_FLASH 0    /* 1: faces / UVs / bone indices read from flash (no PSRAM copy) */
#endif
#ifndef MEM_FACES_INTERNAL
#define MEM_FACES_INTERNAL 0 /* 1: the packed face array in internal RAM */
#endif
#ifndef MEM_TRI_INTERNAL
#define MEM_TRI_INTERNAL 1   /* the triangle pool in internal RAM as far as 24 KB stay free (0: all PSRAM) */
#endif
/* #define BONE_DUMP_DYN */
#ifndef PC
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/rmt_tx.h"
#endif
/* #define DUAL_IK */
#define BBOX_DEBUG 1
#ifndef PCPROF
#define PCPROF 0   /* 1: dual-core PC sampling profiler: dumps once over serial, see tools/pcprof.py */
#endif
#include "esp32s3/rom/cache.h"
#include <unistd.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#ifdef MMD_NEW
#include "esp_attr.h"
extern float g_anim_speed;
extern float g_anim_time_s;
#else
#include "skeletal-animation.hpp"
#endif

#ifdef USE_SDL
#include <SDL2/SDL.h>
#endif

#ifdef MMD_NEW
#include "model1052.h"
#ifdef MMD_BLOB
#include "mmd_blob.h"
#include "model_blob_id.h"
#include "esp_flash.h"
#include "esp_flash_partitions.h"
/* textures, motion keys and morph items come from the "model" flash partition (tools/mkblob.sh writes the
   blob, tools/flash_blob.sh flashes it), read into PSRAM before anything touches the model. The partition
   table is read directly: esp_partition_find_first() keeps its partition list in internal RAM, right in the
   middle of the free block the band buffers need. */
static void mmd_blob_load(void) {
  uint32_t off = 0, size = 0;
  for (int i = 0; i < ESP_PARTITION_TABLE_MAX_LEN / (int)sizeof(esp_partition_info_t); i++) {
    esp_partition_info_t e;
    if (esp_flash_read(NULL, &e, CONFIG_PARTITION_TABLE_OFFSET + i * sizeof(e), sizeof(e)) != ESP_OK || e.magic != ESP_PARTITION_MAGIC) break;
    if (e.type == PART_TYPE_DATA && e.subtype == 0x40 && !strncmp((const char *)e.label, "model", sizeof(e.label))) { off = e.pos.offset; size = e.pos.size; break; }
  }
  uint8_t *b = off ? (uint8_t *)heap_caps_malloc(MMD_BLOB_BYTES, MALLOC_CAP_SPIRAM) : NULL;
  if (!b || size < MMD_BLOB_BYTES || esp_flash_read(NULL, b, off, MMD_BLOB_BYTES) != ESP_OK ||
      !mmd_blob_bind(b, MMD_BLOB_BYTES, MMD_BLOB_ID)) {
    printf("model blob %08X (%u bytes) missing or different in the \"model\" partition: run tools/flash_blob.sh\n",
           (unsigned)MMD_BLOB_ID, (unsigned)MMD_BLOB_BYTES);
    abort();
  }
  printf("model blob %08X: %u bytes into PSRAM\n", (unsigned)MMD_BLOB_ID, (unsigned)MMD_BLOB_BYTES);
}
#endif
#include "mmd_runtime.hpp"
#define pointvec_flash pointvec
#define polyvec_flash polyvec
#define point_uv_flash point_uv
#define bone_index_flash bone_index
typedef mmd_material_t material_t;
#else
#include "poly.h"
#endif

#define POLYNUM int(sizeof(polyvec_flash)/sizeof(polyvec_flash[0]))
#define POINTNUM int(sizeof(pointvec_flash)/sizeof(pointvec_flash[0]))

static const fvector3_t *pointvec_p;
static const int (*polyvec_p)[3];
static const fvector2_t *point_uv_p;
static const uint16_t *bone_index_p;
#ifndef MMD_NEW
const motion_t *motion_p;
const mixedbone_t *mixedbone_p;
static bone_t *bones_ps;
#endif
static material_t *materiallist_p;
static const uint16_t **texturelist_p;

extern "C"{
  int main3d();
  void *vTask(void*);
  int kbhit(void);
  void send_line(int ypos, uint8_t *line) ;
  void send_rect(int ypos, int x0, int x1, int rows, uint16_t *data);
  typedef struct { int16_t x0, x1, y, rows; uint16_t *px; } lcd_rect_t;   /* px: its rows back to back */
  void send_rects(const lcd_rect_t *r, int n, uint16_t *data);
  void spi_wait(void);
  void spi_keep_inflight(int n);
}

enum vtaskstate{
  VTASK_WAIT,
  VTASK_VERTEX_CALCULATION,
  VTASK_POLY_GENERATE,
  VTASK_POLY_DRAW,
  VTASK_IK,
  VTASK_PHYS,
  VTASK_FLOOR,
  VTASK_SCAN,
  VTASK_BIN,
  VTASK_SCATTER,
  VTASK_EARLY,   /* next band, started while core 0 still sends the current one */
};

struct{
  volatile enum vtaskstate vtaskstate;
#ifndef OMIT_ZBUFFER_CONFLICT
  uint16_t *drawbuff;
  unsigned short *zbuff;
#endif
} clientps[PROCESSNUM-1];

/* TALL480: bands below the LCD (drawn, never sent) use LCD_NSCR scratch buffers of their own, alternating so
   core 1's early start of the next band never shares one. They never wait for the SPI: with the transfer
   ring only, those bands reused buffers still being sent and the bottom half waited for the top half's transfer. */
#ifndef LCD_NSCR
#ifdef LCD_ROWS_SENT
#define LCD_NSCR 2
#else
#define LCD_NSCR 0
#endif
#endif
#define LCD_NBUFS (LCD_NBUF+LCD_NSCR)
#if defined(BAND_PAIR) && BAND_PAIR && LCD_NSCR > 0
#error "BAND_PAIR: the band buffers must form one transfer ring (LCD_NSCR 0)"
#endif
#ifndef PAIR_FREE
#define PAIR_FREE 3   /* BAND_PAIR: buffers from the step's first one whose sends must be done (3: its two + the z) */
#endif
uint16_t *g_drawbuff[LCD_NBUFS];
#if PCPROF
#include "pcprof.h"
#define PC_PHASE(x) (g_pc_phase = (x))
#else
#define PC_PHASE(x) ((void)0)
#endif
uint16_t *g_stage=NULL;
static uint16_t g_ovl[64*16];
static int64_t g_dma_bytes;   /* pixels sent to the LCD, bytes (PROF prints the 40 MHz wire time) */
uint16_t *g_zbuff;

fvector4 *poly_transed;
Matrix4 m;

#define ZNEAR 0.1f
#ifdef MMD_NEW
static int64_t mmd_now_us(){ return esp_timer_get_time(); }
/* periodic console lines: formatted into a buffer and handed to the UART driver in one call (through
   stdout the console VFS passes the driver one character at a time: ~5 ms for a few lines) */
#include <stdarg.h>
#include "driver/uart.h"
static void con_printf(const char *fmt, ...) {
  char b[256];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
  if (n > 0) uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, b, n);
}
#define MMD_PRINTF con_printf
#include "mmd_glue.hpp"
static void (*volatile g_phys_fn)(void *, int);
static void *volatile g_phys_ctx;
#endif

IRAM_ATTR float loadPower(// const fvector3 &light_pos,
		const fvector3 &light_n,const fvector4 obj[3]){
  fvector3 light_obj;
  fvector3 n;
  fvector4 obj_pos;
  float cos_cross;

  obj_pos = obj[0]+obj[1]+obj[2];
  obj_pos.x = obj_pos.x / 3;
  obj_pos.y = obj_pos.y / 3;
  obj_pos.z = obj_pos.z / 3;

  n = calc_nv(obj);
  cos_cross = light_n * n;

  return cos_cross;// * light_obj_dist/65536;
}

const int SIZE_TEX = 256;

uint8_t drawidx[POLYNUM];

#define TRI_MULTI 4

static
texturetriangle *tri[(MAXPROC_POLYNUM+TRI_MULTI-1)/TRI_MULTI];

int draw_y;
fvector3 veye;
int lastbuff = 0;
static int g_ring = 0;   /* transfer ring position of the next sent band (LCD_NSCR > 0) */
static inline bool band_unsent(int b){
#if LCD_NSCR > 0
  return b*DRAW_NLINES >= LCD_ROWS_SENT;
#else
  (void)b; return false;
#endif
}
/* buffer of band draw_y+1 (the next frame's band 0 after the last), from the current band's */
static inline int next_buf(int draw_y){
  const int nb=(draw_y+1)%(window_height/DRAW_NLINES);
  if(band_unsent(nb)) return LCD_NBUF+(nb%(LCD_NSCR>0?LCD_NSCR:1));
  return band_unsent(draw_y) ? g_ring : (lastbuff+1)%LCD_NBUF;
}
/* Band pipelining: after the scan of band n, core 1 starts band n+1 (waits for that buffer's previous
   DMA, clears it, draws its share of the continuing triangles, generates from the shared counter)
   while core 0 packs and sends band n, then joins. The draw / generate passes use g_rband; core 0's
   send path keeps using draw_y. */
static volatile int g_rband;
static uint32_t g_pairs;   /* BAND_PAIR: two-band steps (PROF prints them per frame) */
/* band that runs the next frame's bl when transfer-bound: the last one; TALL480 the first unsent one, while
   the queue still holds the top half's last bands (the unsent bands after it leave the SPI idle otherwise) */
#ifndef BL_AHEAD_BAND
#ifdef LCD_ROWS_SENT
#define BL_AHEAD_BAND (LCD_ROWS_SENT/DRAW_NLINES)
#else
#define BL_AHEAD_BAND (window_height/DRAW_NLINES-1)
#endif
#endif
/* the last frame waited this long for DMA: run the bl ahead whatever this frame has waited so far. Needed
   when BL_AHEAD_BAND is early (TALL480's top half: the first bands find their buffers free, so this frame's
   own wait says nothing yet). Off by default. */
/* pixel clock for the wire time printed by PROF / SLOWDBG */
#ifdef LCD_PX_HZ
#define WIRE_HZ ((double)(LCD_PX_HZ))
#else
#define WIRE_HZ 40e6
#endif
#ifndef BL_AHEAD_PREV_US
#define BL_AHEAD_PREV_US 1000000000LL
#endif
#ifndef BL_AHEAD_US
#define BL_AHEAD_US 6000   /* DMA wait (us) by the second-to-last band's scan that moves the next bl ahead */
#endif
#define RC_BAND g_rband
static uint16_t *volatile g_early_buf;
static volatile uint32_t g_early_need;
static volatile int g_early_cleared;
static uint32_t g_buf_need[LCD_NBUFS];        /* g_spi_done_seq at which a draw buffer's last send is done */
extern "C" { extern volatile uint32_t g_spi_done_seq; uint32_t spi_queued_seq(void); }
#if SPI_STATS
extern "C" { extern volatile uint32_t g_ss_busy, g_ss_gap, g_ss_starve, g_ss_n, g_ss_bits; }
#endif

#ifndef MMD_NEW
bonelist bl;
#endif

#include "render_core.hpp"   /* calc_vertices, generate_polygons_and_draw, draw_polygons (shared with the PC build) */

/* fill n bytes (multiple of 16, p 16-byte aligned) with a 32-bit pattern: PIE 128-bit stores */
static inline void fill128(void *p, uint32_t v, int n){
#if defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(NO_PIE_FILL)
  volatile uint32_t pat=v;
  int n16=n>>4;
  __asm__ volatile(
    "ee.vldbc.32 q0, %[v]\n"
    "loopnez %[n], 1f\n"
    "ee.vst.128.ip q0, %[p], 16\n"
    "1:\n"
    : [p]"+r"(p) : [v]"r"(&pat), [n]"r"(n16) : "memory");
#else
  for(int i=0;i<n/4;i++) ((uint32_t*)p)[i]=v;
#endif
}
void initialize_g_draw_buffer(void){
  fill128(g_zbuff,0xFFFFFFFFu,window_width*DRAW_NLINES*2);
  fill128(g_drawbuff[lastbuff],0x84108410u,window_width*DRAW_NLINES*2);/*RGB*/
}

void initialize_draw_buffer(int ps){
#ifndef OMIT_ZBUFFER_CONFLICT
  for(int i=0;i<window_width*DRAW_NLINES;i++){
    clientps[ps].zbuff[i]=65535;
    clientps[ps].drawbuff[i]=0x8410;/*RGB*/
  }
#endif
}



#ifndef RECT_SUB
#define RECT_SUB 20          /* rows per SPI sub-rectangle (16: more ISR load than DMA saved) */
#endif
#ifndef RECT_MERGE_PX
#define RECT_MERGE_PX 600    /* merge neighbours when that sends at most this many extra pixels */
#endif
#define RECT_NSUB ((DRAW_NLINES+RECT_SUB-1)/RECT_SUB)
static int g_sxmin[NBANDS][RECT_NSUB], g_sxmax[NBANDS][RECT_NSUB];   /* last frame's range per band / sub-band */
#ifdef BBOX_DEBUG
static int g_dbgl[NBANDS][RECT_NSUB], g_dbgr[NBANDS][RECT_NSUB];     /* columns of the debug frame on the LCD (-1: none) */
#endif
static volatile int g_slo[RECT_NSUB], g_shi[RECT_NSUB];
/* Dirty tiles: a sub-band is cut into RECT_SUB x TILE_W tiles hashed every frame (only those inside
   the content range are read; the rest hash as plain background). A tile whose hash matches last
   frame's is already on the LCD, so the rectangle is trimmed to the changed tiles: a still camera only
   sends where the model moved. */
#define TILE_W 16
#define TILE_N (window_width/TILE_W)
#ifdef FULL_SEND   /* no tile hashes when every band goes out whole (2.5 KB of internal RAM at 320 x 480) */
static uint32_t g_thash[1][TILE_N];
#else
static uint32_t g_thash[NBANDS*RECT_NSUB][TILE_N];
#endif
static volatile int g_tlo[RECT_NSUB], g_thi[RECT_NSUB];
static uint32_t g_tile_bg_hash;
IRAM_ATTR static uint32_t tile_hash(const uint16_t *buf,int y0,int y1,int t){
  uint32_t h0=0x811c9dc5u, h1=0x2545f491u;
  for(int y=y0;y<y1;y++){
    const uint32_t *w=(const uint32_t *)(buf+y*window_width+t*TILE_W);
    /* multiply alone only carries a change upwards: two flips of the same high bit cancelled
       (seen on the device); folding the high half back down after each word mixes every bit */
    for(int k=0;k<TILE_W/2;k+=2){
      h0=(h0^w[k])*0x9E3779B1u; h0^=h0>>16;
      h1=(h1^w[k+1])*0x85EBCA77u; h1^=h1>>16;
    }
  }
  return h0^(h1*0xC2B2AE3Du)^(uint32_t)y0;
}
/* x range of non-background pixels of sub-bands [j0, j1) of a band buffer */
IRAM_ATTR static void scan_subs(const uint16_t *buf,int j0,int j1){
  for(int j=j0;j<j1;j++){
    int lo=window_width, hi=-1, y1=(j+1)*RECT_SUB>DRAW_NLINES?DRAW_NLINES:(j+1)*RECT_SUB;
    /* two pixels per 32-bit word (rows start word aligned; pixel 2k is the low half) */
    const uint32_t BG2=0x84108410u;
    for(int y=j*RECT_SUB;y<y1;y++){
      const uint32_t *rw=(const uint32_t *)(buf+y*window_width);
      int xw=0;
      const int lw=(lo+1)>>1;                             /* words holding a pixel left of lo */
      while(xw+4<=lw && ((rw[xw]^BG2)|(rw[xw+1]^BG2)|(rw[xw+2]^BG2)|(rw[xw+3]^BG2))==0) xw+=4;
      while(xw<lw && rw[xw]==BG2) xw++;
      if(xw<lw){ int x=2*xw+((rw[xw]&0xffff)==0x8410); if(x<lo) lo=x; }
      else if(lw==window_width/2) continue;               /* the whole row is background */
      xw=window_width/2-1;
      while(xw>=3 && 2*(xw-3)+1>hi && ((rw[xw]^BG2)|(rw[xw-1]^BG2)|(rw[xw-2]^BG2)|(rw[xw-3]^BG2))==0) xw-=4;
      while(2*xw+1>hi && rw[xw]==BG2) xw--;               /* words holding a pixel right of hi */
      if(xw>=0 && 2*xw+1>hi){ int x=2*xw+1-((rw[xw]>>16)==0x8410); if(x>hi) hi=x; }
    }
    g_slo[j]=lo; g_shi[j]=hi;
    /* changed tiles */
    uint32_t *ph=g_thash[draw_y*RECT_NSUB+j];
    const int u0=lo/TILE_W, u1=hi/TILE_W;
    int clo=TILE_N, chi=-1;
    for(int t=0;t<TILE_N;t++){
      const uint32_t h=(hi<lo||t<u0||t>u1)?g_tile_bg_hash^(uint32_t)(j*RECT_SUB):tile_hash(buf,j*RECT_SUB,y1,t);
      if(h!=ph[t]){ ph[t]=h; if(t<clo) clo=t; chi=t; }
    }
    g_tlo[j]=clo*TILE_W; g_thi[j]=chi<0?-1:chi*TILE_W+TILE_W-1;
  }
}

/* forward copy of n pixels, d <= s (may overlap): 32-bit words when both share 4-byte alignment */
IRAM_ATTR static void copy_fwd16(uint16_t *d,const uint16_t *s,int n){
  if((((uintptr_t)d^(uintptr_t)s)&2)==0){
    if(((uintptr_t)d&2) && n>0){ *d++=*s++; n--; }
    uint32_t *dw=(uint32_t *)d; const uint32_t *sw=(const uint32_t *)s;
    int nw=n>>1;
    for(int i=0;i<nw;i++) dw[i]=sw[i];
    d+=nw*2; s+=nw*2; n&=1;
  }
  for(int i=0;i<n;i++) d[i]=s[i];
}

__attribute__((used, externally_visible))
void *vTask(void* prm){
  fvector3 n;
  int ps = (unsigned long long)(prm);
  printf("ps:%d, begin\n",ps);
#ifndef OMIT_ZBUFFER_CONFLICT
  clientps[ps].drawbuff = new uint16_t[window_width*DRAW_NLINES];
  clientps[ps].zbuff = new uint16_t[window_width*DRAW_NLINES];
#endif

  while(1){
    switch(clientps[ps].vtaskstate){
    case VTASK_WAIT:
      // usleep(0);
      break;

    case VTASK_VERTEX_CALCULATION:
      calc_vertices((ps+1)*POINTNUM/PROCESSNUM,(ps+2)*POINTNUM/PROCESSNUM);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;

    case VTASK_POLY_GENERATE:
      generate_polygons_and_draw(PROCESSNUM,ps+1,g_zbuff,g_drawbuff[lastbuff]);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;

    case VTASK_IK:
#ifndef MMD_NEW
      bl.updateiks_owner(1);
#endif
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;

#ifdef MMD_NEW
    case VTASK_PHYS:
      __sync_synchronize();
      g_phys_fn(g_phys_ctx, 1);   /* second physics worker (its own joint islands) */
      __sync_synchronize();
#endif
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;

    case VTASK_BIN:
      bin_triangles(ps+1,PROCESSNUM);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;
    case VTASK_SCATTER:
      bin_scatter(ps+1,PROCESSNUM);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;
    case VTASK_SCAN:
      scan_subs(g_drawbuff[lastbuff],RECT_NSUB/2,RECT_NSUB);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;
    case VTASK_EARLY: {
      uint16_t *b=g_early_buf;
      while((int32_t)(g_spi_done_seq-g_early_need)<0);   /* this buffer's previous send still in flight */
      fill128(g_zbuff,0xFFFFFFFFu,window_width*DRAW_NLINES*2);
      fill128(b,0x84108410u,window_width*DRAW_NLINES*2);
#if BAND_PAIR
      if(g_rn==2){ fill128(g_pz2,0xFFFFFFFFu,window_width*DRAW_NLINES*2); fill128(g_pc2,0x84108410u,window_width*DRAW_NLINES*2); }
#endif
      __sync_synchronize();
      g_early_cleared=1;
      draw_polygons(PROCESSNUM,ps+1,g_zbuff,b);
      generate_polygons_and_draw(PROCESSNUM,ps+1,g_zbuff,b);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break; }
#ifdef MMD_NEW
    case VTASK_FLOOR:
      for(int q=0;q<g_rn;q++)
        mmd_floor_draw(q?(uint16_t*)g_pc2:g_drawbuff[lastbuff],q?(uint16_t*)g_pz2:g_zbuff,(draw_y+q)*DRAW_NLINES,DRAW_NLINES,1,2);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;
#endif
    case VTASK_POLY_DRAW:
    // case VTASK_DRAW:
#ifdef OMIT_ZBUFFER_CONFLICT
      draw_polygons(PROCESSNUM,ps+1,g_zbuff,g_drawbuff[lastbuff]);
#else
      draw_polygons(PROCESSNUM,ps+1,clientps[ps].zbuff,clientps[ps].drawbuff);
#endif
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;
    }
  }
}

void barrier_sync(void);
#ifdef MMD_NEW
/* runtime hook: physics worker 1 on the other core, worker 0 here, then join */
static void phys_par(void (*fn)(void *, int), void *ctx){
  g_phys_fn = fn; g_phys_ctx = ctx;
  __sync_synchronize();
  for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_PHYS;
  fn(ctx, 0);
  barrier_sync();
  __sync_synchronize();
}
#endif
void ik_begin(void){
  for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_IK;
}
void ik_end(void){
  barrier_sync();
}

void barrier_sync(void){
  while(1){
    int s;
    // usleep(0);
    for(s=0;s<PROCESSNUM-1&&clientps[s].vtaskstate == VTASK_WAIT;s++);
    if(s==PROCESSNUM-1)break;
  }
}

void merge_screen(void){
  #ifndef OMIT_ZBUFFER_CONFLICT
  for(int i=0;i<PROCESSNUM-1;i++){
    for(int j=0;j<window_width*DRAW_NLINES;j++){
      if(g_zbuff[j] > clientps[i].zbuff[j]){
	g_zbuff[j] = clientps[i].zbuff[j];
	g_drawbuff[lastbuff][j] = clientps[i].drawbuff[j];
      }
    }
  }
  #endif
}


#if USE_PSRAM_TEXTURES && defined(MMD_NEW)
static void data_init_psram(void)
{
    /* textures: rc_tex_prepare() (render_core.hpp) makes the PSRAM copies the renderer reads */
    texturelist_p = (const uint16_t **)texturelist;
    materiallist_p = (material_t *)heap_caps_malloc(sizeof(materiallist), MALLOC_CAP_SPIRAM);
    if (materiallist_p) memcpy((void*)materiallist_p, materiallist, sizeof(materiallist));
    else materiallist_p = materiallist;
    printf("textures: LCD-ready copies in PSRAM\n");
#if MEM_MODEL_FLASH
    printf("model data: flash\n");
    return;
#endif

    polyvec_p = (const int (*)[3])heap_caps_malloc(sizeof(polyvec_flash), MALLOC_CAP_SPIRAM);
    if (polyvec_p) memcpy((void*)polyvec_p, polyvec_flash, sizeof(polyvec_flash));
    else polyvec_p = polyvec_flash;

    point_uv_p = (const fvector2_t *)heap_caps_malloc(sizeof(point_uv_flash), MALLOC_CAP_SPIRAM);
    if (point_uv_p) memcpy((void*)point_uv_p, point_uv_flash, sizeof(point_uv_flash));
    else point_uv_p = point_uv_flash;

    bone_index_p = (const uint16_t *)heap_caps_malloc(sizeof(bone_index_flash), MALLOC_CAP_SPIRAM);
    if (bone_index_p) memcpy((void*)bone_index_p, bone_index_flash, sizeof(bone_index_flash));
    else bone_index_p = bone_index_flash;
}
#elif USE_PSRAM_TEXTURES
static void data_init_psram(void)
{
    const size_t texbytes = 65536 * sizeof(uint16_t);
    uint16_t *head = (uint16_t *)heap_caps_malloc(texbytes, MALLOC_CAP_SPIRAM);
    uint16_t *body = (uint16_t *)heap_caps_malloc(texbytes, MALLOC_CAP_SPIRAM);
    if (head && body) {
        memcpy(head, tex_head, texbytes);
        memcpy(body, tex_body, texbytes);
        texturelist[1] = head;
        texturelist[0] = body;
        texturelist_p = (const uint16_t **)heap_caps_malloc(sizeof(texturelist), MALLOC_CAP_SPIRAM);
        if (texturelist_p) memcpy((void*)texturelist_p, texturelist, sizeof(texturelist));
        else texturelist_p = (const uint16_t **)texturelist;
        materiallist_p = (material_t *)heap_caps_malloc(sizeof(materiallist), MALLOC_CAP_SPIRAM);
        if (materiallist_p) memcpy((void*)materiallist_p, materiallist, sizeof(materiallist));
        else materiallist_p = materiallist;
        printf("textures: PSRAM / materiallist: PSRAM\n");
    } else {
        printf("textures: flash\n");
    }

    pointvec_p = (const fvector3_t *)heap_caps_malloc(sizeof(pointvec_flash), MALLOC_CAP_SPIRAM);
    if (pointvec_p) memcpy((void*)pointvec_p, pointvec_flash, sizeof(pointvec_flash));
    else pointvec_p = pointvec_flash;

    polyvec_p = (const int (*)[3])heap_caps_malloc(sizeof(polyvec_flash), MALLOC_CAP_SPIRAM);
    if (polyvec_p) memcpy((void*)polyvec_p, polyvec_flash, sizeof(polyvec_flash));
    else polyvec_p = polyvec_flash;

    point_uv_p = (const fvector2_t *)heap_caps_malloc(sizeof(point_uv_flash), MALLOC_CAP_SPIRAM);
    if (point_uv_p) memcpy((void*)point_uv_p, point_uv_flash, sizeof(point_uv_flash));
    else point_uv_p = point_uv_flash;

    bone_index_p = (const uint16_t *)heap_caps_malloc(sizeof(bone_index_flash), MALLOC_CAP_SPIRAM);
    if (bone_index_p) memcpy((void*)bone_index_p, bone_index_flash, sizeof(bone_index_flash));
    else bone_index_p = bone_index_flash;

    motion_p = (const motion_t *)heap_caps_malloc(sizeof(motion), MALLOC_CAP_SPIRAM);
    mixedbone_p = (const mixedbone_t *)heap_caps_malloc(sizeof(mixedbone), MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    bones_ps = (bone_t *)heap_caps_malloc(sizeof(bones), MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    if (motion_p && mixedbone_p && bones_ps) {
        memcpy((void*)motion_p, motion, sizeof(motion));
        memcpy((void*)mixedbone_p, mixedbone, sizeof(mixedbone));
        memcpy((void*)bones_ps, bones, sizeof(bones));
        printf("motion: PSRAM\n");
    } else {
        motion_p = motion;
        mixedbone_p = mixedbone;
        bones_ps = (bone_t *)bones;
        printf("motion: flash\n");
    }
}
#endif

static float g_fps_display=0.f;
static const uint8_t font3x5[10][5]={
 {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
 {7,4,7,1,7},{7,4,7,5,7},{7,1,1,1,1},{7,5,7,5,7},{7,5,7,1,7}};
static uint16_t g_fps_hist[50];  /* fps*10 */
static int g_fps_pos=0;
static int64_t g_sample_us=0;
static int g_frame_cnt=0;
#define OVL_GRAPH_H 76   /* drawn clipped into every band it crosses (it used to be 96 rows, drawn whole into band 0, and wrote past the buffer) */
/* overlays are drawn into whichever bands they cross: g_ovl_y0 = the band's first screen row, rows
   outside the band are clipped (bands can be lower than the 76-row graph) */
static int g_ovl_y0;
static inline void ovl_px(uint16_t *buff,int w,int x,int y,uint16_t c){
  const int yy=y-g_ovl_y0;
  if((unsigned)yy<(unsigned)DRAW_NLINES) putpixel(buff,yy*w+x,c);
}
static void overlay_graph(uint16_t *buff,int w,int x,int y){
  const int H=OVL_GRAPH_H;
  /* only this band's rows [r0, r1): the border and the bars are vertical runs clipped once, not every
     pixel tested (with 40-line bands the graph spans two bands and cost ~0.4 ms of core 0 a frame) */
  const int r0=g_ovl_y0, r1=g_ovl_y0+DRAW_NLINES;
  if(y+H<=r0||y>=r1) return;
  if(y>=r0&&y<r1) for(int i=0;i<50;i++) putpixel(buff,(y-r0)*w+x+i,0xFFFF);
  if(y+H-1>=r0&&y+H-1<r1) for(int i=0;i<50;i++) putpixel(buff,(y+H-1-r0)*w+x+i,0xFFFF);
  {
    const int ya=y>r0?y:r0, yb=y+H-1<r1-1?y+H-1:r1-1;
    for(int Y=ya;Y<=yb;Y++){ putpixel(buff,(Y-r0)*w+x,0xFFFF); putpixel(buff,(Y-r0)*w+x+49,0xFFFF); }
  }
  for(int i=1;i<49;i++){
    float fv=g_fps_hist[(g_fps_pos+i)%50]/10.0f;
    int h=(int)((fv-20.0f)*(H-3)/28.0f);
    if(h<0) h=0;
    if(h>H-3) h=H-3;
    /* bar: rows y+H-1-h .. y+H-2 */
    int ta=y+H-1-h, tb=y+H-2;
    if(ta<r0) ta=r0;
    if(tb>r1-1) tb=r1-1;
    for(int Y=ta;Y<=tb;Y++) putpixel(buff,(Y-r0)*w+x+i,0x07E0);
  }
  for(int g=0;g<3;g++){
    int gv=30+g*10;
    int gh=(int)((gv-20)*(H-3)/28.0f);   /* same scale as the bars (was 93 / 94 from the 96-row graph) */
    if(gh<0||gh>H-3) continue;
    int yy=y+H-2-gh;
    if(yy>=r0&&yy<r1) for(int i=1;i<49;i++) putpixel(buff,(yy-r0)*w+x+i,0x7BEF);
    int d0=gv/10, d1=gv%10;
    for(int sy=0;sy<5;sy++){
      int r0_=font3x5[d0][sy], r1_=font3x5[d1][sy];
      for(int sx=0;sx<3;sx++){
        if(r0_&(4>>sx)) ovl_px(buff,w,x+2+sx,(yy-6+sy),0x7BEF);
        if(r1_&(4>>sx)) ovl_px(buff,w,x+6+sx,(yy-6+sy),0x7BEF);
      }
    }
  }
}

static void overlay_text(uint16_t *buff,int w,int x,int y,const char *t){
  int sc=1;
  for(const char *p=t;*p;p++){
    if(*p=='.'){
      for(int a=0;a<sc;a++)for(int b=0;b<sc;b++) ovl_px(buff,w,x+b,(y+4+a),0xFFFF);
      x+=2*sc; continue;
    }
    int d=*p-'0'; if(d<0||d>9){ x+=4*sc; continue; }
    for(int sy=0;sy<5;sy++){int row=font3x5[d][sy];
      for(int sx=0;sx<3;sx++) if(row&(4>>sx)) ovl_px(buff,w,x+sx*sc,(y+sy*sc),0xFFFF);
    }
    x+=4*sc;
  }
}

/* "%.1f" without printf: snprintf's float formatting (_dtoa_r) cost ~0.1 ms per frame on core 0 */
static int fmt1(char *t,float v){
  int d=(int)(v*10.f+0.5f); if(d<0) d=0; if(d>9999999) d=9999999;
  char r[12]; int k=0;
  r[k++]='0'+d%10; r[k++]='.'; d/=10;
  do { r[k++]='0'+d%10; d/=10; } while(d);
  for(int i=0;i<k;i++) t[i]=r[k-1-i];
  t[k]=0;
  return k;
}
static void overlay_fps(uint16_t *buff,int w,float fps){
  char t[16]; int n=fmt1(t,fps);
  int x=w/2-10,y=2,sc=1;   /* 小型表示 */
  for(int k=0;k<n;k++){
    if(t[k]=='.'){
      for(int a=0;a<sc;a++)for(int b=0;b<sc;b++) ovl_px(buff,w,x+1*sc+b,(y+5*sc+a),0xFFFF);
      x+=4*sc; continue;
    }
    int d=t[k]-'0'; if(d<0||d>9)continue;
    for(int sy=0;sy<5;sy++){int row=font3x5[d][sy];
      for(int sx=0;sx<3;sx++) if(row&(4>>sx))
        for(int a=0;a<sc;a++)for(int b=0;b<sc;b++) ovl_px(buff,w,x+sx*sc+b,(y+sy*sc+a),0xFFFF);
    }
    x+=4*sc;
  }
}

__attribute__((used, externally_visible))
float g_anim_speed=1.f;
float g_anim_time_s=0.f;
int g_trace_iter=0;
static unsigned motion_hash(const void *p,int n){ const unsigned char *b=(const unsigned char*)p; unsigned h=2166136261u; for(int i=0;i<n;i++){h^=b[i];h*=16777619u;} return h; }
static inline void ws_nop(int n){ while(n--) __asm__ volatile("nop"); }
static void ws2812_send(gpio_num_t pin,uint8_t r,uint8_t g,uint8_t b){
  uint32_t v=((uint32_t)g<<16)|((uint32_t)r<<8)|b;
  portDISABLE_INTERRUPTS();
  for(int i=23;i>=0;i--){
    if(v & (1u<<i)){ gpio_set_level(pin,1); ws_nop(60); gpio_set_level(pin,0); ws_nop(34); }
    else            { gpio_set_level(pin,1); ws_nop(30); gpio_set_level(pin,0); ws_nop(66); }
  }
  gpio_set_level(pin,0);
  portENABLE_INTERRUPTS();
}
static void ws2812_off_rmt(gpio_num_t pin){
  rmt_channel_handle_t ch=NULL;
  rmt_tx_channel_config_t cfg={};
  cfg.gpio_num=pin;
  cfg.clk_src=RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz=10*1000*1000;   /* 0.1us/tick */
  cfg.mem_block_symbols=64;
  cfg.trans_queue_depth=4;
  if(rmt_new_tx_channel(&cfg,&ch)!=ESP_OK){ printf("rmt ch fail\n"); return; }
  rmt_copy_encoder_config_t cc={};
  rmt_encoder_handle_t enc=NULL;
  if(rmt_new_copy_encoder(&cc,&enc)!=ESP_OK){ printf("rmt enc fail\n"); return; }
  rmt_enable(ch);
  rmt_symbol_word_t sym[48];
  /* 黒: GRB全て0 → 全ビットT0H=0.4us(4tick), T0L=0.85us(8tick) */
  for(int i=0;i<24;i++){
    sym[i*2].level0=1; sym[i*2].duration0=4; sym[i*2].level1=0; sym[i*2].duration1=8;
    sym[i*2+1].level0=1; sym[i*2+1].duration0=0; sym[i*2+1].level1=0; sym[i*2+1].duration1=0;
  }
  rmt_transmit_config_t tc={};
  tc.loop_count=0;
  for(int r=0;r<3;r++){
    rmt_transmit(ch,enc,sym,sizeof(rmt_symbol_word_t)*24,&tc);
    rmt_tx_wait_all_done(ch,1000);
    esp_rom_delay_us(100);
  }
  rmt_disable(ch);
  rmt_del_encoder(enc);
  rmt_del_channel(ch);
  printf("ws2812 off done\n");
}
static void ws2812_off(gpio_num_t pin){
  gpio_config_t led={};
  led.pin_bit_mask = 1ULL<<pin;
  led.mode = GPIO_MODE_OUTPUT;
  gpio_config(&led);
  gpio_set_level(pin,0);
  usleep(100);
  for(int i=0;i<3;i++){ ws2812_send(pin,0,0,0); usleep(100); }
}
int main3d(void){
  printf("main3d: start\n");
#if defined(MMD_NEW) && defined(MMD_BLOB)
  mmd_blob_load();
#endif
  pointvec_p = pointvec_flash;
  polyvec_p = polyvec_flash;
  point_uv_p = point_uv_flash;
  bone_index_p = bone_index_flash;
#ifndef MMD_NEW
  motion_p = motion;
  mixedbone_p = mixedbone;
  bones_ps = (bone_t *)bones;
#endif
  materiallist_p = materiallist;
  texturelist_p = (const uint16_t **)texturelist;
#if USE_PSRAM_TEXTURES
  data_init_psram();
#endif
  Matrix4 projection;
  Matrix4 obj;
#ifdef USE_SDL
  SDL_Init(SDL_INIT_VIDEO);

  SDL_Window* sdlWindow;
  SDL_Event	ev;
  SDL_Texture *sdlTexture;
  SDL_Renderer *sdlRenderer;

  SDL_CreateWindowAndRenderer(window_width, window_height, SDL_WINDOW_OPENGL, &sdlWindow, &sdlRenderer);
  sdlTexture = SDL_CreateTexture(sdlRenderer, SDL_PIXELFORMAT_RGB565, SDL_TEXTUREACCESS_TARGET, window_width, DRAW_NLINES);
#endif
#ifndef DISABLE_ANIMATION
#ifdef MMD_NEW
  {
    /* morph working copy of the vertices lives in PSRAM; the renderer reads it through pointvec_p */
    fvector3_t *vbuf=(fvector3_t*)heap_caps_malloc(sizeof(fvector3_t)*MMD_NV, MALLOC_CAP_SPIRAM);
    if(!vbuf) vbuf=(fvector3_t*)malloc(sizeof(fvector3_t)*MMD_NV);
    mmd_glue_init(vbuf);
    pointvec_p = vbuf;
#if PROCESSNUM > 1 && !defined(MMD_SERIAL_BL)   /* MMD_SERIAL_BL: bl on one core (determinism checks) */
    g_rt.par = phys_par;
#endif
    printf("MMD_NEW verts=%d tris=%d bones=%d mixed=%d morphs=%d rigid=%d dyn=%d bonekeys=%d morphkeys=%d camkeys=%d runtime=%dB boneworld=%dB\n",
           MMD_NV,MMD_NF,MMD_NB,MMD_NMIX,MMD_NMORPH,MMD_NRB,MMD_NDYN,MMD_NBKEY,MMD_NMKEY,MMD_NCKEY,(int)sizeof(g_rt),(int)sizeof(boneworld));
  }
#else
  printf("MOTIONHASH %08x size=%d\n",motion_hash((const void*)motion,sizeof(motion)),(int)sizeof(motion));
  bl.init(bones_ps,sizeof(bones)/sizeof(bones[0]),sizeof(mixedbone)/sizeof(mixedbone[0]));
#endif
#endif
  gpio_config_t bootcfg={};
  bootcfg.pin_bit_mask = 1ULL<<0;
  bootcfg.mode = GPIO_MODE_INPUT;
  bootcfg.pull_up_en = GPIO_PULLUP_ENABLE;
  bootcfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
  bootcfg.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&bootcfg);
  /* ws2812_off_rmt((gpio_num_t)38);  ボードLED消灯(RMT) 一旦無効 */
#if MEM_BUF_PSRAM
  for(int b=0;b<LCD_NBUFS;b++) g_drawbuff[b] = (uint16_t*)heap_caps_aligned_alloc(64, window_width*DRAW_NLINES*2, MALLOC_CAP_SPIRAM);
#else
  /* 16-byte aligned for the 128-bit clear */
  for(int b=0;b<LCD_NBUFS;b++) g_drawbuff[b] = (uint16_t*)heap_caps_aligned_alloc(16, window_width*DRAW_NLINES*2, MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
#endif
#ifndef MMD_NEW
  printf("MOTIONHASH_P %08x\n",motion_hash((const void*)motion_p,(int)sizeof(motion)));
#endif
#if MEM_BUF_PSRAM
  g_zbuff = (uint16_t*)heap_caps_aligned_alloc(64, window_width*DRAW_NLINES*2, MALLOC_CAP_SPIRAM);
#else
  g_zbuff = (uint16_t*)heap_caps_aligned_alloc(16, window_width*DRAW_NLINES*2, MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
#endif
  printf("MEM %d+%d x %d-line band buffers; drawbuff %p %p last %p zbuff %p  sizeof(texturetriangle)=%d\n",LCD_NBUF,LCD_NSCR,DRAW_NLINES,(void*)g_drawbuff[0],(void*)g_drawbuff[1],(void*)g_drawbuff[LCD_NBUFS-1],(void*)g_zbuff,(int)sizeof(texturetriangle));
  poly_transed=(fvector4*)heap_caps_malloc(sizeof(fvector4)*POINTNUM, MALLOC_CAP_SPIRAM);
  printf("poly_transed: %p\n",(void*)poly_transed);
  g_stage = NULL;   /* no staging buffer: windows are packed in the draw buffer itself */
  for(int z=0;z<NBANDS;z++) for(int j=0;j<RECT_NSUB;j++){ g_sxmin[z][j]=0; g_sxmax[z][j]=window_width-1; }
#ifdef BBOX_DEBUG
  for(int z=0;z<NBANDS;z++) for(int j=0;j<RECT_NSUB;j++){ g_dbgl[z][j]=-1; g_dbgr[z][j]=-1; }
#endif
  { /* hash of a plain-background tile (rows 0..RECT_SUB of a background-filled buffer), without the y term */
    uint16_t *b=g_drawbuff[0];
    for(int i=0;i<window_width*RECT_SUB;i++) b[i]=0x8410;
    g_tile_bg_hash=tile_hash(b,0,RECT_SUB,0)^0u; }
  printf("heap after setup: free %d largest %d\n",(int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),(int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));

  // t = new texturetriangle[MAXPROC_POLYNUM];
#ifndef MEM_TRI_RESERVE
#define MEM_TRI_RESERVE (24*1024)   /* internal RAM kept free for the drivers (16 KB: only 0.01-0.03 ms more) */
#endif
#ifndef TRI_BOTH_ENDS
#define TRI_BOTH_ENDS 1   /* internal groups at both ends of the pool (0: from the bottom only) */
#endif
  for(int n=0;n<MAXPROC_POLYNUM/TRI_MULTI;n++){
#if TRI_BOTH_ENDS
    /* internal groups from both ends: worker 0 takes free slots from the bottom, worker 1 from the top */
    const int i = (n & 1) ? MAXPROC_POLYNUM/TRI_MULTI - 1 - n/2 : n/2;
#else
    const int i = n;
#endif
    tri[i] = NULL;
#if MEM_TRI_INTERNAL
    if(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) > MEM_TRI_RESERVE)
      tri[i] = (texturetriangle*)heap_caps_malloc(sizeof(texturetriangle)*TRI_MULTI, MALLOC_CAP_INTERNAL);
#endif
    if(!tri[i]) tri[i] = (texturetriangle*)heap_caps_malloc(sizeof(texturetriangle)*TRI_MULTI, MALLOC_CAP_SPIRAM);
    for(int j=0;j<TRI_MULTI;j++){
      tri[i][j].isexisting = 0;
    }
  }

#if MEM_TRI_INTERNAL
  { int n=0; for(int i=0;i<MAXPROC_POLYNUM/TRI_MULTI;i++) n+=esp_ptr_internal(tri[i]); printf("MEM tri pool: %d/%d groups internal\n",n,MAXPROC_POLYNUM/TRI_MULTI); }
#endif
  printf("heap final: free %d largest %d\n",(int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),(int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  printf("main3d: init done\n");
  //透視投影行列
  projection=loadPerspective(0.25f,float(window_height)/window_width,ZNEAR,30.f,0,0)*projection;

  fvector3 viewdir;
  float dist = 3.f;
  fvector2 np = fvector2(150.f,0);
  // float fps = 0.f;

  fvector3 n;

  float disttarget = 24.f;
  fvector3 transtarget = fvector3(0,-12,-1.2);
  fvector3 trans = fvector3(0,-12,-1.2);

  veye = fvector3(0,0,-15.5f);
  int64_t fps_last = esp_timer_get_time();
  int fps_frames = 0;
  int64_t p_bl=0,p_vert=0,p_draw=0,p_gen=0,p_spi=0,p_total=0,p_dmawait=0;
  int64_t ch[4]={0},chs[4]={0};
  int p_frames=0;
  rc_faces_init();
  /* buffered console: printf no longer blocks the frame for the whole line at 115200 baud */
  uart_driver_install((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM, 256, 8192, 0, NULL, 0);
  uart_vfs_dev_use_driver(CONFIG_ESP_CONSOLE_UART_NUM);
#if PCPROF
  pcprof_init(&clientps[0].vtaskstate);
#endif
  bool bl_ready=false;
  int64_t prev_dmawait=0;   /* last frame's DMA wait: BL_AHEAD_PREV_US */
  int64_t last_bl_us=0;
  g_floor_in_update=false;
  while(1){
    int64_t f0=esp_timer_get_time();
#ifdef SLOWDBG   /* SLOWDBG=<us>: phase breakdown of every frame slower than that */
    const int64_t s_bl=p_bl,s_vert=p_vert,s_draw=p_draw,s_gen=p_gen,s_spi=p_spi,s_dw=p_dmawait,s_dma=g_dma_bytes;
    int64_t s_half=0;
#endif
#if PCPROF
    pcprof_frame_start();
#endif
    /* bl (motion, IK, physics, skin) of a frame. When the LCD transfer is the bottleneck (the
       frame already waited for DMA), the next frame's bl runs early, before this frame's last band:
       the queue then still holds two bands, so the transfer does not run dry while the next frame
       starts (full-screen shots went past 33 ms on that gap). CPU-bound frames keep the plain
       order, where core 1 starts the last band early instead. */
    auto do_bl = [&](){
      const int64_t b0=esp_timer_get_time();
    PC_PHASE(1);   /* bl: motion, IK, physics, skin */
    { static int prev=1; int now=gpio_get_level((gpio_num_t)0);
      if(prev==1&&now==0){
        if(g_anim_speed==1.f) g_anim_speed=0.5f;
        else if(g_anim_speed==0.5f) g_anim_speed=0.2f;
        else g_anim_speed=1.f;
        printf("SPEED %.1f\n",g_anim_speed);
      }
      prev=now; }
#ifdef VISUALDEBUG
    vdb_begin();
    vdb_frame();
#endif

#ifdef USE_SDL
    /* usleep(20000); */
    if(SDL_PollEvent(&ev)){
      if(ev.type == SDL_QUIT)	{
	break;
      }
    }
#endif
    // disttarget -= 0.05f;
    if(0){
      getchar();
      if(disttarget == 30.f){
	transtarget = fvector3(0,-17,-1.2);
	disttarget = 10.f;
      }else{
	transtarget = fvector3(0,-11,-1.2);
	disttarget = 30.f;
      }
    }

    //視点計算
    dist = dist*0.7+disttarget*0.3;// + 1.4f*cosf(np.x/150.f*3.14159265358979324f);
    trans = trans*0.7+transtarget*0.3;

    veye = -fvector3(cosf(np.x/300.f*3.14159265f)*cosf(np.y/300.f*3.14159265f),sinf(np.y/300.f*3.14159265f),sinf(np.x/300.f*3.14159265f)*cosf(np.y/300.f*3.14159265f));
    //透視投影行列とカメラ行列の合成
    m=projection*lookat(fvector3(0,0,100),veye*dist)*obj*translation(trans);
#ifndef DISABLE_ANIMATION
#ifdef MMD_NEW
#ifndef MMD_FIXED_DT
#define MMD_FIXED_DT 0.f   /* > 0: fixed animation step in s (deterministic physics, e.g. for PHYS_HASH) */
#endif
    g_anim_time_s = mmd_frame_update(m,MMD_FIXED_DT);
#else
    bl.calcall(m);
#endif
      const int64_t b1=esp_timer_get_time(); p_bl+=b1-b0; last_bl_us=b1-b0;
#endif
    };
    if(!bl_ready) do_bl();
    bl_ready=false;
    mmd_floor_prepare(m);   /* this frame's camera (an early bl may already have moved m on) */
    int64_t frame_dmawait=0;
    bool bl_ahead=false;
    int64_t f1=esp_timer_get_time();

    //頂点データを変換
    PC_PHASE(2);   /* vert */
    for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_VERTEX_CALCULATION;
#ifndef VERT_PRELOAD
#define VERT_PRELOAD 2   /* 1: the source vertices (old), 2: the output array, not waited for (vertex stage 1.63 -> 1.58 ms) */
#endif
#if VERT_PRELOAD == 1
    Cache_Start_DCache_Preload((uint32_t)pointvec_p, 64*1024, 0);
    Cache_End_DCache_Preload(0);
#elif VERT_PRELOAD >= 2   /* the transformed-vertex array the vertex stage is about to write (a write miss fills the line first) */
    Cache_Start_DCache_Preload((uint32_t)poly_transed, (uint32_t)((g_nuniq ? g_nuniq : POINTNUM) * sizeof(fvector4) + 63) & ~63u, 0);
#if VERT_PRELOAD == 3
    while(!Cache_DCache_Preload_Done());
#endif
    Cache_End_DCache_Preload(0);
#endif
    calc_vertices(0,POINTNUM/PROCESSNUM);
    barrier_sync();
    for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_BIN;
    bin_triangles(0,PROCESSNUM);
    barrier_sync();
    bin_offsets(PROCESSNUM);
    for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_SCATTER;
    bin_scatter(0,PROCESSNUM);
    barrier_sync();
    int64_t f2=esp_timer_get_time(); p_vert+=f2-f1;

    /* no per-frame reset of the triangle pool: every triangle ends by the last band (ymax is clamped to
       the screen), which the PC build checks; drawidx is gone with the per-band bins */

    /* BAND_PAIR: a step draws two bands when the buffers it needs have finished their sends: its first
       buffer, the next one (second band) and the one after (second band's z, the next step's buffer
       afterwards). Sends go out in ring order, so the farthest of them being done says all are; a slot
       whose band of this step is not queued yet (pending) has no valid send count. */
    auto pair_ok = [&](int b, int slot, int pending) -> bool {
#if BAND_PAIR
      if(b+1>=window_height/DRAW_NLINES || (bl_ahead && b+1==BL_AHEAD_BAND)) return false;
      if(2>=LCD_NBUF-pending) return false;   /* the pair's buffers would include one of this step's */
      int far=PAIR_FREE-1; if(far>LCD_NBUF-1-pending) far=LCD_NBUF-1-pending;
      return (int32_t)(g_spi_done_seq-g_buf_need[(slot+far)%LCD_NBUF])>=0;
#else
      (void)b; (void)slot; (void)pending; return false;
#endif
    };
    int st_rn=1, next_rn=1;   /* bands in this step / in the step core 1 was started on */
    bool kicked=false;        /* core 1 already started this step (kick_early) */
    //ラインごとに描画しLCDに転送
    for(draw_y=0;draw_y<window_height/DRAW_NLINES;draw_y++){
#ifdef SLOWDBG
      if(draw_y==BL_AHEAD_BAND) s_half=esp_timer_get_time()-f0;
#endif
      if(bl_ahead && draw_y==BL_AHEAD_BAND){ do_bl(); bl_ready=true; }   /* next frame's bl, see do_bl */
      int64_t c0=esp_timer_get_time();
      { int64_t w0=esp_timer_get_time(); PC_PHASE(8);
        if(!band_unsent(draw_y)) spi_keep_inflight(LCD_NBUF-1);   /* a slot free for this band's send */
        /* and this buffer's own last send done: counting queued sends is not enough, a band with
           nothing changed sends nothing, so the send in flight may be this buffer's */
        while((int32_t)(g_spi_done_seq-g_buf_need[lastbuff])<0);
        p_dmawait+=esp_timer_get_time()-w0; frame_dmawait+=esp_timer_get_time()-w0; }
      PC_PHASE(3);   /* clear + draw */
      const bool early = kicked;   /* core 1 already started this step */
      kicked=false;
      st_rn = early ? next_rn : (pair_ok(draw_y,lastbuff,0)?2:1);
      if(!early){
        g_rband=draw_y;
        initialize_g_draw_buffer();
        rc_step_begin(draw_y,st_rn);
#if BAND_PAIR
        if(st_rn==2){
          g_pc2=g_drawbuff[(lastbuff+1)%LCD_NBUF]; g_pz2=g_drawbuff[(lastbuff+2)%LCD_NBUF];
          fill128(g_pz2,0xFFFFFFFFu,window_width*DRAW_NLINES*2); fill128(g_pc2,0x84108410u,window_width*DRAW_NLINES*2);
        }
#endif
        for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_POLY_DRAW;
        //描画ステージ
        draw_polygons(PROCESSNUM,0,g_zbuff,g_drawbuff[lastbuff]);
        barrier_sync();
      }else{
        while(!g_early_cleared);
        __sync_synchronize();
        draw_polygons(PROCESSNUM,0,g_zbuff,g_drawbuff[lastbuff]);
      }
      int64_t c1=esp_timer_get_time(); p_draw+=c1-c0;

      PC_PHASE(4);   /* gen */
      if(!early) for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_POLY_GENERATE;
      generate_polygons_and_draw(PROCESSNUM,0,g_zbuff,g_drawbuff[lastbuff]);
      barrier_sync();
      int64_t c2=esp_timer_get_time(); p_gen+=c2-c1;

      PC_PHASE(5);   /* merge + floor + overlay */
      merge_screen();
#ifdef MMD_NEW
      { int64_t q0=mmd_now_us();
#if PROCESSNUM > 1
        for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_FLOOR;
        for(int q=0;q<st_rn;q++)
          mmd_floor_draw(q?(uint16_t*)g_pc2:g_drawbuff[lastbuff],q?(uint16_t*)g_pz2:g_zbuff,(draw_y+q)*DRAW_NLINES,DRAW_NLINES,0,2);
        barrier_sync();
#else
        for(int q=0;q<st_rn;q++)
          mmd_floor_draw(q?(uint16_t*)g_pc2:g_drawbuff[lastbuff],q?(uint16_t*)g_pz2:g_zbuff,(draw_y+q)*DRAW_NLINES,DRAW_NLINES);
#endif
        g_prof_floor+=mmd_now_us()-q0; }
#endif
      /* start the next band on core 1 (with one scratch buffer, not into the scratch this band is in) */
      /* nb0: the next step's first band, nslot its buffer, pending: bands of this step not queued yet */
      auto kick_early = [&](int nb0, int nslot, int pending){
        if(nb0==BL_AHEAD_BAND && (frame_dmawait>BL_AHEAD_US || prev_dmawait>BL_AHEAD_PREV_US)) bl_ahead=true;   /* transfer-bound with room for a bl: see do_bl */
        if(PROCESSNUM>1 && nb0<window_height/DRAW_NLINES && !(bl_ahead && nb0==BL_AHEAD_BAND)
           && !(LCD_NSCR==1 && band_unsent(nb0-1) && band_unsent(nb0))){
          next_rn=pair_ok(nb0,nslot,pending)?2:1;
          g_rband=nb0;
          rc_step_begin(nb0,next_rn);
#if BAND_PAIR
          g_pc2=g_drawbuff[(nslot+1)%LCD_NBUF]; g_pz2=g_drawbuff[(nslot+2)%LCD_NBUF];
#endif
          g_early_cleared=0;
          g_early_buf=g_drawbuff[nslot];
          g_early_need=g_buf_need[nslot];
          __sync_synchronize();
          kicked=true;
          for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_EARLY;
        }
      };
#if defined(FULL_SEND) && !defined(USE_SDL)
      kick_early(draw_y+st_rn, st_rn==2?(lastbuff+2)%LCD_NBUF:next_buf(draw_y), st_rn);
                      /* no scan: core 1 starts the next band now, beside the overlay and the send (the
                         overlay draws into this band's buffer only; the floor is done with the z buffer) */
#endif
      const int b0=draw_y;
      for(int q=0;q<st_rn;q++){   /* overlay and send, band by band (draw_y, lastbuff: that band's) */
      draw_y=b0+q;
      if(draw_y*DRAW_NLINES<OVL_GRAPH_H+2){   /* the overlay rows (fps, time, graph) */
        g_ovl_y0=draw_y*DRAW_NLINES;
        overlay_fps(g_drawbuff[lastbuff],window_width,g_fps_display);
        { char tb[16]; int n=fmt1(tb,g_anim_time_s); tb[n]='s'; tb[n+1]=0;
          overlay_text(g_drawbuff[lastbuff],window_width,window_width/2-10,9,tb); }
        overlay_graph(g_drawbuff[lastbuff],window_width,window_width-52,1);
      }
#ifdef USE_SDL
      SDL_UpdateTexture(sdlTexture, NULL, (uint8_t*)g_drawbuff[lastbuff], window_width*2);
      {
	SDL_Rect dstrect;
	dstrect.x = 0;
	dstrect.y = draw_y*DRAW_NLINES;
	dstrect.w = window_width;
	dstrect.h = DRAW_NLINES;
	SDL_RenderCopy(sdlRenderer, sdlTexture, NULL, &dstrect);
      }
#else
      {
        int64_t s0=esp_timer_get_time();
        PC_PHASE(6);   /* spi */
        {
          uint16_t *buf=g_drawbuff[lastbuff];
          /* The band goes out as RECT_SUB-row sub-rectangles, each the x range of its non-background
             pixels (scanned by both cores) grown to cover last frame's range so those pixels get cleared.
             Neighbours whose union costs little more than they do apart are merged (5 commands each). */
          const int W=window_width, N=DRAW_NLINES;
#ifndef FULL_SEND
          for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_SCAN;
          scan_subs(buf,0,PROCESSNUM>1?RECT_NSUB/2:RECT_NSUB);
          barrier_sync();
#endif
#ifndef FULL_SEND
          if(q==st_rn-1) kick_early(draw_y+1, next_buf(draw_y), 1);   /* after the scan, which needs core 1 */
#endif
          lcd_rect_t rc[RECT_NSUB]; int nr=0;
#ifdef FULL_SEND
          /* fast bus (8-bit parallel): every band goes out whole as one rectangle, without the background
             scan, tile hashes and packing (~4 ms of CPU a frame). FULL_SEND_ROWS < DRAW_NLINES sends only
             that many rows of each band, which times a bus DRAW_NLINES/FULL_SEND_ROWS times the SPI clock
             (the picture is then wrong): 15 of 30 at 80 MHz = 160 Mbit/s, an 8-bit bus at WR 20 MHz. */
#ifndef FULL_SEND_ROWS
#define FULL_SEND_ROWS DRAW_NLINES
#endif
          rc[0].x0=0; rc[0].x1=W-1; rc[0].y=0; rc[0].rows=FULL_SEND_ROWS; nr=1;
#else
          for(int j=0;j<RECT_NSUB;j++){
            int lo=g_slo[j], hi=g_shi[j], ry=j*RECT_SUB, rr=(j+1)*RECT_SUB>N?N-ry:RECT_SUB;
            int x0=lo, x1=hi;
            if(g_sxmax[draw_y][j]>=g_sxmin[draw_y][j]){
              if(g_sxmin[draw_y][j]<x0) x0=g_sxmin[draw_y][j];
              if(g_sxmax[draw_y][j]>x1) x1=g_sxmax[draw_y][j];
            }
            g_sxmin[draw_y][j]=lo; g_sxmax[draw_y][j]=hi;
            if(g_tlo[j]>x0) x0=g_tlo[j];   /* only the changed tiles of that range */
            if(g_thi[j]<x1) x1=g_thi[j];
            bool erase_only=false;
            if(x1<x0){                     /* nothing changed: the LCD already shows it ... */
#ifdef BBOX_DEBUG
              /* ... except last frame's debug frame, drawn after the tile hashes: without a rectangle
                 here it stayed on the LCD (the short red columns). Send just its span to clear it. */
              int &dl=g_dbgl[draw_y][j], &dr=g_dbgr[draw_y][j];
              if(dl>=0){ x0=dl; x1=dr; dl=dr=-1; erase_only=true; }
              else
#endif
              continue;
            }
            if(!erase_only){
            x0--; x1++;   /* the debug frame sits one pixel outside the range */
            if(x0<0) x0=0;
            if(x1>W-1) x1=W-1;
#ifdef BBOX_DEBUG
            { /* debug frame: left/right edges of what is sent. It is drawn after the tile hashes, so
                 last frame's edges are sent again (from the frame-free buffer) to erase them. */
              int &dl=g_dbgl[draw_y][j], &dr=g_dbgr[draw_y][j];
              for(int y=ry;y<ry+rr;y++){ putpixel(buf,y*W+x0,0xF800); putpixel(buf,y*W+x1,0xF800); }
              const int ol=dl, orr=dr;
              dl=x0; dr=x1;
              if(ol>=0){ if(ol<x0) x0=ol; if(orr>x1) x1=orr; }
            }
#endif
            }
            if(nr>0){
              lcd_rect_t &p=rc[nr-1];
              if(p.y+p.rows==ry){
                int mx0=p.x0<x0?p.x0:x0, mx1=p.x1>x1?p.x1:x1;
                int sep=(p.x1-p.x0+1)*p.rows+(x1-x0+1)*rr, mer=(mx1-mx0+1)*(p.rows+rr);
                if(mer-sep<=RECT_MERGE_PX){ p.x0=mx0; p.x1=mx1; p.rows+=rr; continue; }
              }
            }
            rc[nr].x0=x0; rc[nr].x1=x1; rc[nr].y=ry; rc[nr].rows=rr; nr++;
          }
#endif
#ifdef LCD_ROWS_SENT
          if(draw_y*N>=LCD_ROWS_SENT) nr=0;   /* below the LCD: drawn and scanned, not sent */
#endif
          if(nr>0){
            /* pack the rectangles back to back from the start of the buffer, in place: a row's
               destination is never past its source, so a forward pass is safe (plain copy: the ROM
               memmove crawls on overlapping ranges). The DMA then reads the draw buffer itself. */
            uint16_t *d=buf;
            for(int i=0;i<nr;i++){
              int w=rc[i].x1-rc[i].x0+1;
              if(w==W){   /* full width: its rows already lie back to back, send them where they are */
                rc[i].px=buf+(size_t)rc[i].y*W;
                d=rc[i].px+(size_t)rc[i].rows*W;   /* later rectangles pack after it (sources lie further on) */
              }else{
                rc[i].px=d;
                for(int k=0;k<rc[i].rows;k++){
                  const uint16_t *sp=buf+(size_t)(rc[i].y+k)*W+rc[i].x0;
                  if(d!=sp) copy_fwd16(d,sp,w);
                  d+=w;
                }
              }
              rc[i].y+=draw_y*N;
              g_dma_bytes+=(int64_t)w*rc[i].rows*2;
            }
            send_rects(rc,nr,buf);
            g_buf_need[lastbuff]=spi_queued_seq();
          }
          /* nothing sent: this buffer is in no transfer (its last one was waited for before drawing), so
             it keeps that need. Setting the newest queued send here made the buffer's next use wait for
             every send queued so far (TALL480: the unsent bottom bands stalled until the top half was out). */
        }
        int64_t s1=esp_timer_get_time(); p_spi+=s1-s0;
      }
#endif
      { const int nb=next_buf(draw_y);
        if(!band_unsent(draw_y)) g_ring=(lastbuff+1)%LCD_NBUF;
        lastbuff=nb; }
      }   /* band of the step */
#if BAND_PAIR
      if(st_rn==2) g_pairs++;
#endif
    }
    int64_t f3=esp_timer_get_time(); p_total+=f3-f0; p_frames++;
    /* the wait this frame would have had without its early bl (that bl fills the wait): counting only the
       wait left switched the early bl off every other frame, and the frame switching back ran two bls */
    prev_dmawait=frame_dmawait+(bl_ready?last_bl_us:0);
#ifdef SLOWDBG
    if(f3-f0>SLOWDBG) con_printf("SLOW %lld bl %lld vert %lld draw %lld gen %lld spi %lld dw %lld wire %lld half %lld ahead %d\n",
      (f3-f0)/100,(p_bl-s_bl)/100,(p_vert-s_vert)/100,(p_draw-s_draw)/100,(p_gen-s_gen)/100,(p_spi-s_spi)/100,(p_dmawait-s_dw)/100,
      (int64_t)((g_dma_bytes-s_dma)*8*10000LL/(int64_t)WIRE_HZ),s_half/100,(int)bl_ready);
#endif
    PC_PHASE(7);   /* frame tail: stats, printf */
#if PCPROF
    pcprof_poll();
#endif
    g_frame_cnt++;
    {
      if(g_sample_us){
        float f=1.0f*1000000.0f/(f3-g_sample_us);
        int v=(int)(f*10.0f); if(v<0)v=0; if(v>600)v=600;
        g_fps_hist[g_fps_pos]=(uint16_t)v; g_fps_pos=(g_fps_pos+1)%50;
      }
      g_sample_us=f3;
    }
    if(p_frames>=60){
      con_printf("PROF bl=%.2f vert=%.2f draw=%.2f gen=%.2f spi=%.2f total=%.2f fps=%.1f dma=%.2f\n",
        p_bl/1000.0/p_frames,p_vert/1000.0/p_frames,p_draw/1000.0/p_frames,
        p_gen/1000.0/p_frames,p_spi/1000.0/p_frames,p_total/1000.0/p_frames,
        p_frames*1000000.0/p_total, g_dma_bytes*8.0/(WIRE_HZ/1000.0)/p_frames);
      con_printf("PROF2 dmawait=%.2f pairs=%.2f\n", p_dmawait/1000.0/p_frames, (double)g_pairs/p_frames);
      g_dma_bytes=0; p_dmawait=0; g_pairs=0;
#ifdef MMD_NEW
      mmd_prof_print(p_frames);
#endif
      con_printf("CHUNK %.2f %.2f %.2f %.2f | SPI %.2f %.2f %.2f %.2f\n",
        ch[0]/1000.0/p_frames,ch[1]/1000.0/p_frames,ch[2]/1000.0/p_frames,ch[3]/1000.0/p_frames,
        chs[0]/1000.0/p_frames,chs[1]/1000.0/p_frames,chs[2]/1000.0/p_frames,chs[3]/1000.0/p_frames);
      for(int z=0;z<4;z++){ch[z]=0;chs[z]=0;}
      p_bl=p_vert=p_draw=p_gen=p_spi=p_total=0; p_frames=0;
    }
#ifdef USE_SDL
    SDL_RenderPresent(sdlRenderer);
#endif
#ifdef VISUALDEBUG
    vdb_end();
#endif
    fps_frames++;
    int64_t now_us = esp_timer_get_time();
    { /* slowest frame of the second and frames slower than 30 fps (the 1 s average hides hitches) */
      static int64_t prev_end=0; static int worst=0, slow=0;
      static uint16_t ftl[128]; static int nft=0; static float ft_t0=0.f;
#if SPI_STATS
      static uint16_t fsl[128][5]; static uint32_t ss0[5];   /* per frame: busy, gap, starve (10 us), transactions, wire (10 us) */
#endif
      if(prev_end){ int ft=(int)(now_us-prev_end); if(ft>worst) worst=ft; if(ft>33333) slow++;
        if(nft==0) ft_t0=g_anim_time_s;
        if(nft<128) ftl[nft++]=(uint16_t)(ft>655350?65535:ft/10);
#if SPI_STATS
        { const uint32_t c[5]={g_ss_busy,g_ss_gap,g_ss_starve,g_ss_n,g_ss_bits};
          if(nft<=128){ uint16_t *o=fsl[nft-1];
            o[0]=(c[0]-ss0[0])/2400; o[1]=(c[1]-ss0[1])/2400; o[2]=(c[2]-ss0[2])/2400; o[3]=c[3]-ss0[3]; o[4]=(c[4]-ss0[4])/400; }
        }
#endif
      }
#if SPI_STATS
      ss0[0]=g_ss_busy; ss0[1]=g_ss_gap; ss0[2]=g_ss_starve; ss0[3]=g_ss_n; ss0[4]=g_ss_bits;
#endif
      prev_end=now_us;
      if (now_us - fps_last >= 1000000) {
        g_fps_display = fps_frames * 1000000.0f / (now_us - fps_last);
        /* FPS line + every frame time of the second (10 us units) with the animation time span.
           Formatted by hand and handed to the UART driver in one call: printf took ~6 ms here, so one
           frame a second ran slow */
        { static char line[256+128*(SPI_STATS?32:7)]; int p=0;
          auto put_s=[&](const char *t){ while(*t) line[p++]=*t++; };
          auto put_u=[&](unsigned v){ char d[11]; int k=0; do{ d[k++]='0'+v%10; v/=10; }while(v); while(k) line[p++]=d[--k]; };
          auto put_f2=[&](float v){ if(v<0){ line[p++]='-'; v=-v; } unsigned c=(unsigned)(v*100.f+0.5f); put_u(c/100); line[p++]='.'; line[p++]='0'+c/10%10; line[p++]='0'+c%10; };
          put_s("FPS: "); put_f2(g_fps_display); put_s(" worst="); put_f2(worst/1000.f); put_s("ms slow="); put_u(slow);
          put_s(" t="); put_f2(g_anim_time_s); line[p++]='\n';
          put_s("FT "); put_f2(ft_t0); line[p++]=' '; put_f2(g_anim_time_s);
          for(int q=0;q<nft;q++){ line[p++]=' '; put_u(ftl[q]); }
          line[p++]='\n';
#if SPI_STATS
          uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM,line,p); p=0;
          put_s("FS");
          for(int q=0;q<nft;q++) for(int k=0;k<5;k++){ line[p++]=k?',':' '; put_u(fsl[q][k]); }
          line[p++]='\n';
#endif
          /* one copy into the UART driver's ring buffer: through stdout the console VFS hands the
             driver one character at a time (~5 ms for this line) */
          uart_write_bytes((uart_port_t)CONFIG_ESP_CONSOLE_UART_NUM,line,p);
          nft=0; }
        worst=0; slow=0;
        fps_frames = 0;
        fps_last = now_us;
      }
    }
  }
#ifdef USE_SDL
  SDL_Quit();
#endif
  return 0;
}
