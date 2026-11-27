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
#define MEM_TRI_INTERNAL 0   /* 1: the triangle pool in internal RAM (as much as fits) */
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
};

struct{
  volatile enum vtaskstate vtaskstate;
#ifndef OMIT_ZBUFFER_CONFLICT
  uint16_t *drawbuff;
  unsigned short *zbuff;
#endif
} clientps[PROCESSNUM-1];

uint16_t *g_drawbuff[2];
#if PCPROF
#include "pcprof.h"
#define PC_PHASE(x) (g_pc_phase = (x))
#else
#define PC_PHASE(x) ((void)0)
#endif
uint16_t *g_stage=NULL;
static uint16_t g_ovl[64*16];
static int g_pxmin[8], g_pxmax[8], g_pymin[8], g_pymax[8];
static int64_t g_dma_bytes;   /* pixels sent to the LCD, bytes (PROF prints the 40 MHz wire time) */
uint16_t *g_zbuff;

fvector4 *poly_transed;
Matrix4 m;

#define ZNEAR 0.1f
#ifdef MMD_NEW
static int64_t mmd_now_us(){ return esp_timer_get_time(); }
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

#ifndef MMD_NEW
bonelist bl;
#endif

#include "render_core.hpp"   /* calc_vertices, generate_polygons_and_draw, draw_polygons (shared with the PC build) */

void initialize_g_draw_buffer(void){
  for(int i=0;i<window_width*DRAW_NLINES/2;i++){
    ((uint32_t*)g_zbuff)[i]=0xFFFFFFFF;
    ((uint32_t*)g_drawbuff[lastbuff])[i]=0x84108410;/*RGB*/
  }
}

void initialize_draw_buffer(int ps){
#ifndef OMIT_ZBUFFER_CONFLICT
  for(int i=0;i<window_width*DRAW_NLINES;i++){
    clientps[ps].zbuff[i]=65535;
    clientps[ps].drawbuff[i]=0x8410;/*RGB*/
  }
#endif
}



/* x range of non-background pixels in rows [y0, y1) of a band buffer */
static volatile int g_scan_lo, g_scan_hi;
IRAM_ATTR static void scan_rows(const uint16_t *buf,int y0,int y1,int *plo,int *phi){
  int lo=window_width, hi=-1;
  for(int y=y0;y<y1;y++){
    const uint16_t *row=buf+y*window_width;
    for(int x=0;x<lo;x++){ if(row[x]!=0x8410){ lo=x; break; } }
    for(int x=window_width-1;x>hi;x--){ if(row[x]!=0x8410){ hi=x; break; } }
  }
  *plo=lo; *phi=hi;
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
      scan_rows(g_drawbuff[lastbuff],DRAW_NLINES/2,DRAW_NLINES,(int*)&g_scan_lo,(int*)&g_scan_hi);
      clientps[ps].vtaskstate = VTASK_WAIT;
      break;
#ifdef MMD_NEW
    case VTASK_FLOOR:
      mmd_floor_draw(g_drawbuff[lastbuff],g_zbuff,draw_y*DRAW_NLINES,DRAW_NLINES,1,2);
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
    const size_t texbytes = 65536 * sizeof(uint16_t);
    int ntex = 0;
    for (int i = 0; i < MMD_NTEX && !MEM_TEX_FLASH; i++) {
        uint16_t *t = (uint16_t *)heap_caps_malloc(texbytes, MALLOC_CAP_SPIRAM);
        if (t) { memcpy(t, texturelist[i], texbytes); texturelist[i] = t; ntex++; }
    }
    texturelist_p = (const uint16_t **)texturelist;
    materiallist_p = (material_t *)heap_caps_malloc(sizeof(materiallist), MALLOC_CAP_SPIRAM);
    if (materiallist_p) memcpy((void*)materiallist_p, materiallist, sizeof(materiallist));
    else materiallist_p = materiallist;
    printf("textures: %d/%d in PSRAM\n", ntex, MMD_NTEX);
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
#define OVL_GRAPH_H 76   /* must fit in band 0 (DRAW_NLINES rows); it used to be 96 and wrote past the buffer */
static void overlay_graph(uint16_t *buff,int w,int x,int y){
  const int H=OVL_GRAPH_H;
  for(int i=0;i<50;i++){
    putpixel(buff,(y)*w+x+i,0xFFFF);
    putpixel(buff,(y+H-1)*w+x+i,0xFFFF);
  }
  for(int j=0;j<H;j++){
    putpixel(buff,(y+j)*w+x,0xFFFF);
    putpixel(buff,(y+j)*w+x+49,0xFFFF);
  }
  for(int i=1;i<49;i++){
    float fv=g_fps_hist[(g_fps_pos+i)%50]/10.0f;
    int h=(int)((fv-20.0f)*(H-3)/28.0f);
    if(h<0) h=0;
    if(h>H-3) h=H-3;
    for(int j=0;j<h;j++) putpixel(buff,(y+H-2-j)*w+x+i,0x07E0);
  }
  for(int g=0;g<3;g++){
    int gv=30+g*10;
    int gh=(int)((gv-20)*93.0f/28.0f);
    if(gh<0||gh>93) continue;
    int yy=y+94-gh;
    for(int i=1;i<49;i++) putpixel(buff,yy*w+x+i,0x7BEF);
    int d0=gv/10, d1=gv%10;
    for(int sy=0;sy<5;sy++){
      int r0=font3x5[d0][sy], r1=font3x5[d1][sy];
      for(int sx=0;sx<3;sx++){
        if(r0&(4>>sx)) putpixel(buff,(yy-6+sy)*w+x+2+sx,0x7BEF);
        if(r1&(4>>sx)) putpixel(buff,(yy-6+sy)*w+x+6+sx,0x7BEF);
      }
    }
  }
}

static void overlay_text(uint16_t *buff,int w,int x,int y,const char *t){
  int sc=1;
  for(const char *p=t;*p;p++){
    if(*p=='.'){
      for(int a=0;a<sc;a++)for(int b=0;b<sc;b++) putpixel(buff,(y+4+a)*w+x+b,0xFFFF);
      x+=2*sc; continue;
    }
    int d=*p-'0'; if(d<0||d>9){ x+=4*sc; continue; }
    for(int sy=0;sy<5;sy++){int row=font3x5[d][sy];
      for(int sx=0;sx<3;sx++) if(row&(4>>sx)) putpixel(buff,(y+sy*sc)*w+x+sx*sc,0xFFFF);
    }
    x+=4*sc;
  }
}

static void overlay_fps(uint16_t *buff,int w,float fps){
  char t[16]; int n=snprintf(t,sizeof(t),"%.1f",fps);
  int x=w/2-10,y=2,sc=1;   /* 小型表示 */
  for(int k=0;k<n;k++){
    if(t[k]=='.'){
      for(int a=0;a<sc;a++)for(int b=0;b<sc;b++) buff[(y+5*sc+a)*w+x+1*sc+b]=0xFFFF;
      x+=4*sc; continue;
    }
    int d=t[k]-'0'; if(d<0||d>9)continue;
    for(int sy=0;sy<5;sy++){int row=font3x5[d][sy];
      for(int sx=0;sx<3;sx++) if(row&(4>>sx))
        for(int a=0;a<sc;a++)for(int b=0;b<sc;b++) buff[(y+sy*sc+a)*w+x+sx*sc+b]=0xFFFF;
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
#if PROCESSNUM > 1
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
  g_drawbuff[0] = (uint16_t*)heap_caps_aligned_alloc(64, window_width*DRAW_NLINES*2, MALLOC_CAP_SPIRAM);
  g_drawbuff[1] = (uint16_t*)heap_caps_aligned_alloc(64, window_width*DRAW_NLINES*2, MALLOC_CAP_SPIRAM);
#else
  g_drawbuff[0] = new uint16_t[window_width*DRAW_NLINES];
  g_drawbuff[1] = new uint16_t[window_width*DRAW_NLINES];
#endif
#ifndef MMD_NEW
  printf("MOTIONHASH_P %08x\n",motion_hash((const void*)motion_p,(int)sizeof(motion)));
#endif
#if MEM_BUF_PSRAM
  g_zbuff = (uint16_t*)heap_caps_aligned_alloc(64, window_width*DRAW_NLINES*2, MALLOC_CAP_SPIRAM);
#else
  g_zbuff = new uint16_t[window_width*DRAW_NLINES];
#endif
  printf("MEM drawbuff %p %p zbuff %p  sizeof(texturetriangle)=%d\n",(void*)g_drawbuff[0],(void*)g_drawbuff[1],(void*)g_zbuff,(int)sizeof(texturetriangle));
  poly_transed=(fvector4*)heap_caps_malloc(sizeof(fvector4)*POINTNUM, MALLOC_CAP_SPIRAM);
  printf("poly_transed: %p\n",(void*)poly_transed);
  g_stage = NULL;   /* no staging buffer: windows are packed in the draw buffer itself */
  for(int z=0;z<8;z++){ g_pxmin[z]=0; g_pxmax[z]=window_width-1; }
  printf("heap after setup: free %d largest %d\n",(int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),(int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));

  // t = new texturetriangle[MAXPROC_POLYNUM];
  for(int i=0;i<MAXPROC_POLYNUM/TRI_MULTI;i++){
    tri[i] = NULL;
#if MEM_TRI_INTERNAL
    if(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) > 24*1024)   /* keep 24 KB for the drivers */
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
  while(1){
    int64_t f0=esp_timer_get_time();
#if PCPROF
    pcprof_frame_start();
#endif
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
    g_anim_time_s = mmd_frame_update(m,0.f);
#else
    bl.calcall(m);
#endif
    int64_t f1=esp_timer_get_time(); p_bl+=f1-f0;
#endif

    //頂点データを変換
    PC_PHASE(2);   /* vert */
    for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_VERTEX_CALCULATION;
    Cache_Start_DCache_Preload((uint32_t)pointvec_p, 64*1024, 0);
    Cache_End_DCache_Preload(0);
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

    //ラインごとに描画しLCDに転送
    for(draw_y=0;draw_y<window_height/DRAW_NLINES;draw_y++){
      int64_t c0=esp_timer_get_time();
      { int64_t w0=esp_timer_get_time(); PC_PHASE(8);
        spi_keep_inflight(1);   /* this buffer went out two sends ago: its DMA must be done */
        p_dmawait+=esp_timer_get_time()-w0; }
      PC_PHASE(3);   /* clear + draw */
      initialize_g_draw_buffer();

      for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_POLY_DRAW;
      //描画ステージ
      draw_polygons(PROCESSNUM,0,g_zbuff,g_drawbuff[lastbuff]);
      barrier_sync();
      int64_t c1=esp_timer_get_time(); p_draw+=c1-c0;

      PC_PHASE(4);   /* gen */
      for(int s=0;s<PROCESSNUM-1;s++)clientps[s].vtaskstate = VTASK_POLY_GENERATE;
      generate_polygons_and_draw(PROCESSNUM,0,g_zbuff,g_drawbuff[lastbuff]);
      barrier_sync();
      int64_t c2=esp_timer_get_time(); p_gen+=c2-c1;

      PC_PHASE(5);   /* merge + floor + overlay */
      merge_screen();
#ifdef MMD_NEW
      { int64_t q0=mmd_now_us();
#if PROCESSNUM > 1
        for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_FLOOR;
        mmd_floor_draw(g_drawbuff[lastbuff],g_zbuff,draw_y*DRAW_NLINES,DRAW_NLINES,0,2);
        barrier_sync();
#else
        mmd_floor_draw(g_drawbuff[lastbuff],g_zbuff,draw_y*DRAW_NLINES,DRAW_NLINES);
#endif
        g_prof_floor+=mmd_now_us()-q0; }
#endif
      if(draw_y==0){
        overlay_fps(g_drawbuff[lastbuff],window_width,g_fps_display);
        { char tb[16]; snprintf(tb,sizeof(tb),"%.1fs",g_anim_time_s);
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
          /* window = x range of non-background pixels, scanned by both cores (half the rows each),
             grown to cover last frame's window so its pixels get cleared. Rows: the whole band. */
          const int W=window_width, N=DRAW_NLINES;
          int lo, hi;
          for(int s=0;s<PROCESSNUM-1;s++) clientps[s].vtaskstate = VTASK_SCAN;
          scan_rows(buf,0,PROCESSNUM>1?N/2:N,&lo,&hi);
          barrier_sync();
          if(PROCESSNUM>1){ if(g_scan_lo<lo) lo=g_scan_lo; if(g_scan_hi>hi) hi=g_scan_hi; }
          int ylo=lo<=hi?0:N, yhi=lo<=hi?N-1:-1;
          int x0=lo, x1=hi, y0=ylo, y1=yhi;
          if(g_pxmax[draw_y]>=g_pxmin[draw_y]){   /* last frame's window (and its debug frame) */
            int a=g_pxmin[draw_y]-1, b=g_pxmax[draw_y]+1, c=g_pymin[draw_y]-1, d=g_pymax[draw_y]+1;
            if(a<x0) x0=a;
            if(b>x1) x1=b;
            if(c<y0) y0=c;
            if(d>y1) y1=d;
          }
          if(x1>=x0 && y1>=y0){
            x0--; x1++; y0--; y1++;   /* one pixel of margin for the debug frame */
            if(x0<0) x0=0;
            if(x1>W-1) x1=W-1;
            if(y0<0) y0=0;
            if(y1>N-1) y1=N-1;
            if(y1-y0<1){ if(y1<N-1) y1++; else y0--; }   /* send_rect splits rows in two halves */
#ifdef BBOX_DEBUG
            if(lo<=hi && ylo<=yhi){
              int fx0=lo-1<0?0:lo-1, fx1=hi+1>W-1?W-1:hi+1, fy0=ylo-1<0?0:ylo-1, fy1=yhi+1>N-1?N-1:yhi+1;
              for(int y=fy0;y<=fy1;y++){ putpixel(buf,y*W+fx0,0xF800); putpixel(buf,y*W+fx1,0xF800); }
              for(int x=fx0;x<=fx1;x++){ putpixel(buf,fy0*W+x,0xF800); putpixel(buf,fy1*W+x,0xF800); }
            }
#endif
            int w=x1-x0+1, rows=y1-y0+1;
            /* pack the window to the start of the buffer in place: row k moves to k*w, which is never
               past its source (y0+k)*W+x0, so a forward pass is safe. The DMA then reads the draw buffer
               itself; send_rect only waits for the other buffer's DMA when it queues this one. */
            uint16_t *src0=buf+(size_t)y0*W+x0;
            if(w==W) src0=buf+(size_t)y0*W;
            else
              for(int k=0;k<rows;k++){
                /* plain forward copy: the ROM memmove crawls on overlapping ranges */
                uint16_t *d=buf+(size_t)k*w; const uint16_t *sp=buf+(size_t)(y0+k)*W+x0;
                if(d!=sp) for(int q=0;q<w;q++) d[q]=sp[q];
              }
            send_rect(draw_y*N+y0, x0, x1, rows, w==W?src0:buf);
            g_dma_bytes+=(int64_t)w*rows*2;
          }
          g_pxmin[draw_y]=lo; g_pxmax[draw_y]=hi; g_pymin[draw_y]=ylo; g_pymax[draw_y]=yhi;
        }
        int64_t s1=esp_timer_get_time(); p_spi+=s1-s0;
      }
#endif
      lastbuff = 1-lastbuff;
    }
    int64_t f3=esp_timer_get_time(); p_total+=f3-f0; p_frames++;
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
      printf("PROF bl=%.2f vert=%.2f draw=%.2f gen=%.2f spi=%.2f total=%.2f fps=%.1f dma=%.2f\n",
        p_bl/1000.0/p_frames,p_vert/1000.0/p_frames,p_draw/1000.0/p_frames,
        p_gen/1000.0/p_frames,p_spi/1000.0/p_frames,p_total/1000.0/p_frames,
        p_frames*1000000.0/p_total, g_dma_bytes*8.0/40e3/p_frames);
      printf("PROF2 dmawait=%.2f\n", p_dmawait/1000.0/p_frames);
      g_dma_bytes=0; p_dmawait=0;
#ifdef MMD_NEW
      mmd_prof_print(p_frames);
#endif
      printf("CHUNK %.2f %.2f %.2f %.2f | SPI %.2f %.2f %.2f %.2f\n",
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
    if (now_us - fps_last >= 1000000) {
      g_fps_display = fps_frames * 1000000.0f / (now_us - fps_last);

      printf("FPS: %.2f\n", g_fps_display);
      fps_frames = 0;
      fps_last = now_us;
    }
  }
#ifdef USE_SDL
  SDL_Quit();
#endif
  return 0;
}
