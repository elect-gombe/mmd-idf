/*
 * Render core shared by the ESP32 build (main/3dmain.cpp) and the PC mirror (tools/pc_build.sh copies it):
 * vertex transform, per-band triangle generation and drawing. Included from 3dmain.cpp after its globals
 * (poly_transed, polyvec_p, pointvec_p, point_uv_p, bone_index_p, materiallist_p, texturelist_p, tri, drawidx,
 * draw_y, boneworld) are declared.
 */
#pragma once
#ifndef UNIQ_VERTS
#define UNIQ_VERTS 1   /* transform vertices split only for their UVs once (0: every vertex) */
#endif

void initialize_draw_buffer(int ps);

/* the band the draw / generate passes work on (the ESP32 build renders one band ahead on core 1 while
   core 0 still sends the previous one, so it keeps its own variable) */
#ifndef RC_BAND
#define RC_BAND draw_y
#endif

/* ---- per-band triangle bins ----
   Each triangle is drawn from the first band whose bottom edge reaches its topmost vertex (the same test
   the band loop used to repeat for every triangle in every band). bin_triangles() computes that band once
   per frame right after the vertex transform (both cores, half the triangles each); bin_sort() turns it
   into one index list per band, so a band only visits its own triangles. */
#define RC_NBANDS ((window_height + DRAW_NLINES - 1) / DRAW_NLINES)
static uint8_t g_tri_band[POLYNUM];
static uint16_t g_bin_idx[POLYNUM];
static uint16_t g_bin_start[RC_NBANDS + 1];
/* faces repacked once: 3 vertex indices + material in 8 bytes (polyvec is 12, plus a separate material
   walk); on the ESP32 it lives in PSRAM like polyvec, so the per-frame passes read 2/3 of the bytes */
struct rc_face_t { uint16_t v[3]; uint16_t mat; };
static rc_face_t *g_faces;
#ifdef PC_PNG
#define RC_ALLOC(n) malloc(n)
#elif defined(MEM_FACES_INTERNAL) && MEM_FACES_INTERNAL
static void *RC_ALLOC(size_t n) { void *p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL); return p ? p : heap_caps_malloc(n, MALLOC_CAP_SPIRAM); }
#else
#define RC_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#endif
/* LCD-ready copies of the textures (see texturepoly.hpp): flipped index and buffer byte order */
TEX_LCD_DECL
static const uint16_t *g_tex_lcd[MMD_NTEX];
/* start-up scratch in PSRAM: an internal allocation here, even freed, split the internal heap so that the
   5-buffer 320 x 480 setup could no longer allocate its z buffer */
static uint8_t *rc_tmp_bytes(size_t n) {
#ifdef PC_PNG
  uint8_t *p = (uint8_t *)malloc(n);
#else
  uint8_t *p = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
#endif
  if (p) memset(p, 0, n);
  return p;
}
#ifndef TEX_HALF_MASK
#define TEX_HALF_MASK 7   /* default since the "light" set: hair, head and skin textures at 128 x 128 (0: none) */
#endif
#ifdef TEX_HALF_MASK
/* TEX_HALF_MASK (experiment, changes the picture): the textures of these bits at 128 x 128, by halving
   their vertices' UVs (exact in float). A texture whose vertices are shared with a full-size one is dropped. */
static unsigned g_tex_halfmask;
static void rc_half_mask(void) {
  uint8_t *vm = rc_tmp_bytes(POINTNUM);
  unsigned m = 0; int next = materiallist_p[0].num;
  for (int i = 0; i < POLYNUM; i++) {
    while (i >= next) { m++; next += materiallist_p[m].num; }
    for (int j = 0; j < 3; j++) vm[polyvec_p[i][j]] |= (uint8_t)(1u << materiallist_p[m].texture);
  }
  unsigned mask = TEX_HALF_MASK;
  for (bool changed = true; changed;) {
    changed = false;
    for (int v = 0; v < POINTNUM; v++)
      if ((vm[v] & mask) && (vm[v] & ~mask)) { mask &= ~(unsigned)vm[v]; changed = true; }
  }
  g_tex_halfmask = mask;
  printf("TEX_HALF_MASK %x -> %x\n", (unsigned)(TEX_HALF_MASK), mask);
  free(vm);
}
#endif
static bool g_tex_nokey[MMD_NTEX];
static void rc_tex_prepare(void) {
  for (int t = 0; t < MMD_NTEX; t++) {
    const uint16_t *src = texturelist_p[t];
#ifdef PC_PNG
    uint16_t *dst = (uint16_t *)malloc(TEX_TEXELS * sizeof(uint16_t));
#else
    uint16_t *dst = (uint16_t *)heap_caps_malloc(TEX_TEXELS * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
#endif
    if (!dst) { printf("rc_tex_prepare: no memory\n"); abort(); }
#ifdef TEX_HALF
    for (int v = 0; v < 256; v += 2)
      for (int u = 0; u < 256; u += 2) {
        int r = 0, g = 0, b = 0; bool key = false;
        for (int k = 0; k < 4; k++) {
          const uint16_t c = src[65535 - ((u + (k & 1)) + ((v + (k >> 1)) << 8))];
#ifdef TEX_KEY
          if (c == TEX_KEY) key = true;
#endif
          r += c >> 11; g += (c >> 5) & 63; b += c & 31;
        }
        const uint16_t c = key ? (uint16_t)TEX_KEY : (uint16_t)((((r + 2) >> 2) << 11) | (((g + 2) >> 2) << 5) | ((b + 2) >> 2));
        dst[(u >> 1) + ((v >> 1) << 7)] = tex_lcd(c);
      }
#else
#ifdef TEX_HALF_MASK
    if (g_tex_halfmask >> t & 1) {
      /* the 2 x 2 average texture (as TEX_HALF), tiled 2 x 2 over the full 256 x 256: the halved UVs
         of this texture's vertices then sample it with the usual index, wrap included */
      for (int v = 0; v < 256; v += 2)
        for (int u = 0; u < 256; u += 2) {
          int r = 0, g = 0, b = 0; bool key = false;
          for (int k = 0; k < 4; k++) {
            const uint16_t c = src[65535 - ((u + (k & 1)) + ((v + (k >> 1)) << 8))];
#ifdef TEX_KEY
            if (c == TEX_KEY) key = true;
#endif
            r += c >> 11; g += (c >> 5) & 63; b += c & 31;
          }
          const uint16_t c = tex_lcd(key ? (uint16_t)TEX_KEY : (uint16_t)((((r + 2) >> 2) << 11) | (((g + 2) >> 2) << 5) | ((b + 2) >> 2)));
          const int hx = u >> 1, hy = v >> 1;
          for (int qy = 0; qy < 2; qy++) for (int qx = 0; qx < 2; qx++) dst[(hx + 128 * qx) + ((hy + 128 * qy) << 8)] = c;
        }
    } else
#endif
    for (int i = 0; i < 65536; i++) dst[i] = tex_lcd(src[65535 - i]);
#endif
    g_tex_lcd[t] = dst;
    g_tex_nokey[t] = true;
#ifdef TEX_KEY
#ifdef TEX_HALF
    for (int i = 0; i < 16384; i++) if (dst[i] == tex_lcd(TEX_KEY)) { g_tex_nokey[t] = false; break; }
#else
    for (int i = 0; i < 65536; i++) if (dst[i] == tex_lcd(TEX_KEY)) { g_tex_nokey[t] = false; break; }
#endif
#endif
  }
}
/* per-vertex texture coordinates in texels ((1-u) * SIZE_TEX, v * SIZE_TEX): constant, so computed
   once instead of for every triangle in every frame */
static fvector2 *g_puv;
static void rc_puv_prepare(void) {
#ifdef PC_PNG
  g_puv = (fvector2 *)malloc(sizeof(fvector2) * POINTNUM);
#else
  g_puv = (fvector2 *)heap_caps_malloc(sizeof(fvector2) * POINTNUM, MALLOC_CAP_SPIRAM);
#endif
  for (int i = 0; i < POINTNUM; i++) {
    g_puv[i].x = (1.f - point_uv_p[i].x) * SIZE_TEX;
    g_puv[i].y = (point_uv_p[i].y) * SIZE_TEX;
  }
#ifdef TEX_HALF_MASK
  if (g_tex_halfmask) {
    uint8_t *vm = rc_tmp_bytes(POINTNUM);
    unsigned m = 0; int next = materiallist_p[0].num;
    for (int i = 0; i < POLYNUM; i++) {
      while (i >= next) { m++; next += materiallist_p[m].num; }
      if (g_tex_halfmask >> materiallist_p[m].texture & 1) for (int j = 0; j < 3; j++) vm[polyvec_p[i][j]] = 1;
    }
    for (int i = 0; i < POINTNUM; i++) if (vm[i]) { g_puv[i].x *= 0.5f; g_puv[i].y *= 0.5f; }
    free(vm);
  }
#endif
}
#if UNIQ_VERTS && defined(MMD_NEW)
static void rc_uniq_init(void);
#endif
static void rc_faces_init(void) {
#if UNIQ_VERTS && defined(MMD_NEW)
  rc_uniq_init();
#endif
#ifdef TEX_HALF_MASK
  rc_half_mask();
#endif
  rc_tex_prepare();
  rc_puv_prepare();
  g_faces = (rc_face_t *)RC_ALLOC(sizeof(rc_face_t) * POLYNUM);
  unsigned m = 0; int next = materiallist_p[0].num;
  for (int i = 0; i < POLYNUM; i++) {
    while (i >= next) { m++; next += materiallist_p[m].num; }
    for (int j = 0; j < 3; j++) g_faces[i].v[j] = (uint16_t)polyvec_p[i][j];
    g_faces[i].mat = (uint16_t)m;
  }
}
static uint8_t g_vtx_band[POINTNUM];   /* first band whose bottom edge reaches the vertex (written by calc_vertices) */
#if UNIQ_VERTS && defined(MMD_NEW)
/* vertices split only for their UVs (same rest position, bone and morph offsets: the same position every
   frame) are transformed once: 2314 of 5036 for this model. g_vrep (internal RAM, read 3 times per face at random) maps a
   vertex to its transformed slot, g_usrc (read in order by calc_vertices) a slot to its source vertex. */
static uint16_t g_vrep[POINTNUM];
static uint16_t *g_usrc;
static int g_nuniq;   /* 0: not built, one slot per vertex */
static void rc_uniq_init(void) {
  uint64_t *sig = (uint64_t *)RC_ALLOC(sizeof(uint64_t) * POINTNUM);
  for (int i = 0; i < POINTNUM; i++) sig[i] = 1469598103934665603ull;
  for (int m = 0; m < MMD_NMORPH; m++)
    for (uint32_t k = 0; k < mmd_morphs[m].count; k++) {
      const mmd_morph_item_t &it = mmd_morph_items[mmd_morphs[m].start + k];
      uint32_t w[4] = {(uint32_t)m, 0, 0, 0}; memcpy(&w[1], it.d, 12);
      for (int q = 0; q < 4; q++) { sig[it.v] ^= w[q]; sig[it.v] *= 1099511628211ull; }
    }
  enum { HB = 13 }; const int HN = 1 << HB;
  uint16_t *tab = (uint16_t *)RC_ALLOC(sizeof(uint16_t) * HN);
  for (int i = 0; i < HN; i++) tab[i] = 0xFFFF;
  g_usrc = (uint16_t *)RC_ALLOC(sizeof(uint16_t) * POINTNUM);
  int n = 0;
  for (int i = 0; i < POINTNUM; i++) {
    uint32_t pb[3]; memcpy(pb, &pointvec_p[i], 12);
    uint64_t h = sig[i] ^ (pb[0] * 0x9E3779B97F4A7C15ull) ^ ((uint64_t)pb[1] << 21) ^ ((uint64_t)pb[2] << 42) ^ ((uint64_t)bone_index_p[i] * 0xC2B2AE3D27D4EB4Full);
    uint32_t slot = (uint32_t)(h ^ (h >> 29)) & (HN - 1);
    for (;;) {
      const uint16_t r = tab[slot];
      if (r == 0xFFFF) { tab[slot] = (uint16_t)i; g_usrc[n] = (uint16_t)i; g_vrep[i] = (uint16_t)n++; break; }
      if (sig[r] == sig[i] && bone_index_p[r] == bone_index_p[i] && !memcmp(&pointvec_p[r], &pointvec_p[i], 12)) { g_vrep[i] = g_vrep[r]; break; }
      slot = (slot + 1) & (HN - 1);
    }
  }
  g_nuniq = n;
  printf("uniq verts: %d of %d\n", n, (int)POINTNUM);
}
#define VSLOT(i) g_vrep[i]
#else
#define VSLOT(i) (i)
#endif

/* band of a screen y: first b with (b+1)*N >= y; 255 below the screen; NaN -> 0 (never skipped before) */
static inline uint8_t rc_band_of(float y) {
  if (y > (float)window_height) return 255;
  if (!(y > 0.f)) return 0;
  float t = y * (1.f / DRAW_NLINES);
  int b = (int)t; if ((float)b < t) b++;   /* ceil without the libm call */
  b--;
  return (uint8_t)(b < 0 ? 0 : (b > RC_NBANDS - 1 ? RC_NBANDS - 1 : b));
}

/* Counting sort split over the workers: bin_triangles(part) bands its share of the triangles and counts
   them; bin_offsets() (one core) turns the counts into each worker's write position per band; then
   bin_scatter(part) writes its share. Worker 0's triangles come first in every band, as before. */
#define RC_MAXPART 2
static int g_bin_cnt[RC_MAXPART][RC_NBANDS];
static int g_bin_pos[RC_MAXPART][RC_NBANDS];
static inline int rc_part_begin(int part, int nparts) { return part * POLYNUM / nparts; }

/* a triangle's band = that of its topmost vertex = the smallest of its vertices' bands */
IRAM_ATTR static void bin_triangles(int part, int nparts) {
  int *cnt = g_bin_cnt[part];
  for (int b = 0; b < RC_NBANDS; b++) cnt[b] = 0;
  for (int i = rc_part_begin(part, nparts), e = rc_part_begin(part + 1, nparts); i < e; i++) {
    const uint16_t *f = g_faces[i].v;
    uint8_t b = g_vtx_band[VSLOT(f[0])], b1 = g_vtx_band[VSLOT(f[1])], b2 = g_vtx_band[VSLOT(f[2])];
    if (b1 < b) b = b1;
    if (b2 < b) b = b2;
    g_tri_band[i] = b;
    if (b < RC_NBANDS) cnt[b]++;
  }
}

static void bin_offsets(int nparts) {
  int pos = 0;
  for (int b = 0; b < RC_NBANDS; b++) {
    g_bin_start[b] = (uint16_t)pos;
    for (int p = 0; p < nparts; p++) { g_bin_pos[p][b] = pos; pos += g_bin_cnt[p][b]; }
  }
  g_bin_start[RC_NBANDS] = (uint16_t)pos;
}

IRAM_ATTR static void bin_scatter(int part, int nparts) {
  int *pos = g_bin_pos[part];
  for (int i = rc_part_begin(part, nparts), e = rc_part_begin(part + 1, nparts); i < e; i++) {
    uint8_t b = g_tri_band[i];
    if (b < RC_NBANDS) g_bin_idx[pos[b]++] = (uint16_t)i;
  }
}

static inline
bool unvisible(fvector4 *v){
  if((0 > v[0].x&&0>v[1].x&&0 > v[2].x)||(window_width <= v[0].x&&window_width<=v[1].x&&window_width <= v[2].x))return 1;

  return culling(v);
}

#ifndef GEN_NOCOPY
#define GEN_NOCOPY 1
#endif
/* unvisible() on the three vertices in place (the same expressions as culling()) */
static inline bool unvisible3(const fvector4 *a, const fvector4 *b, const fvector4 *c){
  if((0 > a->x&&0>b->x&&0 > c->x)||(window_width <= a->x&&window_width<=b->x&&window_width <= c->x))return 1;
  float P1x = b->x - a->x;
  float P1y = b->y - a->y;
  float P2x = c->x - a->x;
  float P2y = c->y - a->y;
  float OPz = P1x*P2y - P1y*P2x;
  return OPz < 0;
}

#if defined(MMD_NEW) && !defined(DISABLE_ANIMATION)
/* two vertices per iteration: their transform / reciprocal / band chains are independent, so the FPU
   latencies of one overlap the other (one vertex at a time stalled on every dependent madd); all loads
   come before the stores (poly_transed could alias them as far as the compiler knows) */
struct rc_xv { float x, y, z, w; uint8_t band; };
static inline __attribute__((always_inline)) rc_xv rc_xform(const Matrix4 &M, const fvector3_t &p) {
  rc_xv o;
  float x = p.x * M.m[0] + M.m[4] * p.y + p.z * M.m[8] + M.m[12];
  float y = p.x * M.m[1] + M.m[5] * p.y + p.z * M.m[9] + M.m[13];
  float z = p.x * M.m[2] + M.m[6] * p.y + p.z * M.m[10] + M.m[14];
  float w = p.x * M.m[3] + M.m[7] * p.y + p.z * M.m[11] + M.m[15];
  float rw = frecip(w);
  o.x = x * rw * window_width + window_width / 2;
  o.y = y * rw * window_height + window_height / 2;
  o.z = z * rw; o.w = w;
  o.band = rc_band_of(o.y);
  return o;
}
IRAM_ATTR void calc_vertices(unsigned int begin,unsigned int end){
#if UNIQ_VERTS && defined(MMD_NEW)
  if(g_nuniq){   /* the caller's share of the vertices, as the same share of the slots */
    const unsigned kb=begin*g_nuniq/POINTNUM, ke=end*g_nuniq/POINTNUM;
    unsigned k=kb;
    for(;k+1<ke;k+=2){
      const unsigned sa=g_usrc[k], sb=g_usrc[k+1];
      const rc_xv a=rc_xform(boneworld[bone_index_p[sa]],pointvec_p[sa]);
      const rc_xv b=rc_xform(boneworld[bone_index_p[sb]],pointvec_p[sb]);
      fvector4 *o=&poly_transed[k];
      o[0].x=a.x; o[0].y=a.y; o[0].z=a.z; o[0].w=a.w;
      o[1].x=b.x; o[1].y=b.y; o[1].z=b.z; o[1].w=b.w;
      g_vtx_band[k]=a.band; g_vtx_band[k+1]=b.band;
    }
    if(k<ke){
      const unsigned sa=g_usrc[k];
      const rc_xv a=rc_xform(boneworld[bone_index_p[sa]],pointvec_p[sa]);
      poly_transed[k].x=a.x; poly_transed[k].y=a.y; poly_transed[k].z=a.z; poly_transed[k].w=a.w;
      g_vtx_band[k]=a.band;
    }
    return;
  }
#endif
  unsigned int j=begin;
  for(;j+1<end;j+=2){
    const rc_xv a=rc_xform(boneworld[bone_index_p[j]],pointvec_p[j]);
    const rc_xv b=rc_xform(boneworld[bone_index_p[j+1]],pointvec_p[j+1]);
    fvector4 *o=&poly_transed[j];
    o[0].x=a.x; o[0].y=a.y; o[0].z=a.z; o[0].w=a.w;
    o[1].x=b.x; o[1].y=b.y; o[1].z=b.z; o[1].w=b.w;
    g_vtx_band[j]=a.band; g_vtx_band[j+1]=b.band;
  }
  if(j<end){
    const rc_xv a=rc_xform(boneworld[bone_index_p[j]],pointvec_p[j]);
    poly_transed[j].x=a.x; poly_transed[j].y=a.y; poly_transed[j].z=a.z; poly_transed[j].w=a.w;
    g_vtx_band[j]=a.band;
  }
}
#else
IRAM_ATTR void calc_vertices(unsigned int begin,unsigned int end){
  for(unsigned int j=begin;j<end;j++){
    // obj_transed[j] = fvector4(pointvec_p[j].x,pointvec_p[j].y,pointvec_p[j].z);
#ifdef DISABLE_ANIMATION
    poly_transed[j] =  m.mul_fv4(fvector3(pointvec_p[j]));
#else
#ifdef MMD_NEW
    poly_transed[j] =  boneworld[bone_index_p[j]].mul_fv4(fvector3(pointvec_p[j]));
#else
    poly_transed[j] =  bl.boneworld[bone_index_p[j]].mul_fv4(fvector3(pointvec_p[j]));
#endif
#endif
    poly_transed[j].x=poly_transed[j].x*window_width+window_width/2;poly_transed[j].y=poly_transed[j].y*window_height+window_height/2;
    g_vtx_band[j]=rc_band_of(poly_transed[j].y);
  }
}
#endif


[[maybe_unused]] static int draw_tiny_tri(const fvector4 *v,const fvector2 *puv,const texture_t *tex,
                         uint16_t *zb,uint16_t *buff,int dry){
  float x0=v[0].x,y0=v[0].y,x1=v[1].x,y1=v[1].y,x2=v[2].x,y2=v[2].y;
  float xmn=x0<x1?(x0<x2?x0:x2):(x1<x2?x1:x2);
  float xmx=x0>x1?(x0>x2?x0:x2):(x1>x2?x1:x2);
  float ymn=y0<y1?(y0<y2?y0:y2):(y1<y2?y1:y2);
  float ymx=y0>y1?(y0>y2?y0:y2):(y1>y2?y1:y2);
  if(!(xmx-xmn<0.f&&ymx-ymn<0.f))return 0;
  int ix0=(int)xmn,ix1=(int)xmx,iy0=(int)ymn,iy1=(int)ymx;
  if(ix0<0||ix1>=window_width)return 0;
  if(iy0<dry||iy1>=dry+DRAW_NLINES)return 0;
  if(iy0<0||iy1>=window_height)return 0;
  float det=(x1-x0)*(y2-y0)-(y1-y0)*(x2-x0);
  if(det==0.f)return 0;
  float s=det>0.f?1.f:-1.f;
  float inv=det*s;
  float du1=puv[1].x-puv[0].x,du2=puv[2].x-puv[0].x;
  float dv1=puv[1].y-puv[0].y,dv2=puv[2].y-puv[0].y;
  float dz1=v[1].z-v[0].z,dz2=v[2].z-v[0].z;
  const uint16_t *txl=tex->tx;
  for(int y=iy0;y<=iy1;y++){
    float py=y+0.5f;
    for(int x=ix0;x<=ix1;x++){
      float pxx=x+0.5f;
      float a=((x1-pxx)*(y2-py)-(y1-py)*(x2-pxx))*s;
      float b=((x2-pxx)*(y0-py)-(y2-py)*(x0-pxx))*s;
      float c=((x0-pxx)*(y1-py)-(y0-py)*(x1-pxx))*s;
      if(a<0.f||b<0.f||c<0.f)continue;
      float b1=b/inv,b2=c/inv;
      int u=(int)(puv[0].x+b1*du1+b2*du2)&0xFF;
      int vv=(int)(puv[0].y+b1*dv1+b2*dv2)&0xFF;
      int z=(int)((v[0].z+b1*dz1+b2*dz2)*65536.f);
      int idx=(y-dry)*window_width+x;
      if(z<zb[idx]){
        uint16_t c=txl[TEX_IDX(u,vv)];
#ifdef TEX_KEY
        if(c==tex_lcd(TEX_KEY)) continue;
#endif
        zb[idx]=(uint16_t)z;buff[idx]=c;}
    }
  }
  return 1;
}

/* which pool slots hold a triangle still being drawn (0: free, else 1 + the band it was made in): the
   pool lives in PSRAM, so scanning its isexisting fields cost a cache miss per slot; this mirror is
   512 bytes of internal RAM */
static uint8_t g_tri_live[MAXPROC_POLYNUM];

#ifndef RC_GEN_CHUNK
#define RC_GEN_CHUNK 8   /* triangles taken per counter step (4: +0.05 ms at both 240x320 and 320x480) */
#endif
static volatile int g_gen_next;   /* next g_bin_idx entry to generate */
static inline void rc_gen_reset(int band) { g_gen_next = g_bin_start[band]; }

#ifndef TRI_ORDER
#define TRI_ORDER 0   /* 1: continuing triangles are drawn most recently drawn first (see draw_polygons) */
#endif
#ifndef BAND_PAIR
#define BAND_PAIR 0   /* 1: a step may cover two bands (the caller sets g_rn = 2 and the second band's buffers) */
#endif
#ifndef RC_DRAW_CHUNK
#define RC_DRAW_CHUNK 4   /* TRI_ORDER: continuing triangles taken per counter step */
#endif
/* BAND_PAIR: when the band buffer after next has finished its last send, a step draws two bands: every
   triangle leaves its loop at the first band's last row and goes straight on into the second band's
   buffers (its set-up, texture rows and edge state still in the cache), so there is one draw / generate /
   floor pass and one set of barriers for both. The second band's z buffer is that free band buffer. */
static volatile int g_rn = 1;                         /* bands in this step: 1, or 2 */
static uint16_t *volatile g_pz2, *volatile g_pc2;     /* the second band's z and colour buffers */
#if TRI_ORDER
/* TRI_ORDER: the triangles that run on into the next band, in the order they were drawn (continuing ones
   first, then the new ones the generate pass pooled). The next band walks that list from its end, so the
   triangle drawn last (its pool slot, texture rows and z rows nearest the band edge most likely still in
   the data cache) is drawn first, and the two workers take chunks of it from a shared counter. */
static uint16_t g_ord[2][MAXPROC_POLYNUM];
static volatile int g_ord_cur;    /* list being built this step: g_ord[g_ord_cur] */
static volatile int g_ord_cnt;    /* its length */
static volatile int g_ord_next;   /* entries of last step's list not taken yet (taken from the end) */
static inline void rc_ord_push(int slot) { g_ord[g_ord_cur][__atomic_fetch_add(&g_ord_cnt, 1, __ATOMIC_RELAXED)] = (uint16_t)slot; }
#endif
/* before a step's draw pass (both workers idle): bands band .. band + rn - 1 */
static inline void rc_step_begin(int band, int rn) {
  g_rn = rn;
  g_gen_next = g_bin_start[band];
#if TRI_ORDER
  g_ord_cur = g_ord_cur ^ 1; g_ord_next = g_ord_cnt; g_ord_cnt = 0;
#endif
}

/* set up and draw a new triangle in a local object (internal RAM): most end inside this band and never
   touch the PSRAM pool; one that runs on into the next band is copied into a free pool slot. Returns
   false when the pool is full. */
static inline bool rc_set_and_draw(int &searchidx, int searchdir, fvector4 *v, float light, const texture_t *tex, fvector2 *puv,
                                   uint16_t *zbuff, uint16_t *drawbuff, int sec) {
  texturetriangle t;
  if (t.triangle_set(v, light, tex, puv) == -1) return true;
  if (!sec && t.draw(zbuff, drawbuff, RC_BAND * DRAW_NLINES)) return true;
#if BAND_PAIR
  if (g_rn == 2 && t.draw(g_pz2, g_pc2, (RC_BAND + 1) * DRAW_NLINES)) return true;   /* straight on into the second band */
#endif
  /* worker 0 takes free slots from the bottom up, worker 1 from the top down: they can only meet in a
     full pool (with both upwards from 0 and 256, one could claim a slot the other was claiming) */
  while (searchidx >= 0 && searchidx < MAXPROC_POLYNUM && g_tri_live[searchidx]) searchidx += searchdir;
  if (searchidx < 0 || searchidx >= MAXPROC_POLYNUM) { printf("TOO MUCH FACES IN THIS LINE\n"); return false; }
  tri[searchidx / TRI_MULTI][searchidx % TRI_MULTI] = t;
  g_tri_live[searchidx] = (uint8_t)(RC_BAND + g_rn);   /* live, and the last band it has drawn */
#if TRI_ORDER
  rc_ord_push(searchidx);
#endif
  return true;
}

IRAM_ATTR void generate_polygons_and_draw(unsigned int split,unsigned int num,uint16_t *zbuff,uint16_t *drawbuff){
  const int searchdir = num ? -1 : 1;
  int searchidx = num ? MAXPROC_POLYNUM-1 : 0;
  (void)split;
  unsigned mati=0;
  int nextmati=0;
  fvector4 v[3];
  int zovercount = 0;

  if(num)
    initialize_draw_buffer(num-1);
  (void)nextmati;

  /* the workers take chunks of the band's triangles from a shared counter (rc_gen_reset() before the
     band), so one that starts late or meets bigger triangles just takes fewer */
  (void)split;
  const int band=RC_BAND, kend=g_bin_start[band+g_rn];
#if BAND_PAIR
  const int ksec=g_bin_start[band+1];   /* from here on the triangles start in the second band */
#endif
  for(;;){
  const int kc=__atomic_fetch_add(&g_gen_next,RC_GEN_CHUNK,__ATOMIC_RELAXED);
  if(kc>=kend) break;
  const int kce=kc+RC_GEN_CHUNK<kend?kc+RC_GEN_CHUNK:kend;
  for(int k=kc;k<kce;k++){
    const int i=g_bin_idx[k];
#if BAND_PAIR
    const int sec=k>=ksec;
    uint16_t *const zb=sec?g_pz2:zbuff, *const cb=sec?g_pc2:drawbuff;
#else
    const int sec=0;
    uint16_t *const zb=zbuff, *const cb=drawbuff;
#endif
    const rc_face_t f=g_faces[i];
    mati=f.mat;
#if GEN_NOCOPY
    /* the tests read the transformed vertices in place: only faces that are drawn are copied (half the
       faces are culled here) */
    {
      const fvector4 *q0 = &poly_transed[VSLOT(f.v[0])], *q1 = &poly_transed[VSLOT(f.v[1])], *q2 = &poly_transed[VSLOT(f.v[2])];
      zovercount = (q0->w < ZNEAR) + (q1->w < ZNEAR) + (q2->w < ZNEAR);
      if(zovercount==3) continue;   /* behind the camera */
      if(zovercount==0 && unvisible3(q0,q1,q2)) continue;
      v[0] = *q0; v[1] = *q1; v[2] = *q2;
    }
#else
    for(int j=0;j<3;j++){
      v[j] = poly_transed[VSLOT(f.v[j])];
    }
    zovercount = 0;
    for(int j=0;j<3;j++){
      if(v[j].w < ZNEAR){
	zovercount++;
      }
    }
    if(zovercount==0&&unvisible(v))continue;
#endif

    //光量の計算
    float light = 1.0f;
    //テクスチャのデータ
    const texture_t tex={
      g_tex_lcd[materiallist_p[mati].texture], g_tex_nokey[materiallist_p[mati].texture],
    };
    fvector2 puv[3];

    for(int j=0;j<3;j++) puv[j] = g_puv[f.v[j]];   /* texel UVs, scaled once at start-up */
    /* (draw_tiny_tri() is disabled: its size test never passes; calling it only to compute the
       bounding box cost ~1 ms of core time per frame) */
    if(zovercount == 1){
      fvector2 uv_near;
      fvector4 v_near;
      // 1 vertex is too near the camera.
      // split 2 triangles from 1 triangle.

      // triangle1
      float t1,t2;
      int i1,i2,i3;
      if(v[0].w < ZNEAR){
	i1 = 0;
	i2 = 1;
	i3 = 2;
      }else if(v[1].w < ZNEAR){
	i1 = 1;
	i2 = 0;
	i3 = 2;
      }else{
	i1 = 2;
	i2 = 0;
	i3 = 1;
      }
      uv_near = puv[i1];
      v_near = v[i1];
      v_near.resetperspective();
      t1 = 1.f-(v[i1].w-ZNEAR)/(v[i1].w-v[i2].w);
      t2 = 1.f-(v[i1].w-ZNEAR)/(v[i1].w-v[i3].w);
      v[i2].resetperspective();
      v[i1] = v_near*t1+v[i2]*(1.f-t1);
      v[i2].setperspective();
      v[i1].setperspective();
      puv[i1] = uv_near*t1+puv[i2]*(1.f-t1);

      if(!rc_set_and_draw(searchidx,searchdir,v,light,&tex,puv,zbuff,drawbuff,sec)) goto gen_done;

      //triangle2
      v[i3].resetperspective();
      v[i2] = v_near*t2+v[i3]*(1.f-t2);
      v[i2].setperspective();
      v[i3].setperspective();
      puv[i2] = uv_near*t2+puv[i3]*(1.f-t2);
    }else if(zovercount == 2){
      float t1,t2;
      int i1,i2,i3;
      if(v[0].w > ZNEAR){
	i1 = 0;
	i2 = 1;
	i3 = 2;
      }else if(v[1].w > ZNEAR){
	i1 = 1;
	i2 = 0;
	i3 = 2;
      }else{
	i1 = 2;
	i2 = 0;
	i3 = 1;
      }
      t1 = 1.f-(v[i1].w-ZNEAR)/(v[i1].w-v[i2].w);
      t2 = 1.f-(v[i1].w-ZNEAR)/(v[i1].w-v[i3].w);
      v[i1].resetperspective();
      v[i2].resetperspective();
      v[i3].resetperspective();
      v[i2] = v[i1]*t1+ v[i2]*(1.f-t1);
      puv[i2] = puv[i1]*t1+ puv[i2]*(1.f-t1);
      v[i3] = v[i1]*t2 + v[i3]*(1.f-t2);
      puv[i3] = puv[i1]*t2+ puv[i3]*(1.f-t2);
      v[i1].setperspective();
      v[i2].setperspective();
      v[i3].setperspective();
      //      printf("%f,%f",v[i2].w);
      //      continue
    }else if(zovercount == 3)continue;//unvisible(behind the camera.)

    if(zovercount==0 && (int)(v[0].y+0.5f)==(int)(v[1].y+0.5f) && (int)(v[1].y+0.5f)==(int)(v[2].y+0.5f)
       && texturetriangle::draw_flat(v,&tex,puv,zb,cb,(RC_BAND+sec)*DRAW_NLINES)) continue;   /* one row: no set-up */
    if(!rc_set_and_draw(searchidx,searchdir,v,light,&tex,puv,zbuff,drawbuff,sec)) goto gen_done;
  }
  }
gen_done:;
}

/* a continuing triangle through this step's bands: true when it has ended */
static inline bool rc_cont_draw(int i, uint16_t *zbuff, uint16_t *drawbuff) {
  texturetriangle &t = tri[i/TRI_MULTI][i%TRI_MULTI];
  if (t.draw(zbuff, drawbuff, RC_BAND*DRAW_NLINES)) return true;
#if BAND_PAIR
  if (g_rn == 2 && t.draw(g_pz2, g_pc2, (RC_BAND+1)*DRAW_NLINES)) return true;
#endif
  return false;
}
IRAM_ATTR void draw_polygons(unsigned int split,unsigned int num,uint16_t *zbuff,uint16_t *drawbuff){
#if TRI_ORDER
  (void)split; (void)num;
  const uint16_t *old = g_ord[g_ord_cur ^ 1];
  for(;;){
    const int hi=__atomic_fetch_sub(&g_ord_next,RC_DRAW_CHUNK,__ATOMIC_RELAXED);
    if(hi<=0) break;
    const int lo=hi-RC_DRAW_CHUNK>0?hi-RC_DRAW_CHUNK:0;
    for(int j=hi-1;j>=lo;j--){
      const int i=old[j];
      if(rc_cont_draw(i,zbuff,drawbuff)){
        tri[i/TRI_MULTI][i%TRI_MULTI].isexisting = 0;
        g_tri_live[i] = 0;
      }else rc_ord_push(i);
    }
  }
#else
  /* continuing triangles only: with the band pipelining the other core may already be generating
     this band, and a triangle it made here has drawn its rows of this band (drawing it again advanced
     it a band too far and wrote rows before the next band's buffer) */
  const uint8_t made_here=(uint8_t)(RC_BAND+g_rn);
  for(unsigned i=num;i<MAXPROC_POLYNUM;i+=split){
    const uint8_t lv=g_tri_live[i];
    if(lv && lv!=made_here){
      if(rc_cont_draw(i,zbuff,drawbuff)){
	tri[i/TRI_MULTI][i%TRI_MULTI].isexisting = 0;
	g_tri_live[i] = 0;
      }
    }
  }
#endif
}

