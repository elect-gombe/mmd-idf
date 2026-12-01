/*
 * Host harness for the pre-refactor render path (commit d11ce94, branch opt/gen).
 *
 * Compiles the legacy render_core.hpp / texturepoly.cpp / mmd_glue.hpp unchanged and drives them the way
 * main/3dmain.cpp did, on one thread, so the refactored renderer can be compared with it pixel for pixel
 * and in speed. Built by tools/bench_compare.sh against a git worktree of that commit.
 *
 *   legacy_host render OUTDIR START_S [FRAMES]   frames as PPM (OUTDIR/frame_NNNN.ppm)
 *   legacy_host bench START_S FRAMES             per-stage times (ms per frame)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <chrono>
#include <string>

#define PC_PNG 1
#include "fvector4.hpp"
#include "matrix4.hpp"
#include "texturepoly.hpp"
#include "3dconfig.hpp"

static int64_t mmd_now_us() {
  return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
float g_anim_speed = 1.f;
#define ZNEAR 0.1f
#include "model1052.h"
#include "mmd_runtime.hpp"
#define pointvec_flash pointvec
#define polyvec_flash polyvec
#define point_uv_flash point_uv
#define bone_index_flash bone_index
typedef mmd_material_t material_t;
#define POLYNUM int(sizeof(polyvec_flash) / sizeof(polyvec_flash[0]))
#define POINTNUM int(sizeof(pointvec_flash) / sizeof(pointvec_flash[0]))
static const fvector3_t *pointvec_p;
static const int (*polyvec_p)[3];
static const fvector2_t *point_uv_p;
static const uint16_t *bone_index_p;
static material_t *materiallist_p;
static const uint16_t **texturelist_p;
fvector4 *poly_transed;
#include "mmd_glue.hpp"
const int SIZE_TEX = 256;
#define TRI_MULTI 4
static texturetriangle *tri[(MAXPROC_POLYNUM + TRI_MULTI - 1) / TRI_MULTI];
static volatile int g_rband;
#define RC_BAND g_rband
void initialize_draw_buffer(int) {}
#include "render_core.hpp"

struct Stage { double bl = 0, vert = 0, raster = 0, floor = 0, total = 0; };

static void write_ppm(const char *path, const uint16_t *fb) {
  FILE *f = fopen(path, "wb");
  if (!f) { perror(path); exit(1); }
  fprintf(f, "P6\n%d %d\n255\n", window_width, window_height);
  for (int i = 0; i < window_width * window_height; i++) {
    const uint16_t c = (uint16_t)((fb[i] >> 8) | (fb[i] << 8));   /* buffer order -> RGB565 */
    const uint8_t px[3] = {(uint8_t)(((c >> 11) & 31) * 255 / 31), (uint8_t)(((c >> 5) & 63) * 255 / 63), (uint8_t)((c & 31) * 255 / 31)};
    fwrite(px, 1, 3, f);
  }
  fclose(f);
}

int main(int argc, char **argv) {
  if (argc < 3) { fprintf(stderr, "usage: %s render OUTDIR START [FRAMES] | bench START FRAMES\n", argv[0]); return 2; }
  const bool bench = !strcmp(argv[1], "bench");
  const char *out = bench ? nullptr : argv[2];
  const float start = (float)atof(argv[bench ? 2 : 3]);
  const int frames = argc > (bench ? 3 : 4) ? atoi(argv[bench ? 3 : 4]) : 1;

  pointvec_p = pointvec; polyvec_p = polyvec; point_uv_p = point_uv; bone_index_p = bone_index;
  materiallist_p = materiallist; texturelist_p = (const uint16_t **)texturelist;
  fvector3_t *vbuf = (fvector3_t *)malloc(sizeof(fvector3_t) * MMD_NV);
  g_mmd_start_s = start;
  mmd_glue_init(vbuf);
  pointvec_p = vbuf;
  poly_transed = (fvector4 *)malloc(sizeof(fvector4) * POINTNUM);
  for (int i = 0; i < (MAXPROC_POLYNUM + TRI_MULTI - 1) / TRI_MULTI; i++) {
    tri[i] = (texturetriangle *)calloc(TRI_MULTI, sizeof(texturetriangle));
  }
  rc_faces_init();
  g_floor_in_update = false;

  uint16_t *zb = (uint16_t *)aligned_alloc(16, window_width * DRAW_NLINES * 2);
  uint16_t *cb = (uint16_t *)aligned_alloc(16, window_width * DRAW_NLINES * 2);
  uint16_t *fb = (uint16_t *)malloc(window_width * window_height * 2);
  Matrix4 projection = loadPerspective(0.25f, float(window_height) / window_width, ZNEAR, 30.f, 0, 0) * Matrix4();
  Stage st;
  for (int fr = 0; fr < frames; fr++) {
    const int64_t t0 = mmd_now_us();
    Matrix4 m = projection * lookat(fvector3(0, 0, 100), fvector3(0, 0, 24.f)) * translation(fvector3(0, -12, -1.2f));
    mmd_frame_update(m, 1.f / 30.f);
    mmd_floor_prepare(m);
    const int64_t t1 = mmd_now_us();
    calc_vertices(0, POINTNUM);
    bin_triangles(0, 1);
    bin_offsets(1);
    bin_scatter(0, 1);
    const int64_t t2 = mmd_now_us();
    int64_t tr = 0, tf = 0;
    for (int band = 0; band < window_height / DRAW_NLINES; band++) {
      const int64_t a = mmd_now_us();
      g_rband = band;
      for (int i = 0; i < window_width * DRAW_NLINES; i++) { zb[i] = 0xFFFF; cb[i] = 0x8410; }
      rc_gen_reset(band);
      draw_polygons(1, 0, zb, cb);
      generate_polygons_and_draw(1, 0, zb, cb);
      const int64_t b = mmd_now_us();
      mmd_floor_draw(cb, zb, band * DRAW_NLINES, DRAW_NLINES);
      tf += mmd_now_us() - b; tr += b - a;
      memcpy(fb + band * DRAW_NLINES * window_width, cb, window_width * DRAW_NLINES * 2);
    }
    const int64_t t3 = mmd_now_us();
    if (fr > 0 || frames == 1) {   /* the first frame carries the physics warmup */
      st.bl += t1 - t0; st.vert += t2 - t1; st.raster += tr; st.floor += tf; st.total += t3 - t0;
    }
    if (out) { char p[512]; snprintf(p, sizeof p, "%s/frame_%04d.ppm", out, fr); write_ppm(p, fb); }
  }
  const int n = frames > 1 ? frames - 1 : 1;
  printf("STAGES bl=%.3f vert=%.3f raster=%.3f floor=%.3f total=%.3f ms/frame fps=%.0f (%d frames)\n",
         st.bl / 1e3 / n, st.vert / 1e3 / n, st.raster / 1e3 / n, st.floor / 1e3 / n, st.total / 1e3 / n, n * 1e6 / st.total, n);
  return 0;
}
