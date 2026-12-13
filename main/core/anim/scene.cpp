/*
 * The one translation unit that includes the generated model header (see scene.hpp).
 * MMD_MODEL_HEADER selects it (default model1052.h, from main/model/).
 */
#include "scene.hpp"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../config.hpp"
#include "../platform.hpp"

#ifndef MMD_MODEL_HEADER
#define MMD_MODEL_HEADER "model1052.h"
#endif
#include MMD_MODEL_HEADER
#include "runtime.hpp"
#ifdef MMD_BLOB
#include "../model/blob.hpp"
#include "model_blob_id.h"
#endif

namespace mmd {

namespace {
mmdrt::Runtime g_rt;                    /* ~60 KB of tables sized by the header: internal RAM (.bss) */
Mat4 g_skin[MMD_NB + MMD_NMIX];

/* demo expressions (the bundled motion has no morph track): sets of three morphs, cycled every 4 s */
const char *const kExprSets[][3] = {
    {nullptr, nullptr, nullptr},
    {"笑い", "にこり", "ω"},
    {"はぅ", "困る", "う"},
    {"ウィンク", "にやり", "にこ"},
    {"びっくり", "驚き", "お"},
    {"じと目", "不機嫌", "▲"},
};
constexpr int kNExpr = int(sizeof(kExprSets) / sizeof(kExprSets[0]));
int16_t g_expr_idx[kNExpr][3];
int16_t g_m_blink, g_m_a;

/* work split over both cores through the runtime's par hook (or the two parts in turn) */
Workers *g_workers;
void par_hook(void (*fn)(void *, int), void *ctx) { g_workers->run(fn, ctx); }
void par2(void (*fn)(void *, int)) {
  if (g_rt.par) g_rt.par(fn, nullptr);
  else { fn(nullptr, 0); fn(nullptr, 1); }
}
float g_par_f;
const Mat4 *g_par_root;
Vec3 *g_par_pos;
int g_skel_pass_done;   /* release / acquire: the side IKs read the pass's bone transforms */
void par_motion(void *, int part) { g_rt.eval_motion_part(g_par_f, part, 2); }
void par_skel_morph(void *, int part) {   /* morphs only need the weights: they run beside the skeleton */
  if (part == 0) {
    g_rt.update_skeleton_pass();
    __atomic_store_n(&g_skel_pass_done, 1, __ATOMIC_RELEASE);
    g_rt.update_skeleton_side(0);   /* one leg's IK here ... */
  } else {
    g_rt.apply_morphs(g_par_pos, pointvec);
    while (!__atomic_load_n(&g_skel_pass_done, __ATOMIC_ACQUIRE)) {}
    g_rt.update_skeleton_side(1);   /* ... the other's on the second core */
  }
}
void par_skin_bones(void *, int part) { g_rt.write_skin_bones(g_skin, *g_par_root, part, 2); }
void par_skin_mix(void *, int part) { g_rt.write_skin_mix(g_skin, part, 2); }

Mat4 view_matrix(mmdrt::V3 eye, mmdrt::V3 goal, mmdrt::V3 up) {
  using namespace mmdrt;
  const V3 t = nrm(eye - goal), r = nrm(crossv(up * -1.f, t)), s = crossv(t, r);
  Mat4 m;
  m.set(0, r.x); m.set(4, r.y); m.set(8, r.z);
  m.set(1, s.x); m.set(5, s.y); m.set(9, s.z);
  m.set(2, t.x); m.set(6, t.y); m.set(10, t.z);
  return m * translation(Vec3{-eye.x, -eye.y, -eye.z});
}
}  // namespace

bool Scene::bind_blob(const uint8_t *blob, uint32_t len) {
#ifdef MMD_BLOB
  return mmd_blob_bind(blob, len, MMD_BLOB_ID);
#else
  (void)blob; (void)len;
  return true;
#endif
}
uint32_t Scene::blob_id() {
#ifdef MMD_BLOB
  return MMD_BLOB_ID;
#else
  return 0;
#endif
}
uint32_t Scene::blob_bytes() {
#ifdef MMD_BLOB
  return MMD_BLOB_BYTES;
#else
  return 0;
#endif
}

unsigned Scene::physics_rows_bytes() { return PHYS_ROWS_SHARED ? mmdrt::Runtime::kRowsBytes : 0; }
void Scene::set_physics_rows(void *rows) {
#if PHYS_ROWS_SHARED
  g_rt.rows = static_cast<mmdrt::Runtime::PRow *>(rows);
#else
  (void)rows;
#endif
}

const Mat4 *Scene::skin() const { return g_skin; }
Vec3 Scene::shadow_center() const {
  const mmdrt::V3 c = g_rt.wpos[MMD_NB > 1 ? 1 : 0];   /* センター in PMX convention */
  return Vec3{c.x, c.y, c.z};
}

bool Scene::init(float start_s, Workers *workers) {
  model_.nverts = MMD_NV;
  model_.nfaces = MMD_NF;
  model_.nmaterials = MMD_NMAT;
  model_.ntextures = MMD_NTEX;
  model_.nmorphs = MMD_NMORPH;
  model_.rest_positions = pointvec;
  model_.faces = polyvec;
  model_.uvs = point_uv;
  model_.skin_index = bone_index;
  model_.materials = materiallist;
  model_.textures = texturelist;
  model_.morphs = mmd_morphs;
  model_.morph_items = mmd_morph_items;

  start_s_ = start_s;
  workers_ = workers;
  g_workers = workers;
  g_rt.clock_us = now_us;
  g_rt.init();
  g_rt.par = workers && workers->parts() == 2 ? par_hook : nullptr;   /* the runtime splits in two halves */
  /* morph working copy of the vertices (PSRAM): the renderer reads positions from it */
  pos_ = mem::alloc_array<Vec3>(MMD_NV, Region::Large);
  if (!pos_) return false;
  memcpy(pos_, pointvec, sizeof(Vec3) * MMD_NV);
  model_.rest_positions = pos_;   /* identical at init; the mesh preparation hashes these */
  for (int e = 0; e < kNExpr; e++)
    for (int k = 0; k < 3; k++) g_expr_idx[e][k] = kExprSets[e][k] ? (int16_t)g_rt.find_morph(kExprSets[e][k]) : -1;
  g_m_blink = (int16_t)g_rt.find_morph("まばたき");
  g_m_a = (int16_t)g_rt.find_morph("あ");
  return true;
}

void Scene::print_summary(int (*print)(const char *, ...)) const {
  print("model verts=%d tris=%d bones=%d mixed=%d morphs=%d rigid=%d dyn=%d bonekeys=%d morphkeys=%d camkeys=%d runtime=%dB skin=%dB\n",
        MMD_NV, MMD_NF, MMD_NB, MMD_NMIX, MMD_NMORPH, MMD_NRB, MMD_NDYN, MMD_NBKEY, MMD_NMKEY, MMD_NCKEY, (int)sizeof(g_rt),
        (int)sizeof(g_skin));
  print("physics rows %dB %s\n", (int)mmdrt::Runtime::kRowsBytes, PHYS_ROWS_SHARED ? "outside the runtime (shared)" : "inside the runtime");
}

void Scene::demo_morphs(float t) {
  for (int i = 0; i < MMD_NMORPH; i++) g_rt.morph_w[i] = 0;
  const int e = expr_ >= 0 ? expr_ : (int)(t / 4.f) % kNExpr;
  const float in = expr_ >= 0 ? 1.f : fminf(1.f, fmodf(t, 4.f) * 4.f);
  for (int k = 0; k < 3; k++) if (g_expr_idx[e][k] >= 0) g_rt.morph_w[g_expr_idx[e][k]] = in;
  const float ph = fmodf(t, 3.3f);
  if (e != 1 && e != 3 && ph < 0.24f && g_m_blink >= 0) g_rt.morph_w[g_m_blink] = 1.f - fabsf(ph - 0.12f) / 0.12f;
  if (e == 0 && g_m_a >= 0) {
    const float s = sinf(t * 9.f) * 0.5f + 0.5f;
    g_rt.morph_w[g_m_a] = 0.15f + 0.5f * s * s;
  }
}

void Scene::key(int k) {
  if (k == 'p') {
    g_rt.physics_on = !g_rt.physics_on;
    if (g_rt.physics_on) g_rt.physics_reset();
    printf("physics %s\n", g_rt.physics_on ? "on" : "off");
  }
  if (k == 'c') { use_vmd_camera = !use_vmd_camera; printf("vmd camera %s\n", use_vmd_camera ? "on" : "off"); }
  if (k == 'e') { expr_ = expr_ + 1 >= kNExpr ? -1 : expr_ + 1; printf("expression %d\n", expr_); }
  if (k == 's') speed = speed == 1.f ? 0.25f : 1.f;
}

float Scene::update(Mat4 &m, float fixed_dt) {
#if PHYS_ROWS_SHARED
  if (!g_rt.rows) g_rt.rows = static_cast<mmdrt::Runtime::PRow *>(mem::alloc(mmdrt::Runtime::kRowsBytes, Region::FastOrLarge));
#endif
  const int64_t now = now_us();
  float dt = fixed_dt > 0 ? fixed_dt : (last_us_ ? (now - last_us_) / 1e6f : 0.f);
  last_us_ = now;
  if (dt > 0.1f) dt = 0.1f;
  bool reset = false, first = false;
  if (t_s_ < 0.f) { t_s_ = start_s_; reset = true; first = true; }
  else if (warm_left_ == 0) t_s_ += dt * speed;   /* hold the first pose while warming up */
  float f = t_s_ * 30.f;
  if (f > MMD_LAST_FRAME) {
    t_s_ = 0; f = 0; reset = true;
    /* key cursors straight back to the start (stepping each track back key by key cost ~10 ms) */
    memset(g_rt.cur, 0, sizeof(g_rt.cur));
    memset(g_rt.mcur, 0, sizeof(g_rt.mcur));
    g_rt.ccur = 0;
  }
  const int64_t a = now_us();
  g_par_f = f;
  par2(par_motion);
  if (!g_rt.has_morph_track) demo_morphs(t_s_);
  const int64_t b = now_us();
  __atomic_store_n(&g_skel_pass_done, 0, __ATOMIC_RELAXED);
  g_par_pos = pos_;
  par2(par_skel_morph);
  const int64_t c = now_us();
  if (reset) {
    g_rt.physics_reset();
    /* MMDAnimationHelper's warmup: 60 x 1/60 s in the current pose. At start-up at once; after a loop
       restart 3 steps a frame over 20 frames (all at once was a 124 ms frame on the ESP32) */
    if (first) g_rt.physics_warmup(60);
    else warm_left_ = 60;
  }
  /* real time: at most 2 sub-steps (2 x 1/60 s covers 33 ms frames; a third only slowed the next frame) */
  g_rt.max_steps = fixed_dt > 0 ? 3 : 2;
  if (reset && !first) {
    /* the restart frame only resets; warmup starts next frame */
  } else if (warm_left_ > 0) {
    const int n = warm_left_ < 3 ? warm_left_ : 3;
    g_rt.physics_warmup(n);
    warm_left_ -= n;
  } else {
    g_rt.physics(dt * speed);
  }
  const int64_t d = now_us();
  const mmdrt::Camera cam = g_rt.camera(f);
  if (cam.valid && use_vmd_camera) {
    using namespace mmdrt;
    /* three.js MMDLoader: Euler XYZ of the negated VMD angles; the eye orbits the interest point */
    const Q r = mul(mul(axis_angle(v3(1, 0, 0), -cam.rot.x), axis_angle(v3(0, 1, 0), -cam.rot.y)), axis_angle(v3(0, 0, 1), -cam.rot.z));
    const V3 eye = cam.center + rot(r, v3(0, 0, cam.dist));
    const float fovy = atanf(2.f * tanf(cam.fov_deg * 3.14159265f / 360.f)) / 3.14159265f;
    m = perspective(fovy, float(cfg::kHeight) / cfg::kWidth, cfg::kZNear, 200.f) * view_matrix(eye, cam.center, rot(r, v3(0, 1, 0)));
  }
  g_par_root = &m;
  par2(par_skin_bones);
  par2(par_skin_mix);
  const int64_t e = now_us();
  prof_motion_ += b - a; prof_skel_ += c - b; prof_phys_ += d - c; prof_skin_ += e - d;
  return t_s_;
}

void Scene::print_profile(int frames, int (*print)(const char *, ...)) {
  print("MMD_PROF2 pass=%.3f ik0=%.3f ik1=%.3f step0=%.3f step1=%.3f ms\n", g_rt.pass_us / 1e3 / frames,
        g_rt.side_us[0] / 1e3 / frames, g_rt.side_us[1] / 1e3 / frames, g_rt.step_us[0] / 1e3 / frames, g_rt.step_us[1] / 1e3 / frames);
  g_rt.pass_us = g_rt.side_us[0] = g_rt.side_us[1] = g_rt.step_us[0] = g_rt.step_us[1] = 0;
  print("MMD_PROF motion=%.3f skel+ik=%.3f phys=%.3f morph+skin=%.3f ms\n", prof_motion_ / 1e3 / frames,
        prof_skel_ / 1e3 / frames, prof_phys_ / 1e3 / frames, prof_skin_ / 1e3 / frames);
  prof_motion_ = prof_skel_ = prof_phys_ = prof_skin_ = 0;
}

}  // namespace mmd
