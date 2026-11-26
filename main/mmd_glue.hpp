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
static int64_t g_prof_motion, g_prof_skel, g_prof_phys, g_prof_skin;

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

/* m: orbit camera (projection*view); replaced by the VMD camera when the motion has one.
   fixed_dt > 0: deterministic stepping (PNG renders). */
static float mmd_frame_update(Matrix4 &m, float fixed_dt) {
  static float t_s = -1.f; static int64_t last = 0;
  int64_t now = mmd_now_us();
  float dt = fixed_dt > 0 ? fixed_dt : (last ? (now - last) / 1e6f : 0.f);
  last = now;
  if (dt > 0.1f) dt = 0.1f;
  bool reset = false;
  if (t_s < 0.f) { t_s = g_mmd_start_s; reset = true; }
  else t_s += dt * g_anim_speed;
  float f = t_s * 30.f;
  if (f > MMD_LAST_FRAME) { t_s = 0; f = 0; reset = true; }
  int64_t a = mmd_now_us();
  g_rt.eval_motion(f);
  if (!g_rt.has_morph_track) mmd_demo_morphs(t_s);
  int64_t b = mmd_now_us();
  g_rt.update_skeleton();
  int64_t c = mmd_now_us();
  if (reset) {
    g_rt.physics_reset();
    g_rt.physics_warmup(60);   /* MMDAnimationHelper: warmup 60 x 1/60 s in the current pose */
  }
  g_rt.physics(dt * g_anim_speed);
  int64_t d = mmd_now_us();
  g_rt.apply_morphs(g_vpos, pointvec);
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
  g_rt.write_skin(boneworld, m);
  int64_t e = mmd_now_us();
  g_prof_motion += b - a; g_prof_skel += c - b; g_prof_phys += d - c; g_prof_skin += e - d;
  return t_s;
}

static void mmd_prof_print(int frames) {
  printf("MMD_PROF motion=%.3f skel+ik=%.3f phys=%.3f morph+skin=%.3f ms\n", g_prof_motion / 1e3 / frames,
         g_prof_skel / 1e3 / frames, g_prof_phys / 1e3 / frames, g_prof_skin / 1e3 / frames);
  g_prof_motion = g_prof_skel = g_prof_phys = g_prof_skin = 0;
}
