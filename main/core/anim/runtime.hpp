/*
 * Small MMD runtime for the scanline renderer (PC + ESP32).
 *
 * Mirrors what three.js' MMDAnimationHelper does, in a form that fits a microcontroller:
 *   - VMD bone / morph / camera tracks with MMD's cubic-bezier interpolation
 *     (same scheme as three.js CubicBezierInterpolation)
 *   - 付与 (grant) rotation, CCD IK with per-link angle limits (three.js CCDIKSolver)
 *   - vertex morphs (expressions)
 *   - physics: a compact Bullet-style rigid body world modelled on three.js MMDPhysics
 *     (rigid bodies with inertia, btGeneric6DofSpringConstraint-like joints, sequential
 *     impulse solver, capsule-approximated contacts with PMX group/mask filtering)
 *
 * Include the generated model header before this file: its MMD_N* constants size the tables. Only
 * core/anim/scene.cpp does (see there); everything else reaches the runtime through mmd::Scene.
 */
#pragma once
#include <math.h>
#include "../math/fastmath.hpp"
#include <string.h>
#include "../model/mmd_types.h"
#include "../math/mat4.hpp"
#include "../config_defs.h"   /* PHYS_ROWS_SHARED */

#ifndef MMD_IK_MAXLOOP
#define MMD_IK_MAXLOOP 255
#endif
#ifndef MMD_RT_ATTR
#define MMD_RT_ATTR
#endif

namespace mmdrt {
using Matrix4 = mmd::Mat4;

struct V3 { float x, y, z; };
static inline V3 v3(float x, float y, float z) { V3 r = {x, y, z}; return r; }
static inline V3 v3(const float *p) { V3 r = {p[0], p[1], p[2]}; return r; }
static inline V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 crossv(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline float len(V3 a) { return fsqrt(dot(a, a)); }
static inline V3 nrm(V3 a) { float l = len(a); return l > 1e-12f ? a * frecip(l) : v3(0, 1, 0); }

struct Q { float x, y, z, w; };
static inline Q q4(float x, float y, float z, float w) { Q r = {x, y, z, w}; return r; }
static inline Q q4(const float *p) { return q4(p[0], p[1], p[2], p[3]); }
static const Q QI = {0, 0, 0, 1};
static inline Q mul(Q a, Q b) {
  return q4(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}
static inline Q conj(Q q) { return q4(-q.x, -q.y, -q.z, q.w); }
static inline Q qn(Q q) {
  float l2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (l2 < 1e-24f) return QI;
  float l = frsqrt(l2); return q4(q.x * l, q.y * l, q.z * l, q.w * l);
}
static inline V3 rot(Q q, V3 v) {  /* q v q* */
  V3 u = v3(q.x, q.y, q.z);
  V3 t = crossv(u, v) * 2.f;
  return v + t * q.w + crossv(u, t);
}
static inline Q axis_angle(V3 ax, float a) { float s = sinf(a * .5f); return q4(ax.x * s, ax.y * s, ax.z * s, cosf(a * .5f)); }
static inline Q slerp(Q a, Q b, float t) {
  float c = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  if (c < 0) { b = q4(-b.x, -b.y, -b.z, -b.w); c = -c; }
  float k0, k1;
  if (c > 0.9995f) { k0 = 1.f - t; k1 = t; }
  else { float th = acosf(c), s = frecip(sinf(th)); k0 = sinf((1.f - t) * th) * s; k1 = sinf(t * th) * s; }
  return qn(q4(a.x * k0 + b.x * k1, a.y * k0 + b.y * k1, a.z * k0 + b.z * k1, a.w * k0 + b.w * k1));
}
/* shortest rotation taking unit vector a onto unit vector b */
static inline Q from_to(V3 a, V3 b) {
  float c = dot(a, b);
  if (c < -0.99999f) { V3 ax = fabsf(a.x) < .9f ? crossv(a, v3(1, 0, 0)) : crossv(a, v3(0, 1, 0)); return axis_angle(nrm(ax), 3.14159265f); }
  V3 x = crossv(a, b);
  return qn(q4(x.x, x.y, x.z, 1.f + c));
}

/* MMD bezier: control points (x1,y1),(x2,y2) in 0..127, solve x(s)=t by bisection, return y(s) */
static inline float bezier(int ix1, int iy1, int ix2, int iy2, float t) {
  if (ix1 == iy1 && ix2 == iy2) return t;
  float x1 = ix1 * (1.f / 127.f), y1 = iy1 * (1.f / 127.f), x2 = ix2 * (1.f / 127.f), y2 = iy2 * (1.f / 127.f);
  float lo = 0.f, hi = 1.f, s = t;
  for (int i = 0; i < 14; i++) {
    float is = 1.f - s;
    float x = 3.f * is * is * s * x1 + 3.f * is * s * s * x2 + s * s * s;
    if (fabsf(x - t) < 1e-4f) break;
    if (x < t) lo = s; else hi = s;
    s = (lo + hi) * .5f;
  }
  float is = 1.f - s;
  return 3.f * is * is * s * y1 + 3.f * is * s * s * y2 + s * s * s;
}

static inline Matrix4 to_mat(Q q, V3 t) {
  return Matrix4(1.f - 2.f * (q.y * q.y + q.z * q.z), 2.f * (q.x * q.y + q.w * q.z), 2.f * (q.x * q.z - q.w * q.y), 0.f,
                 2.f * (q.x * q.y - q.w * q.z), 1.f - 2.f * (q.x * q.x + q.z * q.z), 2.f * (q.y * q.z + q.w * q.x), 0.f,
                 2.f * (q.x * q.z + q.w * q.y), 2.f * (q.y * q.z - q.w * q.x), 1.f - 2.f * (q.x * q.x + q.y * q.y), 0.f,
                 t.x, t.y, t.z, 1.f);
}

struct Camera { V3 center; V3 rot; float dist; float fov_deg; bool valid; };

class Runtime {
public:
  /* per bone */
  V3 off[MMD_NB];            /* rest offset from parent */
  V3 kpos[MMD_NB];           /* motion translation */
  Q krot[MMD_NB];            /* motion rotation (after grant / IK) */
  Q wrot[MMD_NB];            /* world */
  V3 wpos[MMD_NB];
  uint16_t order[MMD_NB];    /* deform order (layer, index) */
  uint8_t nik_desc[MMD_NIK > 0 ? MMD_NIK : 1];
  uint16_t ik_desc[MMD_NIK > 0 ? MMD_NIK : 1][24];   /* bones to refresh after solving an IK */
  uint8_t ik_path_n[MMD_NIK > 0 ? MMD_NIK : 1];
  uint16_t ik_path[MMD_NIK > 0 ? MMD_NIK : 1][12];   /* top link .. effector, for in-loop refresh */
  bool ik_phys[MMD_NIK > 0 ? MMD_NIK : 1];           /* chain is simulated: skip while physics on */
  uint16_t phys_desc[MMD_NB]; int nphys_desc;        /* non-physics bones below a physics bone */
  uint32_t cur[MMD_NBTRACK > 0 ? MMD_NBTRACK : 1];

  /* morphs */
  float morph_w[MMD_NMORPH];
  bool has_morph_track;
  uint32_t mcur[MMD_NMTRACK > 0 ? MMD_NMTRACK : 1];
  uint32_t touched[(MMD_NV + 31) / 32]; uint16_t touched_list[MMD_NMORPHV]; int ntouched;   /* bitset + list: keeps internal RAM small */


  uint32_t ccur;

  void init() {
    for (int i = 0; i < MMD_NB; i++) {
      const mmd_bone_t &b = mmd_bones[i];
      off[i] = b.parent >= 0 ? v3(b.pos) - v3(mmd_bones[b.parent].pos) : v3(b.pos);
      kpos[i] = v3(0, 0, 0); krot[i] = QI;
    }
    /* deform order: bones whose parent/grant come later are pushed back (layer emulation) */
    int lay[MMD_NB];
    for (int i = 0; i < MMD_NB; i++) lay[i] = 0;
    for (int pass = 0; pass < 4; pass++)
      for (int i = 0; i < MMD_NB; i++) {
        const mmd_bone_t &b = mmd_bones[i];
        if (b.flags & MMD_IK) lay[i] = lay[i] < 1 ? 1 : lay[i];
        if (b.parent >= 0 && lay[b.parent] > lay[i]) lay[i] = lay[b.parent];
        if (b.grant >= 0 && (b.grant > i || lay[b.grant] > lay[i])) lay[i] = lay[b.grant] + (b.grant > i ? 1 : 0);
      }
    int n = 0;
    for (int l = 0; l < 8; l++) for (int i = 0; i < MMD_NB; i++) if (lay[i] == l) order[n++] = i;

    /* IK helper lists */
    for (int k = 0; k < MMD_NIK; k++) {
      const mmd_ik_t &ik = mmd_iks[k];
      uint8_t mark[MMD_NB]; memset(mark, 0, sizeof(mark));
      ik_phys[k] = false;
      for (int l = 0; l < ik.nlink; l++) {
        int lb = mmd_ik_links[ik.link_start + l].bone;
        mark[lb] = 1;
        if (mmd_bones[lb].flags & MMD_PHYS) ik_phys[k] = true;
      }
      nik_desc[k] = 0;
      for (int o = 0; o < MMD_NB; o++) {
        int i = order[o]; int p = mmd_bones[i].parent;
        if (!mark[i] && p >= 0 && mark[p]) mark[i] = 1;
        if (mark[i] && nik_desc[k] < 24) ik_desc[k][nik_desc[k]++] = i;
      }
      /* path effector -> top link */
      int top = mmd_ik_links[ik.link_start + ik.nlink - 1].bone, tmp[12], m = 0;
      for (int b = ik.effector; b >= 0 && m < 12; b = mmd_bones[b].parent) { tmp[m++] = b; if (b == top) break; }
      ik_path_n[k] = m;
      for (int j = 0; j < m; j++) ik_path[k][j] = tmp[m - 1 - j];
    }
    /* IK sides: IKs whose bones (links and everything below them) nothing else depends on are solved
       after the ordered pass, one group per core. IKs sharing bones (a leg and its toe) form a group;
       each group keeps the deform order. Anything uncertain stays in the ordered pass. */
    {
      static uint8_t aff[MMD_NIK > 0 ? MMD_NIK : 1][MMD_NB];
      int grp[MMD_NIK > 0 ? MMD_NIK : 1];
      for (int k = 0; k < MMD_NIK; k++) {
        const mmd_ik_t &ik = mmd_iks[k];
        ik_lim_c[k] = ik.limit < 3.14159f ? cosf(ik.limit) : -2.f; ik_lim_hs[k] = sinf(ik.limit * .5f); ik_lim_hc[k] = cosf(ik.limit * .5f);
        memset(aff[k], 0, MMD_NB);
        for (int j = 0; j < nik_desc[k]; j++) aff[k][ik_desc[k][j]] = 1;
        ik_side[k] = -1; grp[k] = -1;
        bool ok = !ik_phys[k] && nik_desc[k] < 24;
        for (int i = 0; ok && i < MMD_NB; i++) {
          const mmd_bone_t &b = mmd_bones[i];
          if (aff[k][i]) continue;
          if (b.grant >= 0 && aff[k][b.grant]) ok = false;           /* granted from a moved bone */
          if (b.parent >= 0 && aff[k][b.parent]) ok = false;         /* child left out (cannot be) */
        }
        if (aff[k][ik.bone]) ok = false;
        if (ok) grp[k] = k;
      }
      for (int k = 0; k < MMD_NIK; k++) for (int j = 0; j < k; j++) {   /* overlapping sets: one group */
        if (grp[k] < 0 || grp[j] < 0) continue;
        bool share = false;
        for (int i = 0; i < MMD_NB && !share; i++) share = (aff[k][i] && aff[j][i]) || (i == mmd_iks[k].bone && aff[j][i]) || (i == mmd_iks[j].bone && aff[k][i]);
        if (share) { int g = grp[k]; for (int q = 0; q < MMD_NIK; q++) if (grp[q] == g) grp[q] = grp[j]; }
      }
      /* a deferred IK's target must not move under another group's IK */
      for (int k = 0; k < MMD_NIK; k++) for (int j = 0; j < MMD_NIK; j++)
        if (grp[k] >= 0 && j != k && grp[j] != grp[k] && aff[j][mmd_iks[k].bone]) grp[k] = -1;
      /* an IK left in the ordered pass must not read a deferred IK's bones (target, chain) */
      for (int j = 0; j < MMD_NIK; j++) {
        if (grp[j] >= 0) continue;
        for (int k = 0; k < MMD_NIK; k++) {
          if (grp[k] < 0) continue;
          bool uses = aff[k][mmd_iks[j].bone];
          for (int q = 0; q < ik_path_n[j] && !uses; q++) uses = aff[k][ik_path[j][q]];
          if (uses) { int g = grp[k]; for (int q = 0; q < MMD_NIK; q++) if (grp[q] == g) grp[q] = -1; }
        }
      }
      int ng = 0, gid[MMD_NIK > 0 ? MMD_NIK : 1];
      for (int k = 0; k < MMD_NIK; k++) gid[k] = -1;
      for (int k = 0; k < MMD_NIK; k++) if (grp[k] >= 0) {
        int g = -1; for (int j = 0; j < k; j++) if (grp[j] == grp[k]) g = gid[j];
        gid[k] = g >= 0 ? g : ng++;
      }
      for (int s2 = 0; s2 < 2; s2++) nik_side[s2] = 0;
      if (ng >= 2)
        for (int o = 0; o < MMD_NB; o++)          /* each side in deform order of the IK bones */
          for (int k = 0; k < MMD_NIK; k++)
            if (gid[k] >= 0 && mmd_iks[k].bone == order[o]) { ik_side[k] = gid[k] & 1; ik_side_list[gid[k] & 1][nik_side[gid[k] & 1]++] = k; }
    }
    /* bones under physics bones */
    {
      uint8_t mark[MMD_NB]; memset(mark, 0, sizeof(mark));
      nphys_desc = 0;
      for (int o = 0; o < MMD_NB; o++) {
        int i = order[o]; int p = mmd_bones[i].parent;
        if (mmd_bones[i].flags & MMD_PHYS) { mark[i] = 1; continue; }
        if (p >= 0 && mark[p]) { mark[i] = 1; phys_desc[nphys_desc++] = i; }
      }
    }
    memset(cur, 0, sizeof(cur));
    memset(mcur, 0, sizeof(mcur));
    ccur = 0;
    for (int i = 0; i < MMD_NMORPH; i++) morph_w[i] = 0;
    has_morph_track = MMD_NMKEY > 0;
    memset(touched, 0, sizeof(touched)); ntouched = 0;
    physics_on = MMD_NDYN > 0;
    acc = 0; nsteps_frame = 0; nrows_[0] = nrows_[1] = 0;
    physics_setup();
  }

  /* ---------------------------------------------------------------- motion */
  MMD_RT_ATTR void eval_motion(float f) { eval_motion_part(f, 0, 1); }
  /* tracks are independent: worker `part` of `nparts` takes every nparts-th bone track (interleaved:
     halves were 0.3 ms apart on the ESP32, the busy tracks cluster); worker 0 also does the morph tracks */
  MMD_RT_ATTR void eval_motion_part(float f, int part, int nparts) {
    for (int t = part; t < MMD_NBTRACK; t += nparts) {
      const mmd_track_t &tr = mmd_btracks[t];
      const mmd_bone_key_t *k = mmd_bkeys + tr.start;
      uint32_t c = cur[t];
      while (c > 0 && k[c].frame > f) c--;
      while (c + 1 < tr.count && k[c + 1].frame <= f) c++;
      cur[t] = c;
      int b = tr.id;
      if (c + 1 >= tr.count || k[c].frame > f) {
        kpos[b] = v3(k[c].pos); krot[b] = q4(k[c].rot);
        continue;
      }
      const mmd_bone_key_t &a = k[c], &z = k[c + 1];
      /* keys less than 1.5 frames apart are a cut: hold (three.js CubicBezierInterpolation) */
      float t0 = z.frame - a.frame < 1.5f ? 0.f : fdiv(f - a.frame, (float)(z.frame - a.frame));
      const uint8_t *ip = z.interp;   /* interpolation lives on the later key */
      float tx = bezier(ip[0], ip[4], ip[8], ip[12], t0);
      float ty = bezier(ip[1], ip[5], ip[9], ip[13], t0);
      float tz = bezier(ip[2], ip[6], ip[10], ip[14], t0);
      float tr_ = bezier(ip[3], ip[7], ip[11], ip[15], t0);
      kpos[b] = v3(a.pos[0] + (z.pos[0] - a.pos[0]) * tx, a.pos[1] + (z.pos[1] - a.pos[1]) * ty,
                   a.pos[2] + (z.pos[2] - a.pos[2]) * tz);
      krot[b] = slerp(q4(a.rot), q4(z.rot), tr_);
    }
    if (has_morph_track && part == 0) {
      for (int t = 0; t < MMD_NMTRACK; t++) {
        const mmd_track_t &tr = mmd_mtracks[t];
        const mmd_morph_key_t *k = mmd_mkeys + tr.start;
        uint32_t c = mcur[t];
        while (c > 0 && k[c].frame > f) c--;
        while (c + 1 < tr.count && k[c + 1].frame <= f) c++;
        mcur[t] = c;
        float w = k[c].w;
        if (c + 1 < tr.count && k[c].frame <= f) w += (k[c + 1].w - k[c].w) * (f - k[c].frame) / (float)(k[c + 1].frame - k[c].frame);
        morph_w[tr.id] = w;
      }
    }
  }

  /* ---------------------------------------------------------------- skeleton */
  MMD_RT_ATTR inline void world1(int i) {
    const mmd_bone_t &b = mmd_bones[i];
    Q r = krot[i];
    if ((b.flags & MMD_GRANT_ROT) && b.grant >= 0) r = mul(r, slerp(QI, krot[b.grant], b.grant_ratio));
    V3 t = off[i] + kpos[i];
    if ((b.flags & MMD_GRANT_MOVE) && b.grant >= 0) t = t + kpos[b.grant] * b.grant_ratio;
    if (b.parent >= 0) { wrot[i] = mul(wrot[b.parent], r); wpos[i] = wpos[b.parent] + rot(wrot[b.parent], t); }
    else { wrot[i] = r; wpos[i] = t; }
  }

  MMD_RT_ATTR void clamp_link(const mmd_ik_link_t &l, Q &q) {
    int axes = (l.lo[0] != 0 || l.hi[0] != 0) + (l.lo[1] != 0 || l.hi[1] != 0) + (l.lo[2] != 0 || l.hi[2] != 0);
    if (axes == 1) {  /* single hinge (knees): project onto that axis, then clamp the angle */
      int a = (l.lo[0] != 0 || l.hi[0] != 0) ? 0 : (l.lo[1] != 0 || l.hi[1] != 0) ? 1 : 2;
      if (l.lo[a] >= -3.14159265f && l.hi[a] <= 3.14159265f) {
        /* trig-free: the projected (sin, cos) of the half angle is (c, w) normalised, folded to cos >= 0
           (the angle wrapped into [-pi, pi]); there sin is monotonic in the angle, so the limits compare
           as sin(limit/2) (cached per link) */
        const int li = (int)(&l - mmd_ik_links);
        if (!lk_trig_ok[li]) {
          lk_trig[li][0] = sinf(l.lo[a] * .5f); lk_trig[li][1] = cosf(l.lo[a] * .5f);
          lk_trig[li][2] = sinf(l.hi[a] * .5f); lk_trig[li][3] = cosf(l.hi[a] * .5f);
          lk_trig_ok[li] = 1;
        }
        float c = a == 0 ? q.x : a == 1 ? q.y : q.z, w = q.w, n2 = c * c + w * w, s = 0.f, co = 1.f;
        if (n2 > 1e-24f) { float r = frsqrt(n2); s = c * r; co = w * r; if (co < 0.f) { s = -s; co = -co; } }
        if (s < lk_trig[li][0]) { s = lk_trig[li][0]; co = lk_trig[li][1]; }
        if (s > lk_trig[li][2]) { s = lk_trig[li][2]; co = lk_trig[li][3]; }
        q = q4(a == 0 ? s : 0, a == 1 ? s : 0, a == 2 ? s : 0, co);
        return;
      }
      float c = a == 0 ? q.x : a == 1 ? q.y : q.z;
      float ang = 2.f * atan2f(c, q.w);
      if (ang > 3.14159265f) ang -= 6.2831853f;
      if (ang < -3.14159265f) ang += 6.2831853f;
      if (ang < l.lo[a]) ang = l.lo[a];
      if (ang > l.hi[a]) ang = l.hi[a];
      float s = sinf(ang * .5f);
      q = q4(a == 0 ? s : 0, a == 1 ? s : 0, a == 2 ? s : 0, cosf(ang * .5f));
      return;
    }
    /* general case: XYZ euler clamp */
    float sx = 2 * (q.w * q.x - q.y * q.z);
    float ex = asinf(sx > 1 ? 1 : sx < -1 ? -1 : sx);
    float ey = atan2f(2 * (q.w * q.y + q.x * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
    float ez = atan2f(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.x * q.x + q.z * q.z));
    ex = ex < l.lo[0] ? l.lo[0] : ex > l.hi[0] ? l.hi[0] : ex;
    ey = ey < l.lo[1] ? l.lo[1] : ey > l.hi[1] ? l.hi[1] : ey;
    ez = ez < l.lo[2] ? l.lo[2] : ez > l.hi[2] ? l.hi[2] : ez;
    q = mul(mul(axis_angle(v3(0, 1, 0), ey), axis_angle(v3(1, 0, 0), ex)), axis_angle(v3(0, 0, 1), ez));
  }

  enum { NIKLINK = sizeof(mmd_ik_links) / sizeof(mmd_ik_links[0]) };
  float lk_trig[NIKLINK][4]; uint8_t lk_trig_ok[NIKLINK] = {};   /* sin/cos of a hinge link's half limits */
  float ik_lim_c[MMD_NIK > 0 ? MMD_NIK : 1], ik_lim_hs[MMD_NIK > 0 ? MMD_NIK : 1], ik_lim_hc[MMD_NIK > 0 ? MMD_NIK : 1];   /* cos(limit), sin/cos(limit/2) per IK (set up once) */
  MMD_RT_ATTR void solve_ik(int k) {
    const mmd_ik_t &ik = mmd_iks[k];
    int loops = ik.loop < MMD_IK_MAXLOOP ? ik.loop : MMD_IK_MAXLOOP;
    for (int it = 0; it < loops; it++) {
      bool rotated = false;
      for (int l = 0; l < ik.nlink; l++) {
        const mmd_ik_link_t &lk = mmd_ik_links[ik.link_start + l];
        int b = lk.bone;
        Q inv = conj(wrot[b]);
        V3 ev = rot(inv, wpos[ik.effector] - wpos[b]);
        V3 tv = rot(inv, wpos[ik.bone] - wpos[b]);
        float le = len(ev), lt = len(tv);
        if (le < 1e-6f || lt < 1e-6f) continue;
        ev = ev * frecip(le); tv = tv * frecip(lt);
        float c = dot(ev, tv);
        if (c > 0.999999f) continue;
        V3 ax = crossv(ev, tv);
        if (len(ax) < 1e-8f) continue;
        /* the full turn ev -> tv is from_to() (no trig); past the per-step limit, turn by the limit */
        Q dq;
        if (c >= ik_lim_c[k]) dq = from_to(ev, tv);
        else { V3 n = nrm(ax); dq = q4(n.x * ik_lim_hs[k], n.y * ik_lim_hs[k], n.z * ik_lim_hs[k], ik_lim_hc[k]); }
        krot[b] = qn(mul(krot[b], dq));
        if (lk.haslimit) clamp_link(lk, krot[b]);
        for (int j = 0; j < ik_path_n[k]; j++) world1(ik_path[k][j]);
        rotated = true;
      }
      if (!rotated) break;
      V3 d = wpos[ik.effector] - wpos[ik.bone];
      if (dot(d, d) < 1e-8f) break;
    }
    for (int j = 0; j < nik_desc[k]; j++) world1(ik_desc[k][j]);
  }

  int8_t ik_side[MMD_NIK > 0 ? MMD_NIK : 1];          /* -1: solved in the ordered pass, else the worker */
  uint8_t ik_side_list[2][MMD_NIK > 0 ? MMD_NIK : 1]; int nik_side[2];
  /* update_skeleton in three parts: the ordered pass without the side IKs, then each side's IKs (on
     either worker; their bones are disjoint) */
  MMD_RT_ATTR void update_skeleton_pass() {
    const int64_t c0 = clock_us ? clock_us() : 0;
    update_skeleton_pass_body();
    if (clock_us) pass_us += clock_us() - c0;
  }
  MMD_RT_ATTR void update_skeleton_pass_body() {
    for (int o = 0; o < MMD_NB; o++) {
      int i = order[o];
      world1(i);
      if (mmd_bones[i].flags & MMD_IK) {
        for (int k = 0; k < MMD_NIK; k++)
          if (mmd_iks[k].bone == i && ik_side[k] < 0 && !(physics_on && ik_phys[k])) solve_ik(k);
      }
    }
  }
  MMD_RT_ATTR void update_skeleton_side(int side) {
    const int64_t c0 = clock_us ? clock_us() : 0;
    for (int q = 0; q < nik_side[side]; q++) { int k = ik_side_list[side][q]; if (!(physics_on && ik_phys[k])) solve_ik(k); }
    if (clock_us) side_us[side] += clock_us() - c0;
  }
  MMD_RT_ATTR void update_skeleton() {
    update_skeleton_pass();
    update_skeleton_side(0);
    update_skeleton_side(1);
  }

  /* ---------------------------------------------------------------- morphs */
  /* dst: working copy of the vertex positions (starts equal to base) */
  MMD_RT_ATTR void apply_morphs(fvector3_t *dst, const fvector3_t *base) {
    for (int i = 0; i < ntouched; i++) { int v = touched_list[i]; dst[v] = base[v]; touched[v >> 5] &= ~(1u << (v & 31)); }
    ntouched = 0;
    for (int m = 0; m < MMD_NMORPH; m++) {
      float w = morph_w[m];
      if (w < 0.001f && w > -0.001f) continue;
      const mmd_morph_item_t *it = mmd_morph_items + mmd_morphs[m].start;
      for (int j = 0; j < mmd_morphs[m].count; j++) {
        int v = it[j].v;
        if (!(touched[v >> 5] >> (v & 31) & 1)) { touched[v >> 5] |= 1u << (v & 31); touched_list[ntouched++] = v; }
        dst[v].x += it[j].d[0] * w; dst[v].y += it[j].d[1] * w; dst[v].z += it[j].d[2] * w;
      }
    }
  }
  int find_morph(const char *name) {
    for (int i = 0; i < MMD_NMORPH; i++) if (!strcmp(mmd_morphs[i].name, name)) return i;
    return -1;
  }

  /* ---------------------------------------------------------------- physics
   * A small Bullet-style rigid body world, following three.js MMDPhysics (ammo.js):
   *   - mode 0 bodies follow their bone (kinematic, mass 0, velocity from the motion)
   *   - mode 1/2 bodies are dynamic; mode 2 takes only the rotation back to the bone and is
   *     snapped to the bone position after each frame (MMDPhysics _setPositionFromBone)
   *   - joints = btGeneric6DofSpringConstraint: point lock + 3 angular rows from an XYZ euler
   *     decomposition of frameA^-1 * frameB with Bullet's axis construction, per-axis limits,
   *     angular springs towards 0
   *   - sequential impulse solver, 10 iterations, ERP 0.2, gravity -98, damping pow(1-d, h)
   *   - contacts: every shape approximated by a capsule (sphere = zero length), group/mask
   *     filtering like addRigidBody(1<<group, mask), joint-linked pairs skipped
   *   - time step like MMDPhysics._stepSimulation: fixed 1/65 s, at most 3 per frame; the
   *     leftover is carried and the bones see the state interpolated between the last two steps
   */
  struct PRow {
    uint8_t a, b;            /* body indices */
    V3 n;                    /* linear direction (B gets +n, A gets -n); zero for angular rows */
    V3 ja, jb;               /* angular jacobians (A side already negated) */
    V3 ia, ib;               /* invI * ja, invI * jb */
    float em, bias, lo, hi, acc;
    int16_t normal;          /* friction rows: index of their contact row, else -1; -2 = contact normal */
    float mu;
    float pbias, pacc;       /* split impulse: position error fixed with pseudo velocities */
    bool split;
    uint8_t kind;            /* ROW_LIN0..2: n is that axis and no clamp (locked joint axis), ROW_ANG: n = 0,
                                ROW_GEN: anything else (contacts, friction) */
  };
  enum { ROW_LIN0 = 0, ROW_ANG = 3, ROW_GEN = 4 };
  /* s rounded on its own (as when it multiplies an axis component of 1): keeps the specialised rows
     bit-identical to the generic ones under -ffp-contract=fast, where s would fuse into the update */
  static inline float fp_round(float s) {
#if defined(__XTENSA__)
    __asm__("" : "+f"(s));
#elif defined(__aarch64__)
    __asm__("" : "+w"(s));
#elif defined(__x86_64__)
    __asm__("" : "+x"(s));
#endif
    return s;
  }
  /* rows per worker: measured peak 92 over the whole Wavefile dance (cap 128 each) */
  enum { PMAX_CONTACTS = 40, PMAX_ROWS = 2 * 128, PMAX_PAIRS = MMD_NRB * (MMD_NRB - 1) / 2 };
  /* body state */
  V3 bp[MMD_NRB], bv[MMD_NRB], bw[MMD_NRB];
  V3 pv_[MMD_NRB], pw_[MMD_NRB];    /* split-impulse pseudo velocities (position correction only) */
  Q bq[MMD_NRB];
  float bim[MMD_NRB];               /* inverse mass (0 = kinematic) */
  float bdl[MMD_NRB], bda[MMD_NRB]; /* damping factors pow(1-d, PH), precomputed */
  V3 biI[MMD_NRB];                  /* inverse inertia, body frame (diagonal) */
  float bIw[MMD_NRB][9];            /* inverse inertia, world */
  V3 bseg[MMD_NRB]; float brad[MMD_NRB], bbound[MMD_NRB];   /* capsule half-segment (local), radius, bounding radius */
  V3 kp0[MMD_NRB], kp1[MMD_NRB]; Q kq0[MMD_NRB], kq1[MMD_NRB];   /* kinematic targets: last / this frame */
  V3 sp0[MMD_NRB]; Q sq0[MMD_NRB];  /* dynamic bodies one fixed step back (for interpolated output) */
  /* joints */
  V3 jfa_p[MMD_NJOINT], jfb_p[MMD_NJOINT]; Q jfa_q[MMD_NJOINT], jfb_q[MMD_NJOINT];
  float jacc[MMD_NJOINT][6];        /* warm start */
  /* collision pairs */
  uint8_t pairs[PMAX_PAIRS][2]; int npairs;
  int8_t pair_w[PMAX_PAIRS];        /* worker that owns the pair, -1 = dropped (crosses workers) */
  /* two workers (cores): each owns whole joint islands, its own half of the row buffer */
#if PHYS_ROWS_SHARED
  /* PMAX_ROWS rows of scratch owned by someone else (the ESP32 player: its z buffer's allocation). Only
     read and written inside a step: every step rebuilds them, the warm start lives in jacc */
  PRow *rows = nullptr;
#else
  PRow rows[PMAX_ROWS];
#endif
  int nrows_[2];
  static constexpr unsigned kRowsBytes = sizeof(PRow) * PMAX_ROWS;
  int8_t bwk[MMD_NRB];              /* worker of a dynamic body, -1 kinematic */
  int8_t jwk[MMD_NJOINT];
  int16_t jrowi[MMD_NJOINT][6];
  int nisland;
  /* optional parallel runner: run fn(ctx,1) on the other core and fn(ctx,0) here, then join */
  void (*par)(void (*fn)(void *, int), void *ctx) = nullptr;
  float cur_h;
  static void step_tramp(void *ctx, int part) { ((Runtime *)ctx)->step_part(part); }
  uint8_t phys_order[MMD_NRB]; int nphys_order;   /* dynamic bodies with a bone, in bone deform order */
  bool physics_on;
  float acc;
  int nsteps_frame;
#ifndef PHYS_INTERP_LEGACY
#define PHYS_INTERP_LEGACY 0   /* 1: the old physics interpolation weights (tools/bench_compare.sh only) */
#endif
#ifndef MMD_PHYS_HZ
#define MMD_PHYS_HZ 60   /* fixed physics step 1/MMD_PHYS_HZ s (three.js MMDPhysics: 65; 60 = two steps every 30 fps frame) */
#endif
  static constexpr float PH = 1.f / MMD_PHYS_HZ;
  float erp_joint = 0.2f;       /* Bullet default; three.js asks for STOP_ERP 0.475 but stock ammo.js ignores it */
  float erp_contact = 0.2f;     /* split-impulse penetration recovery */
  float erp_split = 0.8f;       /* split-impulse joint error recovery (Bullet erp2) */
  float last_h = PH;
#ifndef MMD_SOLVER_ITERS
#define MMD_SOLVER_ITERS 10   /* Bullet default (fewer: experiment, softer joints) */
#endif
#ifndef MMD_SPLIT_ITERS
#define MMD_SPLIT_ITERS 5
#endif
  int solver_iters = MMD_SOLVER_ITERS;
  int split_iters = MMD_SPLIT_ITERS;
  float max_push = 3.f;         /* cap on the penetration push speed (units/s) */

  static inline void mat_from_q(Q q, float *m) {  /* row-major 3x3 */
    m[0] = 1 - 2 * (q.y * q.y + q.z * q.z); m[1] = 2 * (q.x * q.y - q.w * q.z); m[2] = 2 * (q.x * q.z + q.w * q.y);
    m[3] = 2 * (q.x * q.y + q.w * q.z); m[4] = 1 - 2 * (q.x * q.x + q.z * q.z); m[5] = 2 * (q.y * q.z - q.w * q.x);
    m[6] = 2 * (q.x * q.z - q.w * q.y); m[7] = 2 * (q.y * q.z + q.w * q.x); m[8] = 1 - 2 * (q.x * q.x + q.y * q.y);
  }
  static inline V3 m3v(const float *m, V3 v) { return v3(m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z); }

  void physics_setup() {
    for (int i = 0; i < MMD_NRB; i++) {
      const mmd_rigid_t &r = mmd_rigids[i];
      float m = r.mode == 0 ? 0.f : r.mass;
      bim[i] = m > 0 ? 1.f / m : 0.f;
      bdl[i] = powf(1.f - (r.lin_damp < 1.f ? r.lin_damp : 1.f), PH);
      bda[i] = powf(1.f - (r.ang_damp < 1.f ? r.ang_damp : 1.f), PH);
      /* inertia like Bullet: sphere 2/5 m r^2, box m/3 (b^2+c^2), capsule ~ box(r, r+h/2, r) */
      float ex, ey, ez;
      if (r.shape == 0) { float I = 0.4f * m * r.size[0] * r.size[0]; ex = ey = ez = I; }
      else {
        float hx = r.size[0], hy = r.size[1], hz = r.size[2];
        if (r.shape == 2) { hx = r.size[0]; hy = r.size[0] + r.size[1] * .5f; hz = r.size[0]; }
        ex = m / 3.f * (hy * hy + hz * hz); ey = m / 3.f * (hx * hx + hz * hz); ez = m / 3.f * (hx * hx + hy * hy);
      }
      biI[i] = v3(ex > 0 ? 1.f / ex : 0, ey > 0 ? 1.f / ey : 0, ez > 0 ? 1.f / ez : 0);
      /* capsule approximation for contacts */
      if (r.shape == 0) { bseg[i] = v3(0, 0, 0); brad[i] = r.size[0]; }
      else if (r.shape == 2) { bseg[i] = v3(0, r.size[1] * .5f, 0); brad[i] = r.size[0]; }
      else {
        int ax = r.size[0] >= r.size[1] && r.size[0] >= r.size[2] ? 0 : r.size[1] >= r.size[2] ? 1 : 2;
        float o1 = r.size[(ax + 1) % 3], o2 = r.size[(ax + 2) % 3];
        float rad = o1 < o2 ? o1 : o2;
        float hl = r.size[ax] - rad; if (hl < 0) hl = 0;
        bseg[i] = v3(ax == 0 ? hl : 0, ax == 1 ? hl : 0, ax == 2 ? hl : 0); brad[i] = rad;
      }
      bbound[i] = brad[i] + len(bseg[i]);
    }
    for (int j = 0; j < MMD_NJOINT; j++) {
      const mmd_joint_t &jt = mmd_joints[j];
      const mmd_rigid_t &A = mmd_rigids[jt.a], &B = mmd_rigids[jt.b];
      Q jq = q4(jt.rot);
      jfa_q[j] = mul(conj(q4(A.rot)), jq); jfa_p[j] = rot(conj(q4(A.rot)), v3(jt.pos) - v3(A.pos));
      jfb_q[j] = mul(conj(q4(B.rot)), jq); jfb_p[j] = rot(conj(q4(B.rot)), v3(jt.pos) - v3(B.pos));
      for (int k = 0; k < 6; k++) jacc[j][k] = 0;
    }
    /* collision pairs: Bullet broadphase filter, no kinematic-kinematic, no joint-linked pairs,
       and (because shapes are approximated) none that already overlap in the rest pose */
    npairs = 0;
    for (int i = 0; i < MMD_NRB; i++) for (int k = i + 1; k < MMD_NRB; k++) {
      const mmd_rigid_t &A = mmd_rigids[i], &B = mmd_rigids[k];
      if (A.mode == 0 && B.mode == 0) continue;
      if (!((A.mask >> B.group) & 1) || !((B.mask >> A.group) & 1)) continue;
      bool linked = false;
      for (int j = 0; j < MMD_NJOINT; j++)
        if ((mmd_joints[j].a == i && mmd_joints[j].b == k) || (mmd_joints[j].a == k && mmd_joints[j].b == i)) linked = true;
      if (linked) continue;
      V3 ca, cb;
      if (capsule_closest(v3(A.pos), q4(A.rot), i, v3(B.pos), q4(B.rot), k, ca, cb) < brad[i] + brad[k]) continue;
      if (npairs < PMAX_PAIRS) { pairs[npairs][0] = i; pairs[npairs][1] = k; npairs++; }
    }
    /* joint islands (union-find over joints between dynamic bodies) */
    int uf[MMD_NRB];
    for (int i = 0; i < MMD_NRB; i++) uf[i] = i;
    for (int j = 0; j < MMD_NJOINT; j++) {
      int a = mmd_joints[j].a, b = mmd_joints[j].b;
      if (bim[a] == 0 || bim[b] == 0) continue;
      while (uf[a] != a) a = uf[a];
      while (uf[b] != b) b = uf[b];
      if (a != b) uf[b] = a;
    }
    int isl[MMD_NRB], root2isl[MMD_NRB];
    for (int i = 0; i < MMD_NRB; i++) root2isl[i] = -1;
    nisland = 0;
    for (int i = 0; i < MMD_NRB; i++) {
      isl[i] = -1;
      if (bim[i] == 0) continue;
      int r = i; while (uf[r] != r) r = uf[r];
      if (root2isl[r] < 0) root2isl[r] = nisland++;
      isl[i] = root2isl[r];
    }
    /* split islands over 2 workers: balance estimated rows, keep dynamic-dynamic pairs together */
    float load[MMD_NRB] = {0}; float cut[MMD_NRB][MMD_NRB > 16 ? 16 : MMD_NRB];
    int K = nisland < 16 ? nisland : 16;
    for (int i = 0; i < K; i++) for (int k = 0; k < K; k++) cut[i][k] = 0;
    for (int j = 0; j < MMD_NJOINT; j++) { int r = bim[mmd_joints[j].b] > 0 ? mmd_joints[j].b : mmd_joints[j].a; if (bim[r] > 0 && isl[r] < K) load[isl[r]] += 6; }
    for (int pi = 0; pi < npairs; pi++) {
      int a = pairs[pi][0], b = pairs[pi][1];
      /* likelihood of touching ~ how close the two shapes are in the rest pose */
      V3 ca, cb;
      float gap = capsule_closest(v3(mmd_rigids[a].pos), q4(mmd_rigids[a].rot), a, v3(mmd_rigids[b].pos), q4(mmd_rigids[b].rot), b, ca, cb) - brad[a] - brad[b];
      float w = 1.f / (1.f + gap * gap);
      if (bim[a] > 0 && bim[b] > 0) { if (isl[a] < K && isl[b] < K && isl[a] != isl[b]) { cut[isl[a]][isl[b]] += w; cut[isl[b]][isl[a]] += w; } }
      else { int d = bim[a] > 0 ? a : b; if (isl[d] < K) load[isl[d]] += 3.f * w; }
    }
    int best = 0; float bestc = 1e30f;
    for (int m = 0; m < (1 << K); m++) {
      float l0 = 0, l1 = 0, c = 0;
      for (int i = 0; i < K; i++) { if (m >> i & 1) l1 += load[i]; else l0 += load[i]; for (int k = i + 1; k < K; k++) if ((m >> i & 1) != (m >> k & 1)) c += cut[i][k]; }
      float sc = fabsf(l0 - l1) + 10.f * c;
      if (sc < bestc) { bestc = sc; best = m; }
    }
    for (int i = 0; i < MMD_NRB; i++) bwk[i] = bim[i] > 0 ? ((isl[i] < K ? (best >> isl[i]) & 1 : 0)) : -1;
    for (int j = 0; j < MMD_NJOINT; j++) { int a = mmd_joints[j].a, b = mmd_joints[j].b; jwk[j] = bwk[b] >= 0 ? bwk[b] : bwk[a]; }
    for (int pi = 0; pi < npairs; pi++) {
      int a = pairs[pi][0], b = pairs[pi][1];
      if (bwk[a] < 0) pair_w[pi] = bwk[b];
      else if (bwk[b] < 0) pair_w[pi] = bwk[a];
      else pair_w[pi] = bwk[a] == bwk[b] ? bwk[a] : -1;
    }
    /* write-back order */
    nphys_order = 0;
    for (int o = 0; o < MMD_NB; o++)
      for (int i = 0; i < MMD_NRB; i++)
        if (mmd_rigids[i].mode != 0 && mmd_rigids[i].bone == order[o]) phys_order[nphys_order++] = i;
  }

  /* closest points between the two capsule segments; returns their distance */
  float capsule_closest(V3 pa, Q qa, int ia, V3 pb, Q qb, int ib, V3 &ca, V3 &cb) {
    V3 ha = rot(qa, bseg[ia]), hb = rot(qb, bseg[ib]);
    V3 a0 = pa - ha, d1 = ha * 2.f, b0 = pb - hb, d2 = hb * 2.f, r = a0 - b0;
    float A = dot(d1, d1), E = dot(d2, d2), F = dot(d2, r), s = 0, t = 0;
    if (A < 1e-9f && E < 1e-9f) { s = t = 0; }
    else if (A < 1e-9f) { t = fdiv(F, E); t = t < 0 ? 0 : t > 1 ? 1 : t; }
    else {
      float C = dot(d1, r);
      if (E < 1e-9f) { s = fdiv(-C, A); s = s < 0 ? 0 : s > 1 ? 1 : s; }
      else {
        float Bv = dot(d1, d2), den = A * E - Bv * Bv;
        s = den > 1e-9f ? fdiv(Bv * F - C * E, den) : 0.f; s = s < 0 ? 0 : s > 1 ? 1 : s;
        t = fdiv(Bv * s + F, E);
        if (t < 0) { t = 0; s = fdiv(-C, A); s = s < 0 ? 0 : s > 1 ? 1 : s; }
        else if (t > 1) { t = 1; s = fdiv(Bv - C, A); s = s < 0 ? 0 : s > 1 ? 1 : s; }
      }
    }
    ca = a0 + d1 * s; cb = b0 + d2 * t;
    return len(cb - ca);
  }

  inline void body_from_bone(int r, V3 &p, Q &q) {
    const mmd_rigid_t &rb = mmd_rigids[r];
    int b = rb.bone;
    if (b < 0) { q = q4(rb.rot); p = v3(rb.pos); return; }
    q = mul(wrot[b], q4(rb.rot));
    p = wpos[b] + rot(wrot[b], v3(rb.pos) - v3(mmd_bones[b].pos));
  }
  /* MMDPhysics.reset(): every body to its bone, at rest */
  void physics_reset() {
    for (int r = 0; r < MMD_NRB; r++) {
      body_from_bone(r, bp[r], bq[r]);
      kp0[r] = kp1[r] = sp0[r] = bp[r]; kq0[r] = kq1[r] = sq0[r] = bq[r];
      bv[r] = bw[r] = v3(0, 0, 0);
    }
    for (int j = 0; j < MMD_NJOINT; j++) for (int k = 0; k < 6; k++) jacc[j][k] = 0;
    acc = 0;
  }
  /* MMDAnimationHelper warmup: n updates of 1/60 s in the current pose */
  void physics_warmup(int n) {
    for (int i = 0; i < n; i++) physics(1.f / 60.f);
  }

  /* returns the absolute row index, -1 when the worker's half is full */
  inline int add_row(int part, int a, int b, V3 n, V3 ja, V3 jb, float bias, float lo, float hi, float acc0, int16_t normal = -1, float mu = 0) {
    if (nrows_[part] >= PMAX_ROWS / 2) return -1;
    int idx = part * (PMAX_ROWS / 2) + nrows_[part]++;
    PRow &r = rows[idx];
    r.a = a; r.b = b; r.n = n; r.ja = ja; r.jb = jb;
    r.ia = m3v(bIw[a], ja); r.ib = m3v(bIw[b], jb);
    float k = (bim[a] + bim[b]) * dot(n, n) + dot(ja, r.ia) + dot(jb, r.ib);
    r.em = k > 1e-9f ? frecip(k) : 0.f;
    r.bias = bias; r.lo = lo; r.hi = hi; r.acc = acc0; r.normal = normal; r.mu = mu;
    r.pbias = 0; r.pacc = 0; r.split = false;
    r.kind = ROW_GEN;
    if (n.x == 0 && n.y == 0 && n.z == 0) r.kind = ROW_ANG;
    else if (normal == -1 && lo <= -1e30f && hi >= 1e30f) {
      const int nz = (n.x != 0) + (n.y != 0) + (n.z != 0);
      if (nz == 1 && (n.x == 1 || n.y == 1 || n.z == 1)) r.kind = (uint8_t)(n.x == 1 ? 0 : n.y == 1 ? 1 : 2);
    }
    return idx;
  }
  /* position errors (joint gaps, limit overshoot, penetration) go through the split-impulse
     pass so that correcting them never feeds the real velocities (no stretch-and-snap) */
  inline void set_split(int i, float err) {
    if (i < 0) return;
    float pb = erp_split * err / last_h;
    if (pb > max_push) pb = max_push; else if (pb < -max_push) pb = -max_push;
    rows[i].pbias = pb; rows[i].split = true; rows[i].bias = 0;
  }
  inline void apply_row(const PRow &r, float d) {
    if (bim[r.a] > 0) { bv[r.a] = bv[r.a] - r.n * (bim[r.a] * d); bw[r.a] = bw[r.a] + r.ia * d; }
    if (bim[r.b] > 0) { bv[r.b] = bv[r.b] + r.n * (bim[r.b] * d); bw[r.b] = bw[r.b] + r.ib * d; }
  }

  MMD_RT_ATTR void physics_step(float h, float alpha) {
    const float erp = erp_joint, ih = 1.f / h;
    (void)erp; last_h = h; cur_h = h;
    /* kinematic bodies: interpolate between the frame poses, velocity from the motion */
    for (int r = 0; r < MMD_NRB; r++) {
      if (bim[r] > 0) { sp0[r] = bp[r]; sq0[r] = bq[r]; continue; }
      V3 p = kp0[r] + (kp1[r] - kp0[r]) * alpha;
      Q q = kq1[r];
      if (alpha < 1.f) {   /* nlerp: frame-to-frame rotations are small */
        Q a = kq0[r], b = kq1[r];
        if (a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0) b = q4(-b.x, -b.y, -b.z, -b.w);
        q = qn(q4(a.x + (b.x - a.x) * alpha, a.y + (b.y - a.y) * alpha, a.z + (b.z - a.z) * alpha, a.w + (b.w - a.w) * alpha));
      }
      bv[r] = (p - bp[r]) * ih;
      Q dq = mul(q, conj(bq[r])); if (dq.w < 0) dq = q4(-dq.x, -dq.y, -dq.z, -dq.w);
      bw[r] = v3(dq.x, dq.y, dq.z) * (2.f * ih);
      bp[r] = p; bq[r] = q;
      pv_[r] = pw_[r] = v3(0, 0, 0);
      for (int k = 0; k < 9; k++) bIw[r][k] = 0;
    }
    /* everything below touches only one worker's bodies / joints / pairs */
    if (par) par(step_tramp, this);
    else { step_part(0); step_part(1); }
  }

  /* optional clock (us) for the per-worker times below (MMD_PROF) */
  int64_t (*clock_us)() = nullptr;
  int64_t step_us[2] = {0, 0}, side_us[2] = {0, 0}, pass_us = 0;
  MMD_RT_ATTR void step_part(int part) {
    const int64_t c0 = clock_us ? clock_us() : 0;
    step_part_body(part);
    if (clock_us) step_us[part] += clock_us() - c0;
  }
  MMD_RT_ATTR void step_part_body(int part) {
    const float h = cur_h, ih = 1.f / h;
    /* dynamic: gravity, damping, world inertia */
    for (int r = 0; r < MMD_NRB; r++) {
      if (bwk[r] != part) continue;
      const mmd_rigid_t &rb = mmd_rigids[r];
      bv[r].y -= 98.f * h;
      if (h == PH) { bv[r] = bv[r] * bdl[r]; bw[r] = bw[r] * bda[r]; }
      else {
        bv[r] = bv[r] * powf(1.f - (rb.lin_damp < 1.f ? rb.lin_damp : 1.f), h);
        bw[r] = bw[r] * powf(1.f - (rb.ang_damp < 1.f ? rb.ang_damp : 1.f), h);
      }
      float R[9]; mat_from_q(bq[r], R);
      V3 iI = biI[r];
      for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++)
        bIw[r][i * 3 + k] = R[i * 3 + 0] * iI.x * R[k * 3 + 0] + R[i * 3 + 1] * iI.y * R[k * 3 + 1] + R[i * 3 + 2] * iI.z * R[k * 3 + 2];
    }
    nrows_[part] = 0;
    const int base = part * (PMAX_ROWS / 2);
    /* joints */
    int16_t (*jrow)[6] = jrowi;
    for (int j = 0; j < MMD_NJOINT; j++) {
      const mmd_joint_t &jt = mmd_joints[j];
      int a = jt.a, b = jt.b;
      if (jwk[j] != part) continue;
      for (int k = 0; k < 6; k++) jrow[j][k] = -1;
      V3 ra = rot(bq[a], jfa_p[j]), rb_ = rot(bq[b], jfb_p[j]);
      V3 c = (bp[b] + rb_) - (bp[a] + ra);
      static const V3 ax3[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
      for (int k = 0; k < 3; k++) {  /* linear: locked (all PMX limits of this model are 0) */
        V3 n = ax3[k];
        jrow[j][k] = add_row(part, a, b, n, crossv(ra, n) * -1.f, crossv(rb_, n), 0, -1e30f, 1e30f, jacc[j][k] * 0.85f);
        set_split(jrow[j][k], -dot(c, n));
      }
      /* angular: XYZ euler of frameA^-1 frameB, Bullet's axes */
      Q fa = mul(bq[a], jfa_q[j]), fb = mul(bq[b], jfb_q[j]);
      float M[9]; mat_from_q(mul(conj(fa), fb), M);
      float s = M[2] > 1 ? 1 : M[2] < -1 ? -1 : M[2];
      float ang[3] = {atan2f(-M[5], M[8]), asinf(s), atan2f(-M[1], M[0])};
      float FA[9], FB[9]; mat_from_q(fa, FA); mat_from_q(fb, FB);
      V3 axis0 = v3(FB[0], FB[3], FB[6]), axis2 = v3(FA[2], FA[5], FA[8]);
      V3 axis1 = nrm(crossv(axis2, axis0));
      V3 axes[3] = {nrm(crossv(axis1, axis2)), axis1, nrm(crossv(axis0, axis1))};
      for (int k = 0; k < 3; k++) {
        float lo = jt.ang_lo[k], hi = jt.ang_hi[k];
        V3 ax = axes[k];
        /* spring towards the equilibrium 0 (btGeneric6DofSpringConstraint, stiffness only) */
        float ks = jt.spring_ang[k];
        if (ks != 0) {
          float imp = -ks * ang[k] * h;
          if (bim[a] > 0) bw[a] = bw[a] - m3v(bIw[a], ax) * imp;
          if (bim[b] > 0) bw[b] = bw[b] + m3v(bIw[b], ax) * imp;
        }
        if (lo > hi) continue;                               /* free */
        float err; float l, u;
        if (lo == hi) { err = ang[k] - lo; l = -1e30f; u = 1e30f; }
        else if (ang[k] < lo) { err = ang[k] - lo; l = 0; u = 1e30f; }
        else if (ang[k] > hi) { err = ang[k] - hi; l = -1e30f; u = 0; }
        else { jacc[j][3 + k] = 0; continue; }
        jrow[j][3 + k] = add_row(part, a, b, v3(0, 0, 0), ax * -1.f, ax, 0, l, u, jacc[j][3 + k] * 0.85f);
        set_split(jrow[j][3 + k], -err);
      }
    }
    /* contacts */
    int ncontacts = 0;
    for (int pi = 0; pi < npairs; pi++) {
      if (pair_w[pi] != part) continue;
      int a = pairs[pi][0], b = pairs[pi][1];
      V3 dd = bp[b] - bp[a];
      float bs = bbound[a] + bbound[b];
      if (dot(dd, dd) > bs * bs) continue;
      V3 ca, cb;
      float dist = capsule_closest(bp[a], bq[a], a, bp[b], bq[b], b, ca, cb);
      float pen = brad[a] + brad[b] - dist;
      if (pen <= 0 || dist < 1e-6f) continue;
      if (nrows_[part] + 3 > PMAX_ROWS / 2 || ++ncontacts > PMAX_CONTACTS) break;
      V3 n = (cb - ca) * frecip(dist);
      V3 pc = (ca + n * brad[a] + cb - n * brad[b]) * .5f;
      V3 ra = pc - bp[a], rb_ = pc - bp[b];
      float slop = 0.01f;
      int ni = add_row(part, a, b, n, crossv(ra, n) * -1.f, crossv(rb_, n), 0, 0, 1e30f, 0, -2);
      { float pb = erp_contact * ih * (pen > slop ? pen - slop : 0); rows[ni].pbias = pb < max_push ? pb : max_push; rows[ni].split = pb > 0; }
      float mu = mmd_rigids[a].friction * mmd_rigids[b].friction;
      if (mu > 0) {
        V3 t1 = nrm(fabsf(n.x) < .9f ? crossv(n, v3(1, 0, 0)) : crossv(n, v3(0, 1, 0)));
        V3 t2 = crossv(n, t1);
        add_row(part, a, b, t1, crossv(ra, t1) * -1.f, crossv(rb_, t1), 0, 0, 0, 0, ni, mu);
        add_row(part, a, b, t2, crossv(ra, t2) * -1.f, crossv(rb_, t2), 0, 0, 0, 0, ni, mu);
      }
    }
    /* warm start, then sequential impulses */
    const int end = base + nrows_[part];
    for (int i = base; i < end; i++) if (rows[i].acc != 0) apply_row(rows[i], rows[i].acc);
    /* The rows are specialised by kind; each computes exactly what the generic row does (the terms
       left out are products with a zero or a unit component of n, and the clamps at +-1e30), so the
       result is bit-identical. Order is unchanged (Gauss-Seidel). */
    for (int it = 0; it < solver_iters; it++) {
      for (int i = base; i < end; i++) {
        PRow &r = rows[i];
        const int kd = r.kind;
        if (kd < ROW_ANG) {          /* locked linear joint axis */
          const int a = r.a, b = r.b;
          float rel = ((&bv[b].x)[kd] - (&bv[a].x)[kd]) + dot(r.ja, bw[a]) + dot(r.jb, bw[b]);
          float nacc = r.acc + r.em * (r.bias - rel);
          float d = nacc - r.acc; r.acc = nacc;
          if (d != 0) {
            if (bim[a] > 0) { (&bv[a].x)[kd] -= fp_round(bim[a] * d); bw[a] = bw[a] + r.ia * d; }
            if (bim[b] > 0) { (&bv[b].x)[kd] += fp_round(bim[b] * d); bw[b] = bw[b] + r.ib * d; }
          }
          continue;
        }
        if (kd == ROW_ANG) {         /* angular joint row */
          const int a = r.a, b = r.b;
          float rel = dot(r.ja, bw[a]) + dot(r.jb, bw[b]);
          float nacc = r.acc + r.em * (r.bias - rel);
          nacc = nacc < r.lo ? r.lo : nacc > r.hi ? r.hi : nacc;
          float d = nacc - r.acc; r.acc = nacc;
          if (d != 0) {
            if (bim[a] > 0) bw[a] = bw[a] + r.ia * d;
            if (bim[b] > 0) bw[b] = bw[b] + r.ib * d;
          }
          continue;
        }
        float rel = dot(r.n, bv[r.b] - bv[r.a]) + dot(r.ja, bw[r.a]) + dot(r.jb, bw[r.b]);
        float lo = r.lo, hi = r.hi;
        if (r.normal >= 0) { hi = r.mu * rows[r.normal].acc; lo = -hi; }
        float nacc = r.acc + r.em * (r.bias - rel);
        nacc = nacc < lo ? lo : nacc > hi ? hi : nacc;
        float d = nacc - r.acc; r.acc = nacc;
        if (d != 0) apply_row(r, d);
      }
    }
    for (int j = 0; j < MMD_NJOINT; j++) if (jwk[j] == part) for (int k = 0; k < 6; k++) jacc[j][k] = jrow[j][k] >= 0 ? rows[jrow[j][k]].acc : 0;
    /* split impulse: resolve penetration with pseudo velocities that only move positions */
    for (int r = 0; r < MMD_NRB; r++) if (bwk[r] == part) pv_[r] = pw_[r] = v3(0, 0, 0);
    for (int it = 0; it < split_iters; it++) {
      for (int i = base; i < end; i++) {
        PRow &r = rows[i];
        if (!r.split) continue;
        const int kd = r.kind;
        if (kd < ROW_ANG) {
          const int a = r.a, b = r.b;
          float rel = ((&pv_[b].x)[kd] - (&pv_[a].x)[kd]) + dot(r.ja, pw_[a]) + dot(r.jb, pw_[b]);
          float nacc = r.pacc + r.em * (r.pbias - rel);
          float d = nacc - r.pacc; r.pacc = nacc;
          if (d == 0) continue;
          if (bim[a] > 0) { (&pv_[a].x)[kd] -= fp_round(bim[a] * d); pw_[a] = pw_[a] + r.ia * d; }
          if (bim[b] > 0) { (&pv_[b].x)[kd] += fp_round(bim[b] * d); pw_[b] = pw_[b] + r.ib * d; }
          continue;
        }
        if (kd == ROW_ANG) {
          const int a = r.a, b = r.b;
          float rel = dot(r.ja, pw_[a]) + dot(r.jb, pw_[b]);
          float nacc = r.pacc + r.em * (r.pbias - rel);
          nacc = nacc < r.lo ? r.lo : nacc > r.hi ? r.hi : nacc;
          float d = nacc - r.pacc; r.pacc = nacc;
          if (d == 0) continue;
          if (bim[a] > 0) pw_[a] = pw_[a] + r.ia * d;
          if (bim[b] > 0) pw_[b] = pw_[b] + r.ib * d;
          continue;
        }
        float rel = dot(r.n, pv_[r.b] - pv_[r.a]) + dot(r.ja, pw_[r.a]) + dot(r.jb, pw_[r.b]);
        float nacc = r.pacc + r.em * (r.pbias - rel);
        nacc = nacc < r.lo ? r.lo : nacc > r.hi ? r.hi : nacc;
        float d = nacc - r.pacc; r.pacc = nacc;
        if (d == 0) continue;
        if (bim[r.a] > 0) { pv_[r.a] = pv_[r.a] - r.n * (bim[r.a] * d); pw_[r.a] = pw_[r.a] + r.ia * d; }
        if (bim[r.b] > 0) { pv_[r.b] = pv_[r.b] + r.n * (bim[r.b] * d); pw_[r.b] = pw_[r.b] + r.ib * d; }
      }
    }
    /* integrate */
    for (int r = 0; r < MMD_NRB; r++) {
      if (bwk[r] != part) continue;
      float wl = len(bw[r]);
      if (wl * h > 1.5f) bw[r] = bw[r] * (1.5f / (wl * h));   /* Bullet's angular motion clamp */
      bp[r] = bp[r] + (bv[r] + pv_[r]) * h;
      V3 wt = bw[r] + pw_[r];
      Q w = q4(wt.x, wt.y, wt.z, 0);
      Q dq = mul(w, bq[r]);
      bq[r] = qn(q4(bq[r].x + dq.x * .5f * h, bq[r].y + dq.y * .5f * h, bq[r].z + dq.z * .5f * h, bq[r].w + dq.w * .5f * h));
    }
  }

  /* dynamic bodies -> bones (mode 1: rotation + position, mode 2: rotation only), then the
     bones hanging below them; mode 2 bodies are put back onto their bone's position */
  MMD_RT_ATTR void physics_to_bones(float alpha) {
    for (int o = 0; o < nphys_order; o++) {
      int r = phys_order[o];
      const mmd_rigid_t &rb = mmd_rigids[r];
      int b = rb.bone;
      V3 p = alpha >= 1.f ? bp[r] : sp0[r] + (bp[r] - sp0[r]) * alpha;
      Q q = alpha >= 1.f ? bq[r] : slerp(sq0[r], bq[r], alpha);
      Q s = mul(q, conj(q4(rb.rot)));
      wrot[b] = s;
      V3 off_b = v3(rb.pos) - v3(mmd_bones[b].pos);
      if (rb.mode == 1) wpos[b] = p - rot(s, off_b);
      else {
        int pa = mmd_bones[b].parent;
        wpos[b] = pa >= 0 ? wpos[pa] + rot(wrot[pa], off[b] + kpos[b]) : off[b] + kpos[b];
        V3 np = wpos[b] + rot(s, off_b);
        V3 shift = np - p;
        bp[r] = bp[r] + shift; sp0[r] = sp0[r] + shift;     /* _setPositionFromBone */
      }
    }
    for (int i = 0; i < nphys_desc; i++) world1(phys_desc[i]);
  }

  /* MMDPhysics.update(delta): bones -> kinematic bodies, fixed 1/65 steps (max 3), bodies -> bones */
  int max_steps = 3;   /* sub-steps per frame (time beyond them is dropped, like Bullet's maxSubSteps) */
  MMD_RT_ATTR void physics(float dt) {
    if (!physics_on) return;
    for (int r = 0; r < MMD_NRB; r++) {
      if (bim[r] > 0) continue;
      kp0[r] = kp1[r]; kq0[r] = kq1[r];
      body_from_bone(r, kp1[r], kq1[r]);
    }
    float start = acc;
    acc += dt;
    int n = 0;
    float total = acc;
    while (acc >= PH && n < max_steps) {
      acc -= PH; n++;
      float al = (n * PH - start) / (total - start > 1e-6f ? total - start : PH);
      physics_step(PH, al < 0 ? 0 : al > 1 ? 1 : al);
    }
    if (acc > PH) acc = PH;   /* dropped time, like maxSubSteps */
    nsteps_frame = n;
    /* show the time t - PH, between the last two steps (sp0 at t - acc - PH, bp at t - acc), on frames
       without a step too: a constant one-step lag. (1 - acc/PH, and 1 on frames without a step, showed
       t - 2acc / t - acc: at 75 fps the lag swung 7..27 ms, the swaying parts moved unevenly.)
       tests/phys_interp_check.sh measures it. PHYS_INTERP_LEGACY=1 keeps the old weights, only for
       tools/bench_compare.sh, whose pre-refactor renderer still has them. */
#if PHYS_INTERP_LEGACY
    physics_to_bones(n > 0 ? 1.f - acc / PH : 1.f);
#else
    physics_to_bones(acc / PH);
#endif
  }

  /* ---------------------------------------------------------------- camera */
  Camera camera(float f) {
    Camera c; c.valid = false;
    if (MMD_NCKEY == 0) return c;
    const mmd_cam_key_t *k = mmd_ckeys;
    uint32_t i = ccur;
    while (i > 0 && k[i].frame > f) i--;
    while (i + 1 < MMD_NCKEY && k[i + 1].frame <= f) i++;
    ccur = i;
    const mmd_cam_key_t &a = k[i];
    c.valid = true;
    if (i + 1 >= MMD_NCKEY || a.frame > f) {
      c.center = v3(a.pos); c.rot = v3(a.rot); c.dist = a.dist; c.fov_deg = a.fov; return c;
    }
    const mmd_cam_key_t &z = k[i + 1];
    float t = z.frame - a.frame < 1.5f ? 0.f : (f - a.frame) / (float)(z.frame - a.frame);   /* cut */
    const uint8_t *p = z.interp;   /* channel c: x1=p[c*4], x2=p[c*4+1], y1=p[c*4+2], y2=p[c*4+3] */
#define CB(ch) bezier(p[(ch) * 4], p[(ch) * 4 + 2], p[(ch) * 4 + 1], p[(ch) * 4 + 3], t)
    float tx = CB(0), ty = CB(1), tz = CB(2), tr = CB(3), td = CB(4), tf = CB(5);
#undef CB
    c.center = v3(a.pos[0] + (z.pos[0] - a.pos[0]) * tx, a.pos[1] + (z.pos[1] - a.pos[1]) * ty, a.pos[2] + (z.pos[2] - a.pos[2]) * tz);
    c.rot = v3(a.rot) + (v3(z.rot) - v3(a.rot)) * tr;
    c.dist = a.dist + (z.dist - a.dist) * td;
    c.fov_deg = a.fov + ((float)z.fov - (float)a.fov) * tf;
    return c;
  }

  /* ---------------------------------------------------------------- output */
  /* skin matrices: boneworld[i] = root * (world * rest^-1), then the mixed (BDEF2) pairs */
  MMD_RT_ATTR void write_skin(Matrix4 *boneworld, const Matrix4 &root) {
    write_skin_bones(boneworld, root, 0, 1);
    write_skin_mix(boneworld, 0, 1);
  }
  /* the two halves split across workers; every bone matrix must be done before the mixed ones */
  MMD_RT_ATTR void write_skin_bones(Matrix4 *boneworld, const Matrix4 &root, int part, int nparts) {
    for (int i = part * MMD_NB / nparts, e = (part + 1) * MMD_NB / nparts; i < e; i++) {
      V3 t = wpos[i] - rot(wrot[i], v3(mmd_bones[i].pos));
      boneworld[i] = root * to_mat(wrot[i], t);
    }
  }
  MMD_RT_ATTR void write_skin_mix(Matrix4 *boneworld, int part, int nparts) {
    for (int i = part * MMD_NMIX / nparts, e = (part + 1) * MMD_NMIX / nparts; i < e; i++) {
      const mixedbone_t &mb = mixedbone[i];
      float w = mb.weight * 0.01f;
      boneworld[MMD_NB + i] = boneworld[mb.bone[0]] * (1.f - w) + boneworld[mb.bone[1]] * w;
    }
  }
};

}  // namespace mmdrt
