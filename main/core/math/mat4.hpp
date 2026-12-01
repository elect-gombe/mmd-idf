/*
 * 4x4 matrix, column-major (m[col*4 + row]), the layout OpenGL and the original Matrix4 use:
 *   transform of p:  x' = p.x*m[0] + p.y*m[4] + p.z*m[8] + m[12]   (and so on for y, z, w)
 *
 * Replaces matrix4.hpp / matrix4.cpp. Only what the runtime, renderer and apps use is kept; every
 * expression keeps the original operand order (float results stay bit-identical).
 */
#pragma once
#include <math.h>
#include "vec.hpp"

namespace mmd {

struct Mat4 {
  float m[16];

  /* identity */
  constexpr Mat4() : m{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1} {}
  constexpr Mat4(float m00, float m01, float m02, float m03, float m10, float m11, float m12, float m13,
                 float m20, float m21, float m22, float m23, float m30, float m31, float m32, float m33)
      : m{m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23, m30, m31, m32, m33} {}

  constexpr float operator[](unsigned i) const { return m[i]; }
  void set(int i, float v) { m[i] = v; }
};

static inline Mat4 operator*(const Mat4 &m, const Mat4 &n) {
  return Mat4(m[0] * n[0] + m[4] * n[1] + m[8] * n[2] + m[12] * n[3],
              m[1] * n[0] + m[5] * n[1] + m[9] * n[2] + m[13] * n[3],
              m[2] * n[0] + m[6] * n[1] + m[10] * n[2] + m[14] * n[3],
              m[3] * n[0] + m[7] * n[1] + m[11] * n[2] + m[15] * n[3],

              m[0] * n[4] + m[4] * n[5] + m[8] * n[6] + m[12] * n[7],
              m[1] * n[4] + m[5] * n[5] + m[9] * n[6] + m[13] * n[7],
              m[2] * n[4] + m[6] * n[5] + m[10] * n[6] + m[14] * n[7],
              m[3] * n[4] + m[7] * n[5] + m[11] * n[6] + m[15] * n[7],

              m[0] * n[8] + m[4] * n[9] + m[8] * n[10] + m[12] * n[11],
              m[1] * n[8] + m[5] * n[9] + m[9] * n[10] + m[13] * n[11],
              m[2] * n[8] + m[6] * n[9] + m[10] * n[10] + m[14] * n[11],
              m[3] * n[8] + m[7] * n[9] + m[11] * n[10] + m[15] * n[11],

              m[0] * n[12] + m[4] * n[13] + m[8] * n[14] + m[12] * n[15],
              m[1] * n[12] + m[5] * n[13] + m[9] * n[14] + m[13] * n[15],
              m[2] * n[12] + m[6] * n[13] + m[10] * n[14] + m[14] * n[15],
              m[3] * n[12] + m[7] * n[13] + m[11] * n[14] + m[15] * n[15]);
}
static inline Mat4 operator+(const Mat4 &m, const Mat4 &n) {
  return Mat4(m[0] + n[0], m[1] + n[1], m[2] + n[2], m[3] + n[3], m[4] + n[4], m[5] + n[5], m[6] + n[6], m[7] + n[7],
              m[8] + n[8], m[9] + n[9], m[10] + n[10], m[11] + n[11], m[12] + n[12], m[13] + n[13], m[14] + n[14], m[15] + n[15]);
}
static inline Mat4 operator*(const Mat4 &m, float s) {
  return Mat4(m[0] * s, m[1] * s, m[2] * s, m[3] * s, m[4] * s, m[5] * s, m[6] * s, m[7] * s,
              m[8] * s, m[9] * s, m[10] * s, m[11] * s, m[12] * s, m[13] * s, m[14] * s, m[15] * s);
}

static inline Mat4 translation(Vec3 v) {
  return Mat4(1.f, 0, 0, 0, 0, 1.f, 0, 0, 0, 0, 1.f, 0, v.x, v.y, v.z, 1.f);
}

/* fovy in half-turns (fovy * pi = the full vertical angle / 2 ... as the original loadPerspective) */
static inline Mat4 perspective(float fovy, float aspect, float znear, float zfar) {
  Mat4 m;
  const float dz = zfar - znear;
  if (dz != 0.0f) {
    m.set(5, 1.f / tanf(fovy * 3.1415926535898f));
    m.set(0, m[5] * aspect);
    m.set(10, -(zfar + znear) / dz);
    m.set(11, -1.f);
    m.set(14, -2.f * zfar * znear / dz);
  }
  return m;
}

/* view matrix looking from eye towards goal, y down ("up" = -y as the original lookat) */
static inline Mat4 look_at(Vec3 goal, Vec3 eye) {
  Mat4 m;
  const Vec3 t = eye - goal;
  const Vec3 r = cross(Vec3{0.f, -1.f, 0.f}, t);
  const Vec3 s = cross(t, r);
  const float rrs = 1.f / r.length(), rss = 1.f / s.length(), rts = 1.f / t.length();
  m.set(0, r.x * rrs); m.set(4, r.y * rrs); m.set(8, r.z * rrs);
  m.set(1, s.x * rss); m.set(5, s.y * rss); m.set(9, s.z * rss);
  m.set(2, t.x * rts); m.set(6, t.y * rts); m.set(10, t.z * rts);
  return m * translation(-eye);
}

}  // namespace mmd
