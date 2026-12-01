/*
 * Small vector types shared by the model data, the runtime and the renderer.
 *
 * All three are aggregates (no constructors), so generated model tables initialise them with braces and
 * they can live in flash / be memcpy'd. The operators are the plain per-component expressions, written in
 * the same order as the original fvector classes so results stay bit-identical.
 *
 * Replaces fvector2 / fvector3 / fvector4 (fvector2.hpp ... fvector4.hpp, removed); fvector2_t and
 * fvector3_t stay as aliases for the generated model headers.
 */
#pragma once
#include <math.h>

namespace mmd {

struct Vec2 {
  float x, y;
  constexpr Vec2 operator+(Vec2 b) const { return {x + b.x, y + b.y}; }
  constexpr Vec2 operator-(Vec2 b) const { return {x - b.x, y - b.y}; }
  constexpr Vec2 operator*(float s) const { return {x * s, y * s}; }
  Vec2 &operator+=(Vec2 b) { x += b.x; y += b.y; return *this; }
  Vec2 &operator-=(Vec2 b) { x -= b.x; y -= b.y; return *this; }
};

struct Vec3 {
  float x, y, z;
  constexpr Vec3 operator+(Vec3 b) const { return {x + b.x, y + b.y, z + b.z}; }
  constexpr Vec3 operator-(Vec3 b) const { return {x - b.x, y - b.y, z - b.z}; }
  constexpr Vec3 operator-() const { return {-x, -y, -z}; }
  constexpr Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  Vec3 &operator+=(Vec3 b) { x += b.x; y += b.y; z += b.z; return *this; }
  float length() const { return sqrtf(x * x + y * y + z * z); }
};
static constexpr float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static constexpr Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

/* clip-space / screen-space vertex: x, y in pixels, z = depth after the divide, w = clip w */
struct Vec4 {
  float x, y, z, w;
  constexpr Vec4 operator+(const Vec4 &b) const { return {x + b.x, y + b.y, z + b.z, w + b.w}; }
  constexpr Vec4 operator*(float s) const { return {x * s, y * s, z * s, w * s}; }
  /* undo / redo the perspective divide (near-plane clipping interpolates in clip space) */
  void unproject() { x *= w; y *= w; z *= w; }
  void project() { const float rw = 1.f / w; x *= rw; y *= rw; z *= rw; }
};

}  // namespace mmd

/* names used by the generated model headers (tools/pmx2h.py) */
using fvector2_t = mmd::Vec2;
using fvector3_t = mmd::Vec3;
