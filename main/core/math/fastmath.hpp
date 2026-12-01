/*
 * Fast float reciprocal / reciprocal square root (formerly fastrecip.hpp).
 *
 * The ESP32-S3 FPU has no divide instruction: GCC turns every a/b into a call to the ROM's
 * software __divsf3 (~70 cycles, even with -ffast-math). RECIP0.S gives an ~8-bit estimate in
 * one instruction; two Newton steps (r += r*(1 - x*r)) bring it to float precision (~1 ulp).
 * Not IEEE-exact and not for x == 0 / inf / denormals (callers here guard those already).
 * Elsewhere (PC builds) it is a plain 1/x.
 */
#pragma once

#if defined(__XTENSA__) && !defined(FASTRECIP_DISABLE)
static inline __attribute__((always_inline)) float frecip(float x) {
  float r, t, one;
  __asm__("recip0.s %0, %1" : "=f"(r) : "f"(x));
  __asm__("const.s %0, 1" : "=f"(one));
  t = one; __asm__("msub.s %0, %1, %2" : "+f"(t) : "f"(x), "f"(r));
  __asm__("madd.s %0, %1, %2" : "+f"(r) : "f"(r), "f"(t));
  t = one; __asm__("msub.s %0, %1, %2" : "+f"(t) : "f"(x), "f"(r));
  __asm__("madd.s %0, %1, %2" : "+f"(r) : "f"(r), "f"(t));
  return r;
}
/* one Newton step: ~16-17 bits, enough for raster deltas (<= 320 px spans, 16-bit z) */
static inline __attribute__((always_inline)) float frecip1(float x) {
  float r, t;
  __asm__("recip0.s %0, %1" : "=f"(r) : "f"(x));
  __asm__("const.s %0, 1" : "=f"(t));
  __asm__("msub.s %0, %1, %2" : "+f"(t) : "f"(x), "f"(r));
  __asm__("madd.s %0, %1, %2" : "+f"(r) : "f"(r), "f"(t));
  return r;
}
/* 1/sqrt(x) for x > 0: RSQRT0.S estimate + two Newton steps y *= 1.5 - 0.5*x*y*y (~1 ulp); newlib's
   sqrtf is a software loop (__ieee754_sqrtf) on this FPU */
static inline __attribute__((always_inline)) float frsqrt(float x) {
  float y;
  __asm__("rsqrt0.s %0, %1" : "=f"(y) : "f"(x));
  const float hx = 0.5f * x;
  y = y * (1.5f - hx * y * y);
  y = y * (1.5f - hx * y * y);
  return y;
}
static inline float fsqrt(float x) { return x > 0.f ? x * frsqrt(x) : 0.f; }
#else
#include <math.h>
static inline float frecip(float x) { return 1.f / x; }
static inline float frecip1(float x) { return 1.f / x; }
static inline float frsqrt(float x) { return 1.f / sqrtf(x); }
static inline float fsqrt(float x) { return sqrtf(x); }
#endif

/* a / b through the reciprocal */
static inline float fdiv(float a, float b) { return a * frecip(b); }
