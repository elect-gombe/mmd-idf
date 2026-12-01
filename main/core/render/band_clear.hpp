/*
 * Band buffer clear (z = 0xFFFF, colour = background), shared by every front end.
 * ESP32-S3: 128-bit PIE stores (EE.VST.128.IP) from a broadcast register; elsewhere 64-bit stores the
 * compiler vectorises. Buffers must be 16-byte aligned and the byte count a multiple of 16.
 */
#pragma once
#include <stdint.h>
#include "../config.hpp"
#include "../platform.hpp"

namespace mmd {

MMD_FORCEINLINE void fill32x4(void *p, uint32_t v, int bytes) {
#if defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(NO_PIE_FILL)
  volatile uint32_t pat = v;
  const int n16 = bytes >> 4;
  __asm__ volatile(
      "ee.vldbc.32 q0, %[v]\n"
      "loopnez %[n], 1f\n"
      "ee.vst.128.ip q0, %[p], 16\n"
      "1:\n"
      : [p] "+r"(p)
      : [v] "r"(&pat), [n] "r"(n16)
      : "memory");
#else
  uint64_t *q = static_cast<uint64_t *>(p);
  const uint64_t v2 = (uint64_t)v << 32 | v;
  for (int i = 0; i < bytes / 8; i++) q[i] = v2;
#endif
}

MMD_FORCEINLINE void clear_z(uint16_t *z) { fill32x4(z, 0xFFFFFFFFu, cfg::kWidth * cfg::kBandLines * 2); }
MMD_FORCEINLINE void clear_color(uint16_t *c) {
  fill32x4(c, (uint32_t)cfg::kBackground << 16 | cfg::kBackground, cfg::kWidth * cfg::kBandLines * 2);
}

}  // namespace mmd
