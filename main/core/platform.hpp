/*
 * Platform layer: the only place the portable core touches the target.
 *
 *   MMD_HOT          code placement for the per-pixel / per-triangle loops (IRAM on the ESP32)
 *   MMD_FORCEINLINE  always inline
 *   mmd::mem         allocation by memory region (internal SRAM vs. PSRAM on the ESP32; malloc elsewhere)
 *   mmd::now_us()    monotonic microseconds
 *
 * Everything under core/ builds on a desktop compiler with no ESP-IDF headers; the ESP32 specifics are
 * selected by ESP_PLATFORM (set by ESP-IDF's build).
 */
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#define MMD_HOT IRAM_ATTR
#else
#include <chrono>
#define MMD_HOT
#endif

#define MMD_FORCEINLINE inline __attribute__((always_inline))
#define MMD_NOINLINE __attribute__((noinline))

namespace mmd {

/* Memory regions. On the ESP32-S3: Fast = internal SRAM (~300 KB, single-cycle), Large = octal PSRAM
   (8 MB, cached, a miss costs ~100+ cycles). Hot per-band state goes to Fast, model data to Large. */
enum class Region : uint8_t {
  Fast,          /* internal RAM; fails when it is full */
  Large,         /* PSRAM */
  FastOrLarge,   /* internal RAM if there is room, else PSRAM */
};

namespace mem {
static inline void *alloc(size_t bytes, Region r, size_t align = 16) {
#if defined(ESP_PLATFORM)
  const uint32_t fast = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  switch (r) {
    case Region::Fast: return heap_caps_aligned_alloc(align, bytes, fast);
    case Region::Large: return heap_caps_aligned_alloc(align, bytes, MALLOC_CAP_SPIRAM);
    case Region::FastOrLarge: {
      void *p = heap_caps_aligned_alloc(align, bytes, fast);
      return p ? p : heap_caps_aligned_alloc(align, bytes, MALLOC_CAP_SPIRAM);
    }
  }
  return nullptr;
#else
  (void)r;
  void *p = nullptr;
  if (posix_memalign(&p, align < sizeof(void *) ? sizeof(void *) : align, bytes ? bytes : 1)) return nullptr;
  return p;
#endif
}
static inline void *zalloc(size_t bytes, Region r, size_t align = 16) {
  void *p = alloc(bytes, r, align);
  if (p) memset(p, 0, bytes);
  return p;
}
template <class T> static inline T *alloc_array(size_t n, Region r, size_t align = 16) {
  return static_cast<T *>(alloc(sizeof(T) * n, r, align));
}
static inline void free(void *p) {
#if defined(ESP_PLATFORM)
  heap_caps_free(p);
#else
  ::free(p);
#endif
}
/* free internal RAM (bytes); "unlimited" off target */
static inline size_t fast_free() {
#if defined(ESP_PLATFORM)
  return heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
#else
  return SIZE_MAX / 2;
#endif
}
static inline bool is_fast(const void *p) {
#if defined(ESP_PLATFORM)
  return esp_ptr_internal(p);
#else
  (void)p; return true;
#endif
}
}  // namespace mem

static inline int64_t now_us() {
#if defined(ESP_PLATFORM)
  return esp_timer_get_time();
#else
  return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}

}  // namespace mmd
