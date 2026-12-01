/*
 * Model blob: the big constant arrays of model1052.h (textures, motion keys, morph items; MMD_BLOB_LIST) kept
 * out of the ESP32 app image in their own flash partition, so a rebuild only reflashes the code.
 * tools/mkblob.cpp writes the blob (and model_blob_id.h) from the inline header; the firmware reads it into
 * PSRAM at boot and points the arrays at it (mmd_blob_bind).
 * Layout: header, one uint32 byte size per array, then the arrays in MMD_BLOB_LIST order, each 16-byte aligned.
 */
#pragma once
#include <stdint.h>
#include <string.h>

struct mmd_blob_hdr { char magic[4]; uint32_t id, bytes, n; };
static inline uint32_t mmd_blob_align(uint32_t x) { return (x + 15u) & ~15u; }

/* FNV-1a over the array bytes: the id model_blob_id.h records and the blob header carries */
static inline uint32_t mmd_blob_fnv(const uint8_t *p, uint32_t n, uint32_t h = 2166136261u) {
  for (uint32_t i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
  return h;
}

#ifdef MMD_BLOB
/* points the model arrays into blob b (len bytes); false if it is not the blob this build expects */
static bool mmd_blob_bind(const uint8_t *b, uint32_t len, uint32_t want_id) {
  const mmd_blob_hdr *h = (const mmd_blob_hdr *)b;
  if (len < sizeof(*h) || memcmp(h->magic, "MMDB", 4) || h->id != want_id || h->bytes > len) return false;
  const uint32_t *sz = (const uint32_t *)(h + 1);
  uint32_t off = mmd_blob_align(sizeof(*h) + 4 * h->n);
  int i = 0;
#define MMD_BLOB_X(T, name, count) \
  if (sz[i] != (uint32_t)(count) * sizeof(T) || off + sz[i] > h->bytes) return false; \
  name = (const T *)(b + off); off = mmd_blob_align(off + sz[i]); i++;
  MMD_BLOB_LIST(MMD_BLOB_X)
#undef MMD_BLOB_X
  MMD_BLOB_TEXLIST()
  return (uint32_t)i == h->n;
}
#endif
