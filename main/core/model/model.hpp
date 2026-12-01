/*
 * ModelData: a read-only view of everything the renderer needs from a converted PMX model.
 *
 * The renderer is model-agnostic: it sizes its buffers from these counts at init() and never sees the
 * generated header. The generated header (tools/pmx2h.py) is included by exactly one translation unit,
 * core/anim/scene.cpp, which builds this view (and owns the animation runtime, whose tables are still
 * sized at compile time by the header's MMD_N* constants).
 */
#pragma once
#include <stdint.h>
#include "../math/vec.hpp"
#include "mmd_types.h"

namespace mmd {

struct ModelData {
  int nverts = 0, nfaces = 0, nmaterials = 0, ntextures = 0, nmorphs = 0;
  const Vec3 *rest_positions = nullptr;          /* nverts, bind pose */
  const int (*faces)[3] = nullptr;               /* nfaces vertex index triples, grouped by material */
  const Vec2 *uvs = nullptr;                     /* nverts, 0..1 */
  const uint16_t *skin_index = nullptr;          /* nverts: bone matrix (or mixed pair) per vertex */
  const mmd_material_t *materials = nullptr;     /* nmaterials: face count + texture index */
  const uint16_t *const *textures = nullptr;     /* ntextures, 256 x 256 RGB565, flipped (as pmx2h writes) */
  const mmd_morph_t *morphs = nullptr;           /* nmorphs (start/count into morph_items) */
  const mmd_morph_item_t *morph_items = nullptr;
};

}  // namespace mmd
