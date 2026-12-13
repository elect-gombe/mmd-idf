/*
 * Band renderer: turns skinned vertices into pixels, one horizontal band of the screen at a time.
 *
 * Per frame (each step split over `nparts` workers; the caller runs the parts and the joins):
 *   transform(part)      skin + project every transform slot, note the band of each vertex
 *   bin_count(part)      band of each face = band of its topmost vertex; count per band
 *   bin_offsets()        (one worker) prefix sums -> where each worker writes in each band's list
 *   bin_scatter(part)    face indices into the per-band lists
 * Per band (into that band's colour / z buffers, cleared by the caller):
 *   begin_band(band)               reset the shared face counter of the band
 *   draw_continuing(band, part)    triangles set up in an earlier band that run into this one
 *   generate(band, part)           new faces of this band: cull, near-plane split, set up, draw;
 *                                  workers take RC_GEN_CHUNK faces at a time from the shared counter
 *
 * A triangle that does not finish inside its band is copied into the TrianglePool (internal RAM groups
 * first, PSRAM after) and drawn again by draw_continuing() in the following bands.
 */
#pragma once
#include <stdint.h>
#include "../config.hpp"
#include "../math/mat4.hpp"
#include "../model/model.hpp"
#include "mesh.hpp"
#include "raster.hpp"

namespace mmd {

struct BandTarget {
  uint16_t *z;       /* kWidth x kBandLines, 0xFFFF = empty */
  uint16_t *color;   /* kWidth x kBandLines, draw-buffer byte order */
};

struct RenderOptions {
  unsigned tex_half_mask = cfg::kTexHalfMask;
  bool merge_uv_splits = cfg::kUniqVerts;
  /* triangle pool groups go to internal RAM while more than this stays free (< 0: all in PSRAM) */
  long pool_fast_reserve = 24 * 1024;
  /* false: the caller places the pool later with init_pool() (after its own internal-RAM buffers) */
  bool allocate_pool = true;
  /* true: vband / fband (only live inside the vertex stage) are the caller's, set_vertex_scratch() */
  bool external_vertex_scratch = false;
};

/* triangles that run on into later bands; worker 0 claims slots from the bottom, worker 1 from the top
   (they can only meet in a full pool) */
class TrianglePool {
public:
  static constexpr int kSlots = cfg::kMaxLiveTris;
  static constexpr int kGroup = 4;
  bool init(long fast_reserve);
  RasterTri &at(int i) { return group_[i / kGroup][i % kGroup]; }
  int fast_groups() const;
  /* 0: free, else 1 + the band the triangle was made in (a mirror in internal RAM: scanning the PSRAM
     objects cost a cache miss per slot) */
  uint8_t live[kSlots] = {};

private:
  RasterTri *group_[(kSlots + kGroup - 1) / kGroup] = {};
};

class Renderer {
public:
  bool init(const ModelData &model, const RenderOptions &opt = RenderOptions());
  bool init_pool(long fast_reserve) { return pool_.init(fast_reserve); }
  /* RenderOptions::external_vertex_scratch: the per-vertex / per-face band arrays, only read and written
     between transform() and the last bin_scatter() of a frame (the ESP32 player: the z buffer's memory) */
  size_t vertex_scratch_bytes() const { return ((size_t)model_->nverts + 3) / 4 * 4 + (size_t)model_->nfaces; }
  void set_vertex_scratch(void *p) {
    vband_ = static_cast<uint8_t *>(p);
    fband_ = vband_ + ((size_t)model_->nverts + 3) / 4 * 4;
  }

  void transform(const Vec3 *positions, const Mat4 *skin, int part, int nparts);
  void bin_count(int part, int nparts);
  void bin_offsets(int nparts);
  void bin_scatter(int part, int nparts);

  void begin_band(int band) { gen_next_ = bin_start_[band]; }
  void draw_continuing(int band, int part, int nparts, const BandTarget &t);
  void generate(int band, int part, const BandTarget &t);

  /* the transformed-vertex array (the ESP32 app preloads it into the cache before transform) */
  const void *transformed() const { return xv_; }
  size_t transformed_bytes() const { return sizeof(Vec4) * mesh_.nslots; }
  const RenderMesh &mesh() const { return mesh_; }
  const TrianglePool &pool() const { return pool_; }
  int faces_in_band(int band) const { return bin_start_[band + 1] - bin_start_[band]; }
  bool pool_overflowed() const { return overflow_; }

private:
  bool set_and_draw(int &slot, int dir, int band, Vec4 v[3], const TexRef &tex, const Vec2 uv[3], const BandTarget &t);

  TextureSet tex_;
  RenderMesh mesh_;
  TrianglePool pool_;
  const ModelData *model_ = nullptr;

  Vec4 *xv_ = nullptr;          /* per transform slot: screen x, y, z and clip w */
  uint8_t *vband_ = nullptr;    /* per transform slot: first band whose bottom reaches it (255: below) */
  uint8_t *fband_ = nullptr;    /* per face */
  uint16_t *bin_idx_ = nullptr; /* faces grouped by band */
  uint16_t bin_start_[cfg::kBands + 1] = {};
  int bin_cnt_[cfg::kMaxWorkers][cfg::kBands] = {};
  int bin_pos_[cfg::kMaxWorkers][cfg::kBands] = {};
  volatile int gen_next_ = 0;
  bool overflow_ = false;
};

}  // namespace mmd
