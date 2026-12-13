/*
 * Scene: the converted model plus everything that moves it (VMD motion, IK, morphs, physics, camera).
 *
 * The only interface between the generated model header and the rest of the program: scene.cpp is the
 * one translation unit that includes it, so the 4 MB of tables are compiled once and the renderer sees
 * the model only through ModelData. Replaces mmd_glue.hpp (globals + static locals) with one object.
 *
 * Per frame:  update(vp, dt)  motion -> skeleton/IK + morphs -> physics -> camera -> skin matrices.
 *             vp is the fallback camera (projection * view); a VMD camera track replaces it.
 *             skin() / positions() then feed Renderer::transform().
 */
#pragma once
#include <stdint.h>
#include "../math/mat4.hpp"
#include "../model/model.hpp"
#include "../sched/workers.hpp"

namespace mmd {


class Scene {
public:
  /* MMD_BLOB builds: the big arrays (textures, motion keys, morph items) live in a separate blob (flash
     partition "model"); bind it before init(). Returns false if it is not the blob this build expects. */
  static bool bind_blob(const uint8_t *blob, uint32_t len);
  static uint32_t blob_id();
  static uint32_t blob_bytes();

  /* start_s: animation time of the first frame. workers: two parts run the motion, IK and physics halves
     on both cores (anything else: sequential). */
  bool init(float start_s = 0.f, Workers *workers = nullptr);

  /* PHYS_ROWS_SHARED builds: the physics solver's row scratch is the caller's (physics_rows_bytes() bytes,
     4-byte aligned). It is only touched inside update(), so it may share memory with anything that is
     not live during update() (the ESP32 player: the z buffer). Without a call, update() allocates it. */
  static unsigned physics_rows_bytes();
  void set_physics_rows(void *rows);

  const ModelData &model() const { return model_; }
  /* returns the animation time (s) of the frame; fixed_dt > 0: deterministic step (renders, tests) */
  float update(Mat4 &vp, float fixed_dt = 0.f);
  const Mat4 *skin() const;          /* bones + mixed (BDEF2) pairs, projection already applied */
  const Vec3 *positions() const { return pos_; }   /* morphed rest positions */
  Vec3 shadow_center() const;        /* the centre bone, for the floor's blob shadow */
  float time() const { return t_s_; }

  /* demo controls: p physics, c VMD camera, e expression, s slow motion */
  void key(int k);
  float speed = 1.f;
  bool use_vmd_camera = true;

  /* averages since the last call, through print (printf-like) */
  void print_profile(int frames, int (*print)(const char *, ...));
  void print_summary(int (*print)(const char *, ...)) const;

private:
  void demo_morphs(float t);
  ModelData model_;
  Vec3 *pos_ = nullptr;
  Workers *workers_ = nullptr;
  float start_s_ = 0.f, t_s_ = -1.f;
  int64_t last_us_ = 0;
  int warm_left_ = 0;
  int expr_ = -1;
  int64_t prof_motion_ = 0, prof_skel_ = 0, prof_phys_ = 0, prof_skin_ = 0;
};

}  // namespace mmd
