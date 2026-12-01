/* Data layout shared by tools/pmx2h.py (generator) and mmd_runtime.hpp. */
#pragma once
#include <stdint.h>
#include "../math/vec.hpp"   /* fvector2_t / fvector3_t */

#define MMD_GRANT_ROT  1
#define MMD_GRANT_MOVE 2
#define MMD_IK         4
#define MMD_PHYS       8   /* bone is driven by a dynamic rigid body */

struct mmd_material_t { uint16_t num; uint16_t texture; };   /* faces, texture index */
struct mixedbone_t { uint8_t weight; uint16_t bone[2]; };   /* weight = % of bone[1] */

struct mmd_bone_t {
  int16_t parent;
  int16_t grant;        /* 付与親 */
  float grant_ratio;
  uint16_t flags;
  float pos[3];
};

struct mmd_ik_t { int16_t bone, effector; uint16_t loop; float limit; uint16_t link_start, nlink; };
struct mmd_ik_link_t { int16_t bone; uint8_t haslimit; float lo[3], hi[3]; };

struct mmd_morph_t { const char *name; uint32_t start; uint16_t count; uint8_t panel; };
struct mmd_morph_item_t { uint16_t v; float d[3]; };

struct mmd_rigid_t {
  int16_t bone; uint8_t group; uint16_t mask; uint8_t shape, mode;  /* shape 0 sphere 1 box 2 capsule; mode 0 bone-follow 1 physics 2 physics+bone position */
  float size[3], pos[3], rot[4];                                  /* rest pose, model space */
  float mass, lin_damp, ang_damp, restitution, friction;
};
/* btGeneric6DofSpringConstraint parameters (rest pose, model space) */
struct mmd_joint_t {
  int16_t a, b;
  float pos[3], rot[4];
  float lin_lo[3], lin_hi[3], ang_lo[3], ang_hi[3];
  float spring_lin[3], spring_ang[3];
};

struct mmd_bone_key_t { uint16_t frame; float pos[3]; float rot[4]; uint8_t interp[16]; };
struct mmd_track_t { int16_t id; uint32_t start; uint32_t count; };
struct mmd_morph_key_t { uint16_t frame; float w; };
struct mmd_cam_key_t { uint32_t frame; float dist; float pos[3]; float rot[3]; uint16_t fov; uint8_t persp; uint8_t interp[24]; };
