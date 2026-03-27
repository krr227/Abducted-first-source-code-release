/*
  renderer.h
  Software renderer front-end: draw world meshes, anim meshes, decals, billboards.
*/

#pragma once
#include <stddef.h>
#include "math3d.h"
#include "swrast.h"
#include "world.h"
#include "obj.h"
#include "fbx_anim.h"

typedef struct {
    Vec3 pos;
    float yaw;
    float pitch;
    float roll;
} Camera;

void renderer_draw_world(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg);

void renderer_draw_viewmodel(Framebuffer* fb, const Mesh* m, float fov_deg,
                             float vm_scale, Vec3 vm_translate,
                             Vec3 vm_rot_deg,
                             Vec3* out_muzzle_view, int* out_muzzle_valid);

void renderer_draw_mesh_world(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                             const Mesh* m, Vec3 pos, float yaw_rad, float scale);

void renderer_draw_mesh_world_ypr(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                 const Mesh* m,
                                 Vec3 pivot_world_pos,
                                 float yaw_rad, float pitch_rad, float roll_rad,
                                 Vec3 local_pivot,
                                 float scale);

void renderer_draw_animmesh_world(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                 const FbxAnimBaked* a, int frame_index,
                                 Vec3 pos, float yaw_rad, float scale);

// Same as renderer_draw_animmesh_world, but applies an additional "blood" tint.
// bloodiness: 0..1 (0 = no tint)
void renderer_draw_animmesh_world_blood(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                       const FbxAnimBaked* a, int frame_index,
                                       Vec3 pos, float yaw_rad, float scale,
                                       float bloodiness);


void renderer_draw_animmesh_world_ypr(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                     const FbxAnimBaked* a, int frame_index,
                                     Vec3 pivot_world_pos,
                                     float yaw_rad, float pitch_rad, float roll_rad,
                                     Vec3 local_pivot,
                                     float scale);

void renderer_draw_animmesh_world_ypr_blood(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                           const FbxAnimBaked* a, int frame_index,
                                           Vec3 pivot_world_pos,
                                           float yaw_rad, float pitch_rad, float roll_rad,
                                           Vec3 local_pivot,
                                           float scale,
                                           float bloodiness);


// Small effects helpers (key-black transparency).
// Billboard: faces the camera (good for flying particles).
void renderer_draw_billboard_world_key_black(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                            const Texture* tex, Vec3 pos, float size);

// Decal: aligned to a surface normal (good for stuck blood splats).
void renderer_draw_decal_world_key_black(Framebuffer* fb, const World* w, const Camera* cam, float fov_deg,
                                        const Texture* tex, Vec3 pos, Vec3 n, float size);

// Runtime-adjustable world render distance (in world units).
// Used for software rasterizer distance culling.
float renderer_get_render_distance(void);
void renderer_set_render_distance(float d);
void renderer_adjust_render_distance(float delta);
