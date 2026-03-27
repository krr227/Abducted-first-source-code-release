/*
  fbx_anim.h
  FBX utilities kept for other assets; FBX map loading is disabled/stubbed.
*/

#pragma once
#include <stddef.h>
#include <stdbool.h>
#include "obj.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    Mesh mesh;
    Vec3* frames;
    size_t tri_vert_count;
    int frame_count;
    int fps;
    float duration;
    float model_height;
} FbxAnimBaked;

bool fbx_load_skinned_anim_baked(FbxAnimBaked* out,
                                 const char* fbx_path,
                                 const char* bmp_texture_path,
                                 int bake_fps);

bool fbx_load_static_mesh_named_sharedtex_raw(Mesh* out_mesh,
                                              const char* fbx_path,
                                              const Texture* shared_tex,
                                              const char* model_name,
                                              Vec3* out_bb_min,
                                              Vec3* out_bb_max);

void fbx_anim_baked_free(FbxAnimBaked* a);

#ifdef __cplusplus
}
#endif
