/*
  fbx_mesh.h
  FBX utilities kept for other assets; FBX map loading is disabled/stubbed.
*/

#pragma once

#include <stdbool.h>
#include "obj.h"

#ifdef __cplusplus
extern "C" {
#endif

bool fbx_load_static_mesh_single(Mesh* out_mesh,
                                const char* fbx_path,
                                const char* bmp_texture_path,
                                float* out_model_height);

#ifdef __cplusplus
}
#endif
