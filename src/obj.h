/*
  obj.h
  OBJ/MTL mesh loading utilities and multi-object extraction.
*/

#pragma once
#ifdef __cplusplus
extern "C" {
#endif
#include <stdbool.h>
#include <stddef.h>
#include "world.h"

typedef struct Mesh {
    Texture* textures;
    size_t texture_count;

    Tri3D* tris;
    size_t tri_count;

    Vec3 bbox_min;
    Vec3 bbox_max;

    Vec3 muzzle_model;
} Mesh;

bool mesh_load_obj(Mesh* out, const char* obj_rel_or_abs, const char* exe_dir);

typedef struct {
    const char* key;      // case-insensitive substring match against usemtl name
    int tex_slot;         // index into tex_files[]
} ObjMtlKeyMap;

// Load only a specific object/group (by name) from an OBJ that contains multiple named objects.
// If the OBJ has no 'o'/'g' sections, it will fall back to loading the whole file.
//
// Textures:
// - If tex_files is non-NULL, the loader will load these BMP textures from tex_dir_rel_or_abs
//   and will assign tri.tex based on the current usemtl name using mtl_map. Unknown materials
//   use default_tex_slot.
// - If tex_files is NULL, triangles will have tri.tex = NULL (useful for non-render frames).
bool mesh_load_obj_object_multi_tex(
    Mesh* out,
    const char* obj_rel_or_abs,
    const char* exe_dir,
    const char* object_name,
    const char* tex_dir_rel_or_abs,
    const char** tex_files,
    int tex_file_count,
    const ObjMtlKeyMap* mtl_map,
    int mtl_map_count,
    int default_tex_slot);

void mesh_free(Mesh* m);

#ifdef __cplusplus
}
#endif
