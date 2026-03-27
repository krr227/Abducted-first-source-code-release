/*
  fbx_anim.c
  FBX utilities kept for other assets; FBX map loading is disabled/stubbed.
*/

#include "fbx_anim.h"
#include <string.h>
#include <stdlib.h>

void fbx_anim_baked_free(FbxAnimBaked* a){
    if(!a) return;
    if(a->frames){
        free(a->frames);
        a->frames = NULL;
    }
    a->tri_vert_count = 0;
    a->frame_count = 0;
    a->fps = 0;
    a->duration = 0.0f;
    a->model_height = 0.0f;
    mesh_free(&a->mesh);
    memset(&a->mesh, 0, sizeof(a->mesh));
}
