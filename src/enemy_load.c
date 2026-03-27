/*
  enemy_load.c
  Loads enemy animation frames from enemy1.obj objects and shared textures.
*/

#include "enemy_load.h"

#include "pathutil.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

static bool tex_make_solid(Texture* t, int w, int h, uint32_t col){
    if(!t || w<=0 || h<=0) return false;
    memset(t, 0, sizeof(*t));
    t->w = w;
    t->h = h;
    t->pixels = (uint32_t*)malloc((size_t)w*(size_t)h*sizeof(uint32_t));
    if(!t->pixels){
        memset(t, 0, sizeof(*t));
        return false;
    }
    for(int y=0; y<h; ++y){
        for(int x=0; x<w; ++x){
            t->pixels[(size_t)y*(size_t)w + (size_t)x] = col;
        }
    }
    return true;
}

static void anim_clear(FbxAnimBaked* a){
    if(!a) return;
    memset(a, 0, sizeof(*a));
}

static void mesh_apply_pivot(Mesh* m, Vec3 pivot){
    if(!m || !m->tris || m->tri_count==0) return;
    m->bbox_min = v3( 1e30f, 1e30f, 1e30f);
    m->bbox_max = v3(-1e30f,-1e30f,-1e30f);
    for(size_t i=0;i<m->tri_count;i++){
        Tri3D* t = &m->tris[i];
        t->p0 = v3_sub(t->p0, pivot);
        t->p1 = v3_sub(t->p1, pivot);
        t->p2 = v3_sub(t->p2, pivot);
        const Vec3 vv[3] = {t->p0,t->p1,t->p2};
        for(int k=0;k<3;k++){
            if(vv[k].x < m->bbox_min.x) m->bbox_min.x = vv[k].x;
            if(vv[k].y < m->bbox_min.y) m->bbox_min.y = vv[k].y;
            if(vv[k].z < m->bbox_min.z) m->bbox_min.z = vv[k].z;
            if(vv[k].x > m->bbox_max.x) m->bbox_max.x = vv[k].x;
            if(vv[k].y > m->bbox_max.y) m->bbox_max.y = vv[k].y;
            if(vv[k].z > m->bbox_max.z) m->bbox_max.z = vv[k].z;
        }
    }
    m->muzzle_model = v3_sub(m->muzzle_model, pivot);
}

static bool build_fallback_box_anim(FbxAnimBaked* out_anim){
    if(!out_anim) return false;
    anim_clear(out_anim);

    Mesh m = {0};
    m.texture_count = 1;
    m.textures = (Texture*)calloc(1, sizeof(Texture));
    if(!m.textures) return false;
    if(!tex_make_solid(&m.textures[0], 2, 2, 0x00707070u)){
        free(m.textures);
        return false;
    }

    const Texture* tex = &m.textures[0];
    const float s = 0.5f;
    Vec3 p[8] = {
        v3(-s,0,-s), v3(s,0,-s), v3(s,0,s), v3(-s,0,s),
        v3(-s,1,-s), v3(s,1,-s), v3(s,1,s), v3(-s,1,s)
    };

    Vec2 uv0=v2(0,0), uv1=v2(1,0), uv2=v2(1,1), uv3=v2(0,1);
    Tri3D tris[12] = {
        // bottom
        {p[0],p[2],p[1], uv0,uv2,uv1, tex,true,false,false,false},
        {p[0],p[3],p[2], uv0,uv3,uv2, tex,true,false,false,false},
        // top
        {p[4],p[5],p[6], uv0,uv1,uv2, tex,true,false,false,false},
        {p[4],p[6],p[7], uv0,uv2,uv3, tex,true,false,false,false},
        // sides
        {p[0],p[1],p[5], uv0,uv1,uv2, tex,true,false,false,false},
        {p[0],p[5],p[4], uv0,uv2,uv3, tex,true,false,false,false},
        {p[1],p[2],p[6], uv0,uv1,uv2, tex,true,false,false,false},
        {p[1],p[6],p[5], uv0,uv2,uv3, tex,true,false,false,false},
        {p[2],p[3],p[7], uv0,uv1,uv2, tex,true,false,false,false},
        {p[2],p[7],p[6], uv0,uv2,uv3, tex,true,false,false,false},
        {p[3],p[0],p[4], uv0,uv1,uv2, tex,true,false,false,false},
        {p[3],p[4],p[7], uv0,uv2,uv3, tex,true,false,false,false},
    };

    m.tri_count = 12;
    m.tris = (Tri3D*)malloc(sizeof(tris));
    if(!m.tris){
        tex_free(&m.textures[0]);
        free(m.textures);
        return false;
    }
    memcpy(m.tris, tris, sizeof(tris));
    m.bbox_min = v3(-s,0,-s);
    m.bbox_max = v3(s,1,s);
    m.muzzle_model = v3(0,0, s);

    out_anim->mesh = m;
    out_anim->tri_vert_count = m.tri_count * 3;
    out_anim->fps = 1;
    out_anim->frame_count = 1;
    out_anim->duration = 1.0f;
    out_anim->model_height = 1.0f;
    out_anim->frames = (Vec3*)malloc(out_anim->tri_vert_count*sizeof(Vec3));
    if(!out_anim->frames){
        mesh_free(&out_anim->mesh);
        anim_clear(out_anim);
        return false;
    }
    for(size_t i=0;i<m.tri_count;i++){
        out_anim->frames[i*3+0] = m.tris[i].p0;
        out_anim->frames[i*3+1] = m.tris[i].p1;
        out_anim->frames[i*3+2] = m.tris[i].p2;
    }
    return true;
}

static void append_frame(Vec3** frames, int* frame_count, size_t verts_per_frame, const Mesh* m){
    if(!frames || !frame_count || !m) return;
    const int new_count = (*frame_count) + 1;
    Vec3* tmp = (Vec3*)realloc(*frames, (size_t)new_count * verts_per_frame * sizeof(Vec3));
    if(!tmp) return;
    *frames = tmp;
    const size_t base = (size_t)(*frame_count) * verts_per_frame;
    for(size_t i=0;i<m->tri_count;i++){
        (*frames)[base + i*3 + 0] = m->tris[i].p0;
        (*frames)[base + i*3 + 1] = m->tris[i].p1;
        (*frames)[base + i*3 + 2] = m->tris[i].p2;
    }
    *frame_count = new_count;
}

static bool build_anim_from_obj_pack(
    FbxAnimBaked* out_anim,
    const char* obj_rel,
    const char* exe_dir,
    const char* base_object_name,
    Vec3 pivot,
    const char* tex_dir_rel,
    const char** tex_files,
    int tex_file_count,
    const ObjMtlKeyMap* mtl_map,
    int mtl_map_count,
    int default_tex_slot,
    const char** frame_object_names,
    int frame_object_count,
    int fps,
    float* out_duration)
{
    if(out_duration) *out_duration = 0.0f;
    if(!out_anim || !obj_rel || !exe_dir || !base_object_name || !frame_object_names || frame_object_count<=0) return false;
    if(fps<=0) fps = 8;
    anim_clear(out_anim);

    // Base mesh (rendered UV/material lives here). Always load from enemy1_idle1.
    if(!mesh_load_obj_object_multi_tex(&out_anim->mesh, obj_rel, exe_dir, base_object_name,
                                       tex_dir_rel, tex_files, tex_file_count,
                                       mtl_map, mtl_map_count, default_tex_slot)){
        return false;
    }
    mesh_apply_pivot(&out_anim->mesh, pivot);
    if(!out_anim->mesh.tris || out_anim->mesh.tri_count==0){
        mesh_free(&out_anim->mesh);
        anim_clear(out_anim);
        return false;
    }

    out_anim->fps = fps;
    out_anim->tri_vert_count = out_anim->mesh.tri_count * 3;
    out_anim->model_height = out_anim->mesh.bbox_max.y - out_anim->mesh.bbox_min.y;
    if(out_anim->model_height < 1e-6f) out_anim->model_height = 1.0f;

    Vec3* frames = NULL;
    int frame_count = 0;
    const size_t verts_per_frame = out_anim->tri_vert_count;

    for(int i=0;i<frame_object_count;i++){
        const char* oname = frame_object_names[i];
        if(!oname || !*oname) continue;

        if(strcmp(oname, base_object_name)==0){
            append_frame(&frames, &frame_count, verts_per_frame, &out_anim->mesh);
            continue;
        }

        Mesh m = {0};
        if(!mesh_load_obj_object_multi_tex(&m, obj_rel, exe_dir, oname,
                                           NULL, NULL, 0,
                                           NULL, 0, 0)){
            continue;
        }
        if(m.tri_count != out_anim->mesh.tri_count){
            mesh_free(&m);
            continue;
        }
        mesh_apply_pivot(&m, pivot);
        append_frame(&frames, &frame_count, verts_per_frame, &m);
        mesh_free(&m);
    }

    if(frame_count <= 0 || !frames){
        mesh_free(&out_anim->mesh);
        anim_clear(out_anim);
        return false;
    }

    out_anim->frames = frames;
    out_anim->frame_count = frame_count;
    out_anim->duration = (float)frame_count / (float)fps;
    if(out_duration) *out_duration = out_anim->duration;
    return true;
}

bool enemy_assets_init(EnemyRenderAssets* a, EnemyType type, const char* exe_dir){
    if(!a || !exe_dir) return false;
    memset(a, 0, sizeof(*a));

    const char* obj_rel = NULL;
    const char* tex_dir_rel = NULL;
    const char** tex_files = NULL;
    int tex_file_count = 0;
    const ObjMtlKeyMap* mtl_map = NULL;
    int mtl_map_count = 0;
    int default_tex_slot = 0;
    const char* base_name = NULL;
    const char** idle_names = NULL; int idle_count = 0; int idle_fps = 4;
    const char** walk_names = NULL; int walk_count = 0; int walk_fps = 8;
    const char** atk_names = NULL; int atk_count = 0; int atk_fps = 6;
    const char** damage_names = NULL; int damage_count = 0; int damage_fps = 8;
    const char** gettingup_names = NULL; int gettingup_count = 0; int gettingup_fps = 8;
    const char** die_names = NULL; int die_count = 0; int die_fps = 8;
    const char** corpse_names0 = NULL; int corpse0_count = 0;
    const char** corpse_names1 = NULL; int corpse1_count = 0;

    static const char* soldier_tex_files[] = {
        "enemy1_body.bmp", "enemy1_face.bmp", "enemy1_pants.bmp", "enemy1_shoulder.bmp", "enemy1_torso.bmp",
    };
    static const ObjMtlKeyMap soldier_mtl_map[] = {
        {"face", 1}, {"pant", 2}, {"pants", 2}, {"shoulder", 3},
        {"torso1", 0}, {"torso2", 4}, {"torso", 4}, {"test", 0}, {"body", 0},
    };
    static const char* soldier_idle_names[] = {"enemy1_idle1","enemy1_idle2","enemy1_idle3","enemy1_idle4","enemy1_idle5","enemy1_idle6","enemy1_idle7"};
    static const char* soldier_walk_names[] = {"enemy1_walk1","enemy1_walk2","enemy1_walk3","enemy1_walk4","enemy1_walk5"};
    static const char* soldier_atk_names[] = {"enemy1_attack1","enemy1_attack2","enemy1_attack3"};
    static const char* soldier_damage_names[] = {"enemy1_damage1","enemy1_damage2"};
    static const char* soldier_gettingup_names[] = {"enemy1_gettingup1","enemy1_gettingup2"};
    static const char* soldier_die_names[] = {"enemy1_dying1","enemy1_dying2","enemy1_dying3","enemy1_dying4","enemy1_dying5"};
    static const char* soldier_corpse_names0[] = {"corpse"};
    static const char* soldier_corpse_names1[] = {"enemy1_corpse"};

    static const char* dog_tex_files[] = {"enemy2.bmp"};
    static const ObjMtlKeyMap dog_mtl_map[] = {
        {"dog_idle1", 0}, {"dog", 0}, {"enemy2", 0}, {"body", 0}, {"fur", 0}, {"mat", 0},
    };
    static const char* dog_idle_names[] = {"dog_idle1","dog_idle2","dog_idle3"};
    static const char* dog_walk_names[] = {"dog_walk1","dog_walk2","dog_walk3","dog_walk4"};
    static const char* dog_atk_names[] = {"dog_attack1","dog_attack2","dog_attack3","dog_attack4","dog_attack5"};
    static const char* dog_damage_names[] = {"dog_damage1","dog_damage2","dog_damage3"};
    static const char* dog_die_names[] = {"dog_dying1","dog_dying2","dog_dying3"};
    static const char* dog_corpse_names0[] = {"dog_corpse"};

    if(type == ENEMY_TYPE_DOG){
        obj_rel = "DATA\\assets\\enemy\\enemy_type2\\dog_enemy.obj";
        tex_dir_rel = "DATA\\assets\\enemy\\enemy_type2\\";
        tex_files = dog_tex_files; tex_file_count = 1;
        mtl_map = dog_mtl_map; mtl_map_count = (int)(sizeof(dog_mtl_map)/sizeof(dog_mtl_map[0]));
        base_name = "dog_idle1";
        idle_names = dog_idle_names; idle_count = 3; idle_fps = 5;
        walk_names = dog_walk_names; walk_count = 4; walk_fps = 10;
        atk_names = dog_atk_names; atk_count = 5; atk_fps = 10;
        damage_names = dog_damage_names; damage_count = 3; damage_fps = 10;
        gettingup_names = NULL; gettingup_count = 0;
        die_names = dog_die_names; die_count = 3; die_fps = 8;
        corpse_names0 = dog_corpse_names0; corpse0_count = 1;
        corpse_names1 = NULL; corpse1_count = 0;
    }else{
        obj_rel = "DATA\\assets\\enemy\\enemy_type1\\enemy1.obj";
        tex_dir_rel = "DATA\\assets\\enemy\\enemy_type1\\";
        tex_files = soldier_tex_files; tex_file_count = 5;
        mtl_map = soldier_mtl_map; mtl_map_count = (int)(sizeof(soldier_mtl_map)/sizeof(soldier_mtl_map[0]));
        base_name = "enemy1_idle1";
        idle_names = soldier_idle_names; idle_count = 7; idle_fps = 4;
        walk_names = soldier_walk_names; walk_count = 5; walk_fps = 8;
        atk_names = soldier_atk_names; atk_count = 3; atk_fps = 6;
        damage_names = soldier_damage_names; damage_count = 2; damage_fps = 8;
        gettingup_names = soldier_gettingup_names; gettingup_count = 2; gettingup_fps = 8;
        die_names = soldier_die_names; die_count = 5; die_fps = 8;
        corpse_names0 = soldier_corpse_names0; corpse0_count = 1;
        corpse_names1 = soldier_corpse_names1; corpse1_count = 1;
    }

    Mesh ref = {0};
    if(!mesh_load_obj_object_multi_tex(&ref, obj_rel, exe_dir, base_name,
                                       tex_dir_rel, tex_files, tex_file_count,
                                       mtl_map, mtl_map_count, default_tex_slot)){
        if(!build_fallback_box_anim(&a->idle)) return false;
        a->idle_h = a->idle.model_height;
        a->walk_h = a->attack_h = a->damage_h = a->gettingup_h = a->die_h = a->corpse_h = a->idle_h;
        a->idle_d = a->walk_d = a->attack_d = a->damage_d = a->gettingup_d = a->die_d = a->corpse_d = 0.0f;
        return true;
    }

    const Vec3 bbmin = ref.bbox_min;
    const Vec3 bbmax = ref.bbox_max;
    const float stand_h = (bbmax.y - bbmin.y);
    const Vec3 pivot = v3((bbmin.x + bbmax.x)*0.5f, bbmin.y, (bbmin.z + bbmax.z)*0.5f);
    mesh_free(&ref);

    if(!build_anim_from_obj_pack(&a->idle, obj_rel, exe_dir, base_name, pivot,
                                 tex_dir_rel, tex_files, tex_file_count,
                                 mtl_map, mtl_map_count, default_tex_slot,
                                 idle_names, idle_count, idle_fps, &a->idle_d)){
        if(!build_fallback_box_anim(&a->idle)) return false;
        a->idle_d = a->idle.duration;
    }

    if(walk_names && walk_count > 0){
        build_anim_from_obj_pack(&a->walk, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                 mtl_map, mtl_map_count, default_tex_slot, walk_names, walk_count, walk_fps, &a->walk_d);
    }
    if(atk_names && atk_count > 0){
        build_anim_from_obj_pack(&a->attack, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                 mtl_map, mtl_map_count, default_tex_slot, atk_names, atk_count, atk_fps, &a->attack_d);
    }
    if(damage_names && damage_count > 0){
        build_anim_from_obj_pack(&a->damage, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                 mtl_map, mtl_map_count, default_tex_slot, damage_names, damage_count, damage_fps, &a->damage_d);
    }
    if(gettingup_names && gettingup_count > 0){
        build_anim_from_obj_pack(&a->gettingup, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                 mtl_map, mtl_map_count, default_tex_slot, gettingup_names, gettingup_count, gettingup_fps, &a->gettingup_d);
    }
    if(die_names && die_count > 0){
        if(!build_anim_from_obj_pack(&a->die, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                     mtl_map, mtl_map_count, default_tex_slot, die_names, die_count, die_fps, &a->die_d)){
            a->die_d = 0.0f;
        }
    }
    if(corpse_names0 && corpse0_count > 0){
        if(!build_anim_from_obj_pack(&a->corpse, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                     mtl_map, mtl_map_count, default_tex_slot, corpse_names0, corpse0_count, 1, &a->corpse_d)){
            if(corpse_names1 && corpse1_count > 0){
                if(!build_anim_from_obj_pack(&a->corpse, obj_rel, exe_dir, base_name, pivot, tex_dir_rel, tex_files, tex_file_count,
                                             mtl_map, mtl_map_count, default_tex_slot, corpse_names1, corpse1_count, 1, &a->corpse_d)){
                    a->corpse_d = 0.0f;
                }
            }else{
                a->corpse_d = 0.0f;
            }
        }
    }

    a->idle_h = (stand_h > 1e-6f) ? stand_h : a->idle.model_height;
    if(a->idle_h < 1e-6f) a->idle_h = 1.0f;
    a->walk_h = a->attack_h = a->damage_h = a->gettingup_h = a->die_h = a->corpse_h = a->idle_h;
    return true;
}

void enemy_assets_free(EnemyRenderAssets* a){
    if(!a) return;
    fbx_anim_baked_free(&a->idle);
    fbx_anim_baked_free(&a->walk);
    fbx_anim_baked_free(&a->attack);
    fbx_anim_baked_free(&a->damage);
    fbx_anim_baked_free(&a->gettingup);
    fbx_anim_baked_free(&a->die);
    fbx_anim_baked_free(&a->corpse);
    memset(a, 0, sizeof(*a));
}
