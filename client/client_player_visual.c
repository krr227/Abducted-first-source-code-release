#include "client_player_visual.h"
#include "../src/config.h"
#include "../src/pathutil.h"
#include <string.h>
#include <stdio.h>

static const char* g_tex_files[] = {
    "enemy1_body.bmp",
    "enemy1_face.bmp",
    "enemy1_pants.bmp",
    "enemy1_shoulder.bmp",
    "enemy1_torso.bmp"
};

static const ObjMtlKeyMap g_mtl_map[] = {
    {"face", 1},
    {"pant", 2},
    {"pants", 2},
    {"shoulder", 3},
    {"torso1", 0},
    {"torso2", 4},
    {"torso", 4},
    {"test", 0},
    {"body", 0}
};

static bool load_one(Mesh* m, const char* exe_dir, const char* obj_path, const char* obj_name){
    return mesh_load_obj_object_multi_tex(
        m,
        obj_path,
        exe_dir,
        obj_name,
        "DATA/assets/enemy/enemy_type1",
        g_tex_files,
        (int)(sizeof(g_tex_files) / sizeof(g_tex_files[0])),
        g_mtl_map,
        (int)(sizeof(g_mtl_map) / sizeof(g_mtl_map[0])),
        0);
}

static float mesh_height(const Mesh* m){
    if(!m) return 0.0f;
    return m->bbox_max.y - m->bbox_min.y;
}

bool client_player_visuals_load(ClientPlayerVisualSet* out, const char* exe_dir){
    static const char* idle_names[] = {
        "enemy1_idle1", "enemy1_idle2", "enemy1_idle3", "enemy1_idle4", "enemy1_idle5", "enemy1_idle6", "enemy1_idle7"
    };
    static const char* walk_names[] = {
        "enemy1_walk1", "enemy1_walk2", "enemy1_walk3", "enemy1_walk4", "enemy1_walk5"
    };
    static const char* attack_names[] = {
        "enemy1_attack1", "enemy1_attack2", "enemy1_attack3"
    };
    static const char* damage_names[] = {
        "enemy1_damage1", "enemy1_damage2"
    };
    static const char* dying_names[] = {
        "enemy1_dying1", "enemy1_dying2", "enemy1_dying3", "enemy1_dying4", "enemy1_dying5"
    };
    char obj_path[1024];
    float h = 0.0f;

    if(!out) return false;
    memset(out, 0, sizeof(*out));
    path_build(obj_path, sizeof(obj_path), exe_dir, "DATA/assets/enemy/enemy_type1/enemy1.obj");

    for(int i = 0; i < (int)(sizeof(idle_names) / sizeof(idle_names[0])) && out->idle_count < (int)(sizeof(out->idle) / sizeof(out->idle[0])); ++i){
        if(load_one(&out->idle[out->idle_count], exe_dir, obj_path, idle_names[i])) out->idle_count++;
    }
    for(int i = 0; i < (int)(sizeof(walk_names) / sizeof(walk_names[0])) && out->walk_count < (int)(sizeof(out->walk) / sizeof(out->walk[0])); ++i){
        if(load_one(&out->walk[out->walk_count], exe_dir, obj_path, walk_names[i])) out->walk_count++;
    }
    for(int i = 0; i < (int)(sizeof(attack_names) / sizeof(attack_names[0])) && out->attack_count < (int)(sizeof(out->attack) / sizeof(out->attack[0])); ++i){
        if(load_one(&out->attack[out->attack_count], exe_dir, obj_path, attack_names[i])) out->attack_count++;
    }
    for(int i = 0; i < (int)(sizeof(damage_names) / sizeof(damage_names[0])) && out->damage_count < (int)(sizeof(out->damage) / sizeof(out->damage[0])); ++i){
        if(load_one(&out->damage[out->damage_count], exe_dir, obj_path, damage_names[i])) out->damage_count++;
    }
    for(int i = 0; i < (int)(sizeof(dying_names) / sizeof(dying_names[0])) && out->dying_count < (int)(sizeof(out->dying) / sizeof(out->dying[0])); ++i){
        if(load_one(&out->dying[out->dying_count], exe_dir, obj_path, dying_names[i])) out->dying_count++;
    }

    out->corpse_ok = load_one(&out->corpse, exe_dir, obj_path, "enemy1_corpse") ? 1 : 0;
    if(!out->corpse_ok) out->corpse_ok = load_one(&out->corpse, exe_dir, obj_path, "corpse") ? 1 : 0;

    if(out->idle_count > 0) h = mesh_height(&out->idle[0]);
    if(h <= 0.01f && out->walk_count > 0) h = mesh_height(&out->walk[0]);
    out->scale = (h > 0.01f) ? (PLAYER_HEIGHT / h) : 1.0f;

    return out->idle_count > 0;
}

void client_player_visuals_free(ClientPlayerVisualSet* set){
    if(!set) return;
    for(int i = 0; i < (int)(sizeof(set->idle) / sizeof(set->idle[0])); ++i) mesh_free(&set->idle[i]);
    for(int i = 0; i < (int)(sizeof(set->walk) / sizeof(set->walk[0])); ++i) mesh_free(&set->walk[i]);
    for(int i = 0; i < (int)(sizeof(set->attack) / sizeof(set->attack[0])); ++i) mesh_free(&set->attack[i]);
    for(int i = 0; i < (int)(sizeof(set->damage) / sizeof(set->damage[0])); ++i) mesh_free(&set->damage[i]);
    for(int i = 0; i < (int)(sizeof(set->dying) / sizeof(set->dying[0])); ++i) mesh_free(&set->dying[i]);
    mesh_free(&set->corpse);
    memset(set, 0, sizeof(*set));
}

void client_remote_player_update(ClientRemotePlayer* rp, float dt, const NetPlayerState* st){
    Vec3 target;
    if(!rp || !st) return;
    rp->active = st->connected ? 1 : 0;
    rp->id = st->id;
    strncpy(rp->name, st->name, MP_MAX_NAME);
    rp->name[MP_MAX_NAME] = 0;
    rp->pos = v3(st->pos_x, st->pos_y, st->pos_z);
    rp->yaw = st->yaw;
    rp->hp = st->hp;
    rp->kills = st->kills;
    rp->alive = st->alive ? 1 : 0;
    if(rp->anim != (PlayerAnimState)st->anim_state) rp->anim_time = 0.0f;
    rp->anim = (PlayerAnimState)st->anim_state;
    target = rp->pos;
    if(rp->render_pos.x == 0.0f && rp->render_pos.y == 0.0f && rp->render_pos.z == 0.0f) rp->render_pos = target;
    rp->render_pos = v3_add(rp->render_pos, v3_mul(v3_sub(target, rp->render_pos), dt * 10.0f));
    rp->render_yaw += (rp->yaw - rp->render_yaw) * (dt * 10.0f);
    rp->anim_time += dt;
}

static const Mesh* pick_mesh(const ClientRemotePlayer* rp, const ClientPlayerVisualSet* set){
    int idx = 0;
    if(!rp || !set) return NULL;
    switch(rp->anim){
        case PLAYER_ANIM_WALK:
            if(set->walk_count > 0){ idx = (int)(rp->anim_time * 9.0f) % set->walk_count; return &set->walk[idx]; }
            break;
        case PLAYER_ANIM_ATTACK:
            if(set->attack_count > 0){ idx = (int)(rp->anim_time * 10.0f); if(idx >= set->attack_count) idx = set->attack_count - 1; return &set->attack[idx]; }
            break;
        case PLAYER_ANIM_DAMAGE:
            if(set->damage_count > 0){ idx = (int)(rp->anim_time * 12.0f); if(idx >= set->damage_count) idx = set->damage_count - 1; return &set->damage[idx]; }
            break;
        case PLAYER_ANIM_DYING:
            if(set->dying_count > 0){ idx = (int)(rp->anim_time * 8.0f); if(idx >= set->dying_count) idx = set->dying_count - 1; return &set->dying[idx]; }
            break;
        case PLAYER_ANIM_CORPSE:
            if(set->corpse_ok) return &set->corpse;
            break;
        case PLAYER_ANIM_IDLE:
        default:
            if(set->idle_count > 0){ idx = (int)(rp->anim_time * 4.0f) % set->idle_count; return &set->idle[idx]; }
            break;
    }
    return (set->idle_count > 0) ? &set->idle[0] : NULL;
}

void client_remote_player_render(const ClientRemotePlayer* rp, const ClientPlayerVisualSet* set, Framebuffer* fb, const World* world, const Camera* cam, float fov_deg){
    const Mesh* m;
    Vec3 draw_pos;
    float y_fix;
    if(!rp || !set || !rp->active) return;
    m = pick_mesh(rp, set);
    if(!m) return;
    draw_pos = rp->render_pos;
    y_fix = -m->bbox_min.y * set->scale;
    draw_pos.y += y_fix;
    if(rp->anim == PLAYER_ANIM_CORPSE){
        float idle_min_y = (set->idle_count > 0) ? set->idle[0].bbox_min.y : m->bbox_min.y;
        draw_pos.y += (idle_min_y - m->bbox_min.y) * set->scale;
    }
    renderer_draw_mesh_world_ypr(fb, world, cam, fov_deg, m, draw_pos, rp->render_yaw, 0.0f, 0.0f, v3(0,0,0), set->scale);
}
