/*
  enemy_ai.c
  Enemy AI update, drawing, hitscan damage, blood/gore effects.
*/

#include "enemy_ai.h"
#include "gore.h"
#include "bmp.h"
#include "pathutil.h"
#include "obj.h"
#include "config.h"
#include "fixed16.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef KR_PI_F
#define KR_PI_F 3.14159265358979323846f
#endif

static bool str_icontains_c(const char* s, const char* needle){
    if(!s || !needle || !needle[0]) return false;

    for(const char* p=s; *p; ++p){
        const char* a=p;
        const char* b=needle;
        while(*a && *b){
            char ca=*a, cb=*b;
            if(ca>='A' && ca<='Z') ca = (char)(ca - 'A' + 'a');
            if(cb>='A' && cb<='Z') cb = (char)(cb - 'A' + 'a');
            if(ca!=cb) break;
            ++a; ++b;
        }
        if(!*b) return true;
    }
    return false;
}

static float v2_len(float x, float z){ return sqrtf(x*x + z*z); }
static uint32_t enemy_rng_state = 0x51633e2du;
static uint32_t enemy_rng_u32(void){ uint32_t x = enemy_rng_state; x ^= x << 13; x ^= x >> 17; x ^= x << 5; enemy_rng_state = x; return x; }
static float enemy_rng_f01(void){ return (float)(enemy_rng_u32() & 0x00FFFFFFu) / (float)0x01000000u; }

static void enemy_play_sfx(const AudioClip* clip, const char* fallback_path){
    if(clip && clip->samples && clip->frame_count){
        platform_audio_play_sfx(clip, 1.0f);
    }else if(fallback_path && fallback_path[0]){
        platform_play_wav(fallback_path);
    }
}

bool enemy_sys_load_audio_assets(EnemySystem* s, const char* exe_dir){
    if(!s || !exe_dir) return false;

    char wav_damage[1024], wav_die[1024], wav_attack[1024];
    path_build(wav_damage, (int)sizeof(wav_damage), exe_dir, "DATA\\general sound\\enemy\\en1_damage.wav");
    path_build(wav_die,    (int)sizeof(wav_die),    exe_dir, "DATA\\general sound\\enemy\\en1_die.wav");
    path_build(wav_attack, (int)sizeof(wav_attack), exe_dir, "DATA\\general sound\\enemy\\en1_attack.wav");

    memset(&s->sfx_damage, 0, sizeof(s->sfx_damage));
    memset(&s->sfx_die,    0, sizeof(s->sfx_die));
    memset(&s->sfx_attack, 0, sizeof(s->sfx_attack));

    bool any = false;
    if(platform_audio_load_wav(&s->sfx_damage, wav_damage)) any = true;
    if(platform_audio_load_wav(&s->sfx_die,    wav_die))    any = true;
    if(platform_audio_load_wav(&s->sfx_attack, wav_attack)) any = true;
    return any;
}

static bool ray_aabb(Vec3 ro, Vec3 rd, Vec3 bmin, Vec3 bmax, float tmin, float tmax, float* out_t){

    float t0=tmin, t1=tmax;

    float invx = (fabsf(rd.x) > 1e-8f) ? (1.0f/rd.x) : 1e30f;
    float invy = (fabsf(rd.y) > 1e-8f) ? (1.0f/rd.y) : 1e30f;
    float invz = (fabsf(rd.z) > 1e-8f) ? (1.0f/rd.z) : 1e30f;

    float tx0 = (bmin.x - ro.x)*invx;
    float tx1 = (bmax.x - ro.x)*invx;
    if(tx0>tx1){ float tmp=tx0; tx0=tx1; tx1=tmp; }
    t0 = (tx0>t0)?tx0:t0;
    t1 = (tx1<t1)?tx1:t1;
    if(t1 < t0) return false;

    float ty0 = (bmin.y - ro.y)*invy;
    float ty1 = (bmax.y - ro.y)*invy;
    if(ty0>ty1){ float tmp=ty0; ty0=ty1; ty1=tmp; }
    t0 = (ty0>t0)?ty0:t0;
    t1 = (ty1<t1)?ty1:t1;
    if(t1 < t0) return false;

    float tz0 = (bmin.z - ro.z)*invz;
    float tz1 = (bmax.z - ro.z)*invz;
    if(tz0>tz1){ float tmp=tz0; tz0=tz1; tz1=tmp; }
    t0 = (tz0>t0)?tz0:t0;
    t1 = (tz1<t1)?tz1:t1;
    if(t1 < t0) return false;

    if(out_t) *out_t = t0;
    return true;
}

void enemy_sys_init(EnemySystem* s){
    if(!s) return;
    memset(s, 0, sizeof(*s));
}

void enemy_sys_free(EnemySystem* s){
    if(!s) return;
    platform_audio_free_clip(&s->sfx_damage);
    platform_audio_free_clip(&s->sfx_die);
    platform_audio_free_clip(&s->sfx_attack);

    if(s->guts_loaded){
        mesh_free(&s->guts_mesh);
        s->guts_loaded = false;
    }
    if(s->blood_loaded){
        tex_free(&s->blood_tex);
        s->blood_loaded = false;
    }

    free(s->items);
    free(s->leaf_enemy_offsets);
    free(s->leaf_enemy_indices);
    free(s->query_enemy_stamp);
    memset(s, 0, sizeof(*s));
}

static void enemy_sys_rebuild_leaf_buckets(EnemySystem* s, const World* w){
    if(!s) return;
    free(s->leaf_enemy_offsets); s->leaf_enemy_offsets = NULL;
    free(s->leaf_enemy_indices); s->leaf_enemy_indices = NULL;
    s->leaf_enemy_index_count = 0;
    s->leaf_enemy_leaf_cap = 0;

    const int leaf_cap = (w && w->bsp_nodes && w->bsp_node_count > 0) ? (int)w->bsp_node_count : 1;
    if(leaf_cap <= 0 || s->count <= 0) return;

    s->leaf_enemy_offsets = (int*)calloc((size_t)leaf_cap + 1u, sizeof(int));
    if(!s->leaf_enemy_offsets) return;
    for(int i=0; i<s->count; ++i){
        const Enemy* e = &s->items[i];
        if(!e->active) continue;
        int leaf = e->bsp_leaf;
        if(leaf < 0 || leaf >= leaf_cap) leaf = 0;
        s->leaf_enemy_offsets[leaf + 1]++;
        s->leaf_enemy_index_count++;
    }
    for(int i=1; i<=leaf_cap; ++i) s->leaf_enemy_offsets[i] += s->leaf_enemy_offsets[i - 1];
    s->leaf_enemy_indices = (int*)malloc((size_t)(s->leaf_enemy_index_count > 0 ? s->leaf_enemy_index_count : 1) * sizeof(int));
    if(!s->leaf_enemy_indices){ free(s->leaf_enemy_offsets); s->leaf_enemy_offsets = NULL; s->leaf_enemy_index_count = 0; return; }
    int* cursor = (int*)malloc((size_t)leaf_cap * sizeof(int));
    if(!cursor){ free(s->leaf_enemy_offsets); s->leaf_enemy_offsets = NULL; free(s->leaf_enemy_indices); s->leaf_enemy_indices = NULL; s->leaf_enemy_index_count = 0; return; }
    memcpy(cursor, s->leaf_enemy_offsets, (size_t)leaf_cap * sizeof(int));
    for(int i=0; i<s->count; ++i){
        const Enemy* e = &s->items[i];
        if(!e->active) continue;
        int leaf = e->bsp_leaf;
        if(leaf < 0 || leaf >= leaf_cap) leaf = 0;
        s->leaf_enemy_indices[cursor[leaf]++] = i;
    }
    free(cursor);
    s->leaf_enemy_leaf_cap = leaf_cap;
    if(!s->query_enemy_stamp){
        s->query_enemy_stamp = (uint32_t*)calloc((size_t)(s->count > 0 ? s->count : 1), sizeof(uint32_t));
        s->query_enemy_stamp_counter = 1u;
    }
}

static uint32_t enemy_sys_next_query_stamp(EnemySystem* s){
    if(!s || !s->query_enemy_stamp) return 0u;
    s->query_enemy_stamp_counter++;
    if(s->query_enemy_stamp_counter == 0u){
        memset(s->query_enemy_stamp, 0, (size_t)(s->count > 0 ? s->count : 1) * sizeof(uint32_t));
        s->query_enemy_stamp_counter = 1u;
    }
    return s->query_enemy_stamp_counter;
}

static int enemy_sys_collect_leaf_candidates(EnemySystem* s, const World* w,
                                             float minx, float maxx, float minz, float maxz,
                                             int* out_indices, int max_indices){
    if(!s || !w || !out_indices || max_indices <= 0) return 0;
    if(!s->leaf_enemy_offsets || !s->leaf_enemy_indices || s->leaf_enemy_leaf_cap <= 0 || !w->bsp_nodes){
        int count = 0; for(int i=0; i<s->count && count < max_indices; ++i) if(s->items[i].active) out_indices[count++] = i; return count;
    }
    int leafs[256];
    int leaf_count = world_bsp_gather_leafs_aabb(w, minx, maxx, minz, maxz, leafs, 256);
    if(leaf_count <= 0){ int count = 0; for(int i=0; i<s->count && count < max_indices; ++i) if(s->items[i].active) out_indices[count++] = i; return count; }
    const uint32_t stamp = enemy_sys_next_query_stamp(s);
    int out_count = 0;
    for(int li=0; li<leaf_count; ++li){
        int leaf = leafs[li];
        if(leaf < 0 || leaf >= s->leaf_enemy_leaf_cap) continue;
        int start = s->leaf_enemy_offsets[leaf];
        int end = s->leaf_enemy_offsets[leaf + 1];
        for(int k=start; k<end && out_count < max_indices; ++k){
            int enemy_i = s->leaf_enemy_indices[k];
            if(enemy_i < 0 || enemy_i >= s->count) continue;
            if(s->query_enemy_stamp && s->query_enemy_stamp[enemy_i] == stamp) continue;
            if(s->query_enemy_stamp) s->query_enemy_stamp[enemy_i] = stamp;
            out_indices[out_count++] = enemy_i;
        }
    }
    return out_count;
}

bool enemy_sys_load_gore_assets(EnemySystem* s, const char* exe_dir){
    if(!s || !exe_dir) return false;

    // Guts mesh (OBJ+MTL+BMP) - optional
    if(!s->guts_loaded){
        if(mesh_load_obj(&s->guts_mesh, "DATA\\assets\\general mesh\\gores\\guts.obj", exe_dir)){
            s->guts_h = s->guts_mesh.bbox_max.y - s->guts_mesh.bbox_min.y;
            if(s->guts_h < 1e-6f) s->guts_h = 1.0f;
            s->guts_miny = s->guts_mesh.bbox_min.y;
            s->guts_loaded = true;
        }
    }

    // Blood decal texture - optional
    if(!s->blood_loaded){
        char blood_path[1024];
        path_build(blood_path, sizeof(blood_path), exe_dir, "DATA\\assets\\gen_tex\\blood.bmp");
        if(tex_load_bmp(&s->blood_tex, blood_path)){
            s->blood_loaded = true;
        }
    }

    // Return true if at least one asset loaded (effects degrade gracefully).
    return s->guts_loaded || s->blood_loaded;
}

static Enemy* enemy_sys_add(EnemySystem* s){
    if(!s) return NULL;
    if(s->count + 1 > s->cap){
        int nc = s->cap ? (s->cap * 2) : 16;
        Enemy* ni = (Enemy*)realloc(s->items, (size_t)nc * sizeof(Enemy));
        if(!ni) return NULL;
        s->items = ni;
        s->cap = nc;
    }
    Enemy* e = &s->items[s->count++];
    memset(e, 0, sizeof(*e));
    e->active = true;
    e->state = ENEMY_IDLE;
    e->type = ENEMY_TYPE_SOLDIER;
    // Default: ranged soldier. Specific enemy types can override after spawn.
    e->desired_stop = 6.0f;
    e->hp = 2.0f;

    e->bloodiness = 0.0f;
    e->anim_time = 0.0f;
    e->think_accum = 0.0f;
    e->anim_accum = 0.0f;
    e->los_accum = 0.0f;
    e->next_los_dt = 0.0f;
    e->bsp_leaf = -1;
    e->cached_can_see = false;
    e->move_amount = 0.0f;
    e->attack_anim_t = 0.0f;
    e->dying_t = 0.0f;
    e->corpse_t = 0.0f;
    e->ragdoll_active = false;
    e->ragdoll_t = 0.0f;
    e->ragdoll_pitch_target = 0.0f;
    e->ragdoll_roll_target = 0.0f;
    return e;
}

static Vec3 clamp_into_bounds(const World* w, Vec3 p, float pad){
    if(!w || !w->bounds_valid) return p;
    p.x = clampf(p.x, w->bounds_min.x + pad, w->bounds_max.x - pad);
    p.z = clampf(p.z, w->bounds_min.z + pad, w->bounds_max.z - pad);
    return p;
}

// Capsule-based grounding for hollow (single-sheet) worlds.
// We avoid raycast snaps, which can miss thin platforms for a frame and then
// snap to a much lower floor -> apparent teleport.
static void enemy_settle_capsule(const World* w, Vec3* p, float radius, float height){
    if(!w || !p) return;

    // Unstuck + settle for shell maps.
    // A marker can sit exactly on a sheet; if we resolve in the wrong direction
    // we can end up embedded and effectively "not spawned" (culled / stuck).
    for(int it=0; it<48; ++it){
        Vec3 before = *p;
        bool col = world_collide_entity(w, p, radius, height, 0.25f * height);
        if(!col) break;
        if(p->y < before.y - 1e-5f){
            *p = before;
            p->y += 0.08f;
        }
    }

    // Small downward nudge to find support, then final settle passes.
    p->y -= 0.03f;
    for(int it=0; it<6; ++it){
        if(!world_collide_entity(w, p, radius, height, 0.25f * height)) break;
    }
}

static void enemy_fall_and_settle(const World* w, Vec3* p, float radius, float height, float dt){
    if(!w || !p) return;
    // Simple gravity without adding new state to Enemy.
    // Substep to avoid tunneling through 0-thickness platforms.
    const float g = 20.0f;
    const float MAX_DY_STEP = 0.06f;
    float remaining = dt;
    float vel_y = -g; // steady fall speed approximation
    int guard = 0;
    while(remaining > 0.0f && guard++ < 16){
        float dy_pred = vel_y * remaining;
        float step_dt = remaining;
        float ady = fabsf(dy_pred);
        if(ady > MAX_DY_STEP && ady > 1e-6f){
            step_dt = remaining * (MAX_DY_STEP / ady);
            if(step_dt < 1e-4f) step_dt = 1e-4f;
        }
        p->y += vel_y * step_dt;
        enemy_settle_capsule(w, p, radius, height);
        remaining -= step_dt;
    }
}

static bool line_of_sight(const World* w, Vec3 a, Vec3 b){
    Vec3 d = v3_sub(b, a);
    float dist = v3_len(d);
    if(dist < 1e-4f) return true;
    Vec3 rd = v3_mul(d, 1.0f/dist);
    RayHit hit;
    if(world_raycast(w, a, rd, 0.05f, dist - 0.05f, &hit)){
        return false;
    }
    return true;
}

static bool can_see_player(const World* w, const Enemy* e, const FpsController* player){
    if(!w || !e || !player) return false;

    const int player_leaf = world_bsp_leaf_at_point(w, player->pos.x, player->pos.z);
    if(e->bsp_leaf >= 0 && player_leaf >= 0){
        if(!world_bsp_leafs_near_each_other(w, e->bsp_leaf, player_leaf, 18.0f)) return false;
    }

    Vec3 e_eye = v3(e->pos.x, e->pos.y + e->height * 0.85f, e->pos.z);
    Vec3 p_eye = player->pos;
    Vec3 to = v3_sub(p_eye, e_eye);
    float dist = v3_len(to);
    if(dist > 25.0f) return false;

    Vec3 to_n = v3_mul(to, 1.0f / (dist > 1e-6f ? dist : 1.0f));
    Vec3 fwd = yaw_forward(e->yaw);

    const float fov_deg = 75.0f;
    float cos_half = cosf((fov_deg * (float)KR_PI_F / 180.0f) * 0.5f);
    float dprod = v3_dot(fwd, v3(to_n.x, 0.0f, to_n.z));
    if(dprod < cos_half) return false;

    return line_of_sight(w, e_eye, p_eye);
}

static float enemy_anim_tick_dt(float dist){
    if(dist < 8.0f)  return 1.0f / 60.0f;
    if(dist < 16.0f) return 1.0f / 24.0f;
    if(dist < 28.0f) return 1.0f / 12.0f;
    return 1.0f / 8.0f;
}

static float enemy_think_tick_dt(float dist, bool active_zone){
    if(active_zone || dist < 10.0f) return 1.0f / 30.0f;
    if(dist < 18.0f) return 0.08f;
    if(dist < 30.0f) return 0.16f;
    return 0.28f;
}

static bool enemy_is_in_active_leaf_zone(const World* w, const Enemy* e, const FpsController* player, float dist_xz){
    if(!w || !e || !player) return true;
    if(!w->bsp_nodes || e->bsp_leaf < 0) return (dist_xz < 20.0f);
    if(world_bsp_leaf_near_point(w, e->bsp_leaf, player->pos, 10.0f)) return true;
    return dist_xz < 14.0f;
}

static void try_move_with_avoidance(const World* w, Enemy* e, Vec3 desired_dir, float step){
    if(!w || !e) return;
    if(v3_len(desired_dir) < 1e-6f) return;

    float yaw = atan2f(desired_dir.z, desired_dir.x);
    const float offsets[3] = { 0.0f, +60.0f*(float)KR_PI_F/180.0f, -60.0f*(float)KR_PI_F/180.0f };

    Vec3 best_pos = e->pos;
    float best_adv = -1e30f;

    Vec3 to_player_dir = desired_dir;

    // Move in small sub-steps to avoid tunneling through 0-thickness walls.
    // Matches the player's "hard clip" behavior in main.c.
    const float MAX_STEP = 0.10f; // hard-coded (world units)

    for(int i=0;i<3;i++){
        float y = yaw + offsets[i];
        Vec3 dir = yaw_forward(y);
        Vec3 cand = e->pos;

        float len = fabsf(step);
        int steps = (len > 1e-6f) ? (int)ceilf(len / MAX_STEP) : 1;
        if(steps < 1) steps = 1;
        if(steps > 64) steps = 64;
        float ds = step / (float)steps;
        for(int si=0; si<steps; ++si){
            cand.x += dir.x * ds;
            cand.z += dir.z * ds;
            cand = clamp_into_bounds(w, cand, e->radius + 0.05f);
            enemy_settle_capsule(w, &cand, e->radius, e->height);
            world_collide_entity(w, &cand, e->radius, e->height, 0.25f * e->height);
        }

        cand = clamp_into_bounds(w, cand, e->radius + 0.05f);
        enemy_settle_capsule(w, &cand, e->radius, e->height);

        Vec3 before = cand;
        bool collided = world_collide_entity(w, &cand, e->radius, e->height, 0.25f * e->height);

        float moved = v2_len(cand.x - e->pos.x, cand.z - e->pos.z);

        float adv = v3_dot(v3_norm(v3(cand.x - e->pos.x, 0, cand.z - e->pos.z)), to_player_dir) * moved;
        if(collided) adv -= 0.15f;

        adv -= (moved < step*0.25f) ? 0.25f : 0.0f;

        (void)before;
        if(adv > best_adv){
            best_adv = adv;
            best_pos = cand;
            e->yaw = y;
        }
    }

    e->pos = best_pos;
}

void enemy_sys_spawn_from_world(EnemySystem* s, const World* w, float player_height){
    if(!s || !w) return;

    const float height = player_height;
    const float radius = height * 0.25f;

    int spawned = 0;

    for(size_t i=0;i<w->marker_count;i++){
        const WorldMarker* m = &w->markers[i];
        EnemyType spawn_type;
        if(str_icontains_c(m->name, "enemy1_spawn")) spawn_type = ENEMY_TYPE_SOLDIER;
        else if(str_icontains_c(m->name, "enemy_dog")) spawn_type = ENEMY_TYPE_DOG;
        else continue;

        Enemy* e = enemy_sys_add(s);
        if(!e) break;

        e->type = spawn_type;
        if(spawn_type == ENEMY_TYPE_DOG){
            e->height = height * 0.58f;
            e->radius = radius * 0.92f;
            e->desired_stop = 1.15f;
            e->hp = 1.5f;
        }else{
            e->height = height;
            e->radius = radius;
            e->desired_stop = 6.0f;
            e->hp = 2.0f;
        }

        Vec3 p = m->pos;
        p = clamp_into_bounds(w, p, radius + 0.10f);
        enemy_settle_capsule(w, &p, e->radius, e->height);

        Vec3 base = p;
        Vec3 best = p;
        float best_dist = 1e30f;
        for(int ring=0; ring<6; ring++){
            float r = 0.35f * (float)ring;
            for(int k=0;k<8;k++){
                float ang = (float)k * (2.0f*(float)KR_PI_F/8.0f);
                Vec3 cand = v3(base.x + cosf(ang)*r, base.y, base.z + sinf(ang)*r);
                cand = clamp_into_bounds(w, cand, radius + 0.10f);
                enemy_settle_capsule(w, &cand, e->radius, e->height);
                Vec3 before = cand;
                bool col = world_collide_entity(w, &cand, radius, height, 0.25f*height);
                float push = v3_len(v3_sub(cand, before));
                if(!col || push < 0.01f){
                    best = cand;
                    best_dist = 0.0f;
                    goto done_spot;
                }
                if(push < best_dist){
                    best_dist = push;
                    best = cand;
                }
            }
        }
done_spot:

        e->pos = best;

        Vec3 f = m->forward;
        if(v2_len(f.x, f.z) < 1e-4f) f = v3(0,0,1);
        e->yaw = atan2f(f.z, f.x);

        spawned++;
    }

    if(spawned == 0){
        Enemy* e = enemy_sys_add(s);
        if(e){
            e->type = ENEMY_TYPE_SOLDIER;
            e->height = height;
            e->radius = radius;
            e->desired_stop = 6.0f;
            e->hp = 2.0f;
            e->pos = v3(0,0,2);
            e->pos = clamp_into_bounds(w, e->pos, radius + 0.10f);
            enemy_settle_capsule(w, &e->pos, e->radius, e->height);
        }
    }

}

void enemy_sys_update(EnemySystem* s, const World* w, FpsController* player, float dt, float* out_damage){
    if(!s || !w || !player) return;
    if(out_damage) *out_damage = 0.0f;

    if(s->sound_timer > 0.0f){
        s->sound_timer -= dt;
        if(s->sound_timer <= 0.0f){
            s->sound_timer = 0.0f;
            s->sound_active = false;
        }
    }

    for(int i=0;i<s->count;i++){
        Enemy* e = &s->items[i];
        if(!e->active) continue;
        e->bsp_leaf = world_bsp_leaf_at_point(w, e->pos.x, e->pos.z);
    }
    enemy_sys_rebuild_leaf_buckets(s, w);

    for(int i=0;i<s->count;i++){
        Enemy* e = &s->items[i];
        if(!e->active) continue;

        const Vec3 e_eye = v3(e->pos.x, e->pos.y + e->height * 0.85f, e->pos.z);
        const Vec3 p_eye = player->pos;
        Vec3 toP3 = v3_sub(p_eye, e_eye);
        float dist = v3_len(toP3);
        float dist_xz = v2_len(p_eye.x - e_eye.x, p_eye.z - e_eye.z);
        bool active_zone = enemy_is_in_active_leaf_zone(w, e, player, dist_xz) || e->seen_timer > 0.0f || e->state == ENEMY_CHASE || e->state == ENEMY_ATTACK;

        e->anim_accum += dt;
        float anim_tick = enemy_anim_tick_dt(dist);
        while(e->anim_accum >= anim_tick){
            e->anim_time += anim_tick;
            e->anim_accum -= anim_tick;
        }

        if(e->hurt_anim_t > 0.0f){
            e->hurt_anim_t -= dt;
            if(e->hurt_anim_t <= 0.0f){
                e->hurt_anim_t = 0.0f;
                e->gettingup_anim_t = 0.20f;
            }
            e->move_amount = 0.0f;
            e->attack_anim_t = 0.0f;
        }
        if(e->gettingup_anim_t > 0.0f){
            e->gettingup_anim_t -= dt;
            if(e->gettingup_anim_t < 0.0f) e->gettingup_anim_t = 0.0f;
            e->move_amount = 0.0f;
            e->attack_anim_t = 0.0f;
        }

        if(e->hurt_anim_t > 0.0f || e->gettingup_anim_t > 0.0f){
            e->pos = clamp_into_bounds(w, e->pos, e->radius + 0.05f);
            enemy_fall_and_settle(w, &e->pos, e->radius, e->height, dt);
            continue;
        }

        e->pos = clamp_into_bounds(w, e->pos, e->radius + 0.05f);
        enemy_fall_and_settle(w, &e->pos, e->radius, e->height, dt);
        if(e->state == ENEMY_DYING){
            if(e->dying_t > 0.0f) e->dying_t -= dt;
            if(e->dying_t <= 0.0f){
                e->state = ENEMY_CORPSE;
                e->corpse_t = -1.0f;
            }
            continue;
        }
        if(e->state == ENEMY_CORPSE) continue;

        if(e->attack_cooldown > 0.0f){
            e->attack_cooldown -= dt;
            if(e->attack_cooldown < 0.0f) e->attack_cooldown = 0.0f;
        }
        if(e->attack_anim_t > 0.0f){
            e->attack_anim_t -= dt;
            if(e->attack_anim_t < 0.0f) e->attack_anim_t = 0.0f;
        }
        if(e->seen_timer > 0.0f){
            e->seen_timer -= dt;
            if(e->seen_timer < 0.0f) e->seen_timer = 0.0f;
        }

        e->think_accum += dt;
        float think_tick = enemy_think_tick_dt(dist, active_zone);
        if(e->think_accum < think_tick){
            continue;
        }
        float think_dt = e->think_accum;
        e->think_accum = 0.0f;

        bool in_ring = (dist_xz <= ENEMY_AGGRO_RADIUS);
        bool heard = false;
        if(s->sound_active && s->sound_timer > 0.0f){
            float sd = v2_len(e->pos.x - s->sound_pos.x, e->pos.z - s->sound_pos.z);
            if(sd <= s->sound_radius) heard = true;
        }

        if(in_ring || heard){
            e->seen_timer = 3.5f;
            e->state = ENEMY_CHASE;
        }

        e->los_accum += think_dt;
        if(e->next_los_dt <= 0.0f) e->next_los_dt = active_zone ? 0.05f : (dist < 18.0f ? 0.14f : 0.28f);
        bool sees = e->cached_can_see;
        if(e->los_accum >= e->next_los_dt){
            e->los_accum = 0.0f;
            sees = can_see_player(w, e, player);
            e->cached_can_see = sees;
            e->next_los_dt = active_zone ? 0.05f : (dist < 18.0f ? 0.14f : 0.28f);
        }

        if(sees){
            e->seen_timer = 2.5f;
            e->state = ENEMY_CHASE;
        }else if(e->seen_timer <= 0.0f){
            e->state = ENEMY_IDLE;
        }

        const bool is_dog = (e->type == ENEMY_TYPE_DOG);
        const float shoot_stop_dist = e->desired_stop;
        const float shoot_range     = is_dog ? 1.35f : 12.0f;
        const float too_close       = is_dog ? 0.85f : 2.25f;

        Vec3 dir = v3(toP3.x, 0.0f, toP3.z);
        float dlen = v3_len(dir);
        if(dlen > 1e-6f) dir = v3_mul(dir, 1.0f/dlen);
        else dir = v3(0,0,1);

        Vec3 prev_pos = e->pos;

        if(e->state == ENEMY_CHASE){
            e->yaw = atan2f(dir.z, dir.x);
            if(dist > shoot_stop_dist && active_zone){
                const float speed = is_dog ? 4.2f : 3.0f;
                const float step = speed * think_dt;
                try_move_with_avoidance(w, e, dir, step);
            }

            if(dist <= shoot_range && dist <= shoot_stop_dist && e->attack_cooldown <= 0.0f && sees){
                if(out_damage) *out_damage += is_dog ? 8.0f : 5.0f;
                enemy_play_sfx(&s->sfx_attack, "DATA\\general sound\\enemy\\en1_attack.wav");
                e->attack_cooldown = is_dog ? 1.0f : 3.0f;
                e->attack_anim_t = is_dog ? 0.50f : 0.35f;
            }
        }else if(e->state == ENEMY_IDLE){
            if(e->seen_timer > 0.0f) e->yaw = atan2f(dir.z, dir.x);
        }

        if(dist < too_close && active_zone && !is_dog){
            Vec3 back = v3_norm(v3(-toP3.x, 0.0f, -toP3.z));
            e->pos.x += back.x * 0.12f;
            e->pos.z += back.z * 0.12f;
            e->pos = clamp_into_bounds(w, e->pos, e->radius + 0.05f);
            enemy_fall_and_settle(w, &e->pos, e->radius, e->height, think_dt);
        }

        float moved = v2_len(e->pos.x - prev_pos.x, e->pos.z - prev_pos.z);
        float target_move = (moved > 0.01f) ? 1.0f : 0.0f;
        const float k = 10.0f;
        e->move_amount += (target_move - e->move_amount) * (1.0f - expf(-k*think_dt));
        e->move_amount = clampf(e->move_amount, 0.0f, 1.0f);
    }


    // Enemy vs enemy clipping using BSP leaf buckets instead of full N^2.
    if(s->count > 1){
        const Vec3 ppos = player->pos;
        int cand[256];
        for(int i=0;i<s->count;i++){
            Enemy* a = &s->items[i];
            if(!a->active) continue;
            if(a->state == ENEMY_CORPSE || a->state == ENEMY_DYING) continue;
            if(v2_len(a->pos.x - ppos.x, a->pos.z - ppos.z) > 14.0f && a->seen_timer <= 0.0f && a->state == ENEMY_IDLE) continue;
            float qr = a->radius + 1.5f;
            int cand_count = enemy_sys_collect_leaf_candidates(s, w, a->pos.x - qr, a->pos.x + qr, a->pos.z - qr, a->pos.z + qr, cand, 256);
            for(int ci=0; ci<cand_count; ++ci){
                int j = cand[ci];
                if(j <= i) continue;
                Enemy* b = &s->items[j];
                if(!b->active) continue;
                if(b->state == ENEMY_CORPSE || b->state == ENEMY_DYING) continue;
                if(v2_len(b->pos.x - ppos.x, b->pos.z - ppos.z) > 14.0f && b->seen_timer <= 0.0f && b->state == ENEMY_IDLE) continue;
                float dx = a->pos.x - b->pos.x;
                float dz = a->pos.z - b->pos.z;
                float rr = (a->radius + b->radius);
                if(fabsf(dx) >= rr || fabsf(dz) >= rr) continue;
                float d2 = dx*dx + dz*dz;
                if(d2 < rr*rr && d2 > 1e-10f){
                    float d = sqrtf(d2);
                    float push = (rr - d);
                    float nx = dx / d;
                    float nz = dz / d;
                    a->pos.x += nx * (push * 0.5f);
                    a->pos.z += nz * (push * 0.5f);
                    b->pos.x -= nx * (push * 0.5f);
                    b->pos.z -= nz * (push * 0.5f);
                    a->pos = clamp_into_bounds(w, a->pos, a->radius + 0.05f);
                    b->pos = clamp_into_bounds(w, b->pos, b->radius + 0.05f);
                }else if(d2 <= 1e-10f){
                    a->pos.x += rr;
                }
            }
        }
    }

    for(int i=0;i<s->count;i++){
        Enemy* e = &s->items[i];
        if(!e->active) continue;
        e->bsp_leaf = world_bsp_leaf_at_point(w, e->pos.x, e->pos.z);
    }
    enemy_sys_rebuild_leaf_buckets(s, w);

    gore_update(s, w, dt);

}

static float pick_height_anim(const EnemyRenderAssets* a, const FbxAnimBaked* m){
    if(!a || !m) return 1.0f;
    if(m == &a->corpse && a->corpse_h > 1e-6f) return a->corpse_h;
    if(m == &a->die    && a->die_h    > 1e-6f) return a->die_h;
    if(m == &a->attack && a->attack_h > 1e-6f) return a->attack_h;
    if(m == &a->walk   && a->walk_h   > 1e-6f) return a->walk_h;
    if(m == &a->idle   && a->idle_h   > 1e-6f) return a->idle_h;
    return 1.0f;
}

static int anim_frame_at(const FbxAnimBaked* a, float t, bool loop){
    if(!a || a->frame_count <= 1 || a->fps <= 0 || a->duration <= 1e-6f) return 0;

    if(loop){

        t = fmodf(t, a->duration);
        if(t < 0.0f) t += a->duration;
    }else{
        if(t < 0.0f) t = 0.0f;
        if(t > a->duration) t = a->duration;
    }

    int idx = (int)floorf(t * (float)a->fps);
    if(idx < 0) idx = 0;
    if(idx >= a->frame_count) idx = a->frame_count - 1;
    return idx;
}

void enemy_sys_draw(const EnemySystem* s, const EnemyRenderAssets* assets,
                    Framebuffer* fb, const World* w, const Camera* cam, float fov_deg)
{
    if(!s || !assets || !fb || !w || !cam) return;

    Vec3 cam_fwd = cam_forward(cam->yaw, cam->pitch);
    const float enemy_draw_max = renderer_get_render_distance();

    for(int i=0;i<s->count;i++){
        const Enemy* e = &s->items[i];
        if(!e->active) continue;

        Vec3 to_enemy = v3_sub(e->pos, cam->pos);
        float dist2 = v3_dot(to_enemy, to_enemy);
        if(dist2 > enemy_draw_max * enemy_draw_max) continue;
        if(v3_dot(cam_fwd, to_enemy) <= -(e->radius + 0.5f)) continue;
        if(e->bsp_leaf >= 0 && !world_bsp_leaf_visible_from_camera(w, e->bsp_leaf, cam->pos, cam_fwd, enemy_draw_max, fov_deg)) continue;

        const EnemyRenderAssets* a = &assets[(int)((e->type >= 0 && e->type < ENEMY_TYPE_COUNT) ? e->type : ENEMY_TYPE_SOLDIER)];
        const float attack_total = (a->attack_d > 1e-4f) ? a->attack_d : 0.35f;
        const float damage_total = (a->damage_d > 1e-4f) ? a->damage_d : 0.20f;
        const float gettingup_total = (a->gettingup_d > 1e-4f) ? a->gettingup_d : 0.20f;
        const float die_total = (a->die_d > 1e-4f) ? a->die_d : 0.85f;

        bool loop = true;
        float local_t = e->anim_time;
        const FbxAnimBaked* anim = NULL;

        if(e->state == ENEMY_CORPSE){
            anim = (a->corpse.mesh.tri_count) ? &a->corpse : &a->idle;
            loop = false;
            local_t = 0.0f;
        }else if(e->state == ENEMY_DYING && a->die.mesh.tri_count){
            anim = &a->die;
            loop = false;
            local_t = die_total - e->dying_t;
        }else if(e->hurt_anim_t > 0.0f && a->damage.mesh.tri_count){
            anim = &a->damage;
            loop = false;
            local_t = damage_total - e->hurt_anim_t;
        }else if(e->gettingup_anim_t > 0.0f && a->gettingup.mesh.tri_count){
            anim = &a->gettingup;
            loop = false;
            local_t = gettingup_total - e->gettingup_anim_t;
        }else if(e->attack_anim_t > 0.0f && a->attack.mesh.tri_count){
            anim = &a->attack;
            loop = false;
            local_t = attack_total - e->attack_anim_t;
        }else if(e->state == ENEMY_CHASE && e->move_amount > 0.25f && a->walk.mesh.tri_count){
            anim = &a->walk;
            loop = true;
            local_t = e->anim_time;
        }else{
            anim = &a->idle;
            loop = true;
            local_t = e->anim_time;
        }

        if(!anim || anim->mesh.tri_count == 0 || !anim->frames) continue;

        // IMPORTANT: keep enemy scale stable across animations.
        // Some frames/objects can have slightly different bounds, which causes a
        // visible "zoom" when swapping animations (especially on damage).
        // Use idle height as the canonical reference for scaling.
        float base_h = (a->idle_h > 1e-6f) ? a->idle_h : 1.0f;
        float model_h = pick_height_anim(a, anim);
        if(model_h < 1e-6f) model_h = base_h;

        Vec3 pos = e->pos;

        float scale = e->height / base_h;

        const float visual_yaw = e->yaw + (float)KR_PI_F;

        int frame = anim_frame_at(anim, local_t, loop);
        {
            // Corpse meshes often have a different pivot/origin than standing animations.
            // If we apply an absolute "put bbox_min on the floor" offset, we can end up
            // double-compensating because enemies are already snapped to the floor via
            // their standing animation assumptions.
            //
            // So we align the corpse relative to the standing (idle) mesh: keep the
            // *lowest point* consistent between idle and corpse. This prevents floating
            // and also avoids sinking into the ground.
            if(e->state == ENEMY_CORPSE){
                const float idle_min_y   = a->idle.mesh.bbox_min.y;
                const float corpse_min_y = anim->mesh.bbox_min.y;
                pos.y += (idle_min_y - corpse_min_y) * scale;
            }

            float bob_amp = (0.01f * e->height) * (0.5f + 0.5f*e->move_amount);
            float bob_freq = 1.5f + 4.0f * e->move_amount;
            if(e->state != ENEMY_CORPSE){
                pos.y += sinf(e->anim_time * bob_freq) * bob_amp;
            }

            if(e->state == ENEMY_DYING){
                float t = clampf(e->dying_t / die_total, 0.0f, 1.0f);
                pos.y -= (1.0f - t) * (0.12f * e->height);
            }

            // Render with blood tint (kept at 0 by default, but can be used if you want).
            renderer_draw_animmesh_world_blood(fb, w, cam, fov_deg, anim, frame, pos, visual_yaw, scale, e->bloodiness);
        }
    }

    // Draw guts pieces spawned on death.
    if(s->guts_loaded){
        for(int i=0;i<ENEMY_MAX_GORES;i++){
            const GorePiece* g = &s->gores[i];
            if(!g->active) continue;
            renderer_draw_mesh_world_ypr(fb, w, cam, fov_deg,
                                         &s->guts_mesh,
                                         g->pos,
                                         g->yaw,
                                         g->pitch,
                                         g->roll,
                                         v3(0,0,0),
                                         g->scale);
        }
    }
    // Draw blood particles (fountain + stuck splats).
    if(s->blood_loaded){
        for(int i=0;i<ENEMY_MAX_BLOOD;i++){
            const BloodParticle* b = &s->blood[i];
            if(!b->active) continue;

            if(b->stuck){
                renderer_draw_decal_world_key_black(fb, w, cam, fov_deg, &s->blood_tex, b->pos, b->n, b->size);
            }else{
                renderer_draw_billboard_world_key_black(fb, w, cam, fov_deg, &s->blood_tex, b->pos, b->size);
            }
        }
    }

}


static bool enemy_apply_hit(EnemySystem* s, Enemy* e, Vec3 ro, Vec3 rd, float hit_t, float dmg){
    if(!s || !e) return false;
    Vec3 hit_pos = v3_add(ro, v3_mul(rd, hit_t));
    Vec3 hit_n = v3_norm(v3(-rd.x, -rd.y, -rd.z));
    spawn_blood_fountain(s, hit_pos, hit_n, 0.55f);
    e->bloodiness = 0.0f;
    if(e->state == ENEMY_DYING || e->state == ENEMY_CORPSE || e->hp <= 0.0f){
        spawn_blood_pool(s, hit_pos, 0.12f);
        return true;
    }
    e->hp -= dmg;
    if(e->hp > 0.0f){
        e->hurt_anim_t = 0.25f;
        enemy_play_sfx(&s->sfx_damage, "DATA\\general sound\\enemy\\en1_damage.wav");
        e->gettingup_anim_t = 0.0f;
        e->attack_anim_t = 0.0f;
        e->state = ENEMY_CHASE;
        e->seen_timer = 1.0f;
        return true;
    }
    e->hp = 0.0f;
    enemy_play_sfx(&s->sfx_die, "DATA\\general sound\\enemy\\en1_die.wav");
    e->state = ENEMY_DYING;
    e->dying_t = (e->type == ENEMY_TYPE_DOG) ? 0.375f : 0.625f;
    e->corpse_t = -1.0f;
    e->hurt_anim_t = 0.0f;
    e->gettingup_anim_t = 0.0f;
    e->attack_anim_t = 0.0f;
    spawn_blood_pool(s, e->pos, 0.22f);
    spawn_blood_fountain(s, e->pos, v3(0,1,0), 1.0f);
    return true;
}



bool enemy_sys_shoot_ray(EnemySystem* s, World* w, Vec3 ro, Vec3 rd, float tmin, float tmax, float dmg){
    if(!s || !w) return false;

    if(dmg < 0.0f) dmg = 0.0f;

    float best_t = 1e30f;
    int best_i = -1;

    const int shot_leaf = world_bsp_leaf_at_point(w, ro.x, ro.z);
    Vec3 ray_end = v3_add(ro, v3_mul(rd, tmax));
    int cand[512];
    int cand_count = enemy_sys_collect_leaf_candidates(s, w,
                                                       fminf(ro.x, ray_end.x) - 1.0f, fmaxf(ro.x, ray_end.x) + 1.0f,
                                                       fminf(ro.z, ray_end.z) - 1.0f, fmaxf(ro.z, ray_end.z) + 1.0f,
                                                       cand, 512);

    for(int ci=0; ci<cand_count; ++ci){
        int i = cand[ci];
        Enemy* e = &s->items[i];
        if(!e->active) continue;
        if(e->bsp_leaf >= 0){
            if(shot_leaf >= 0 && !world_bsp_leafs_near_each_other(w, shot_leaf, e->bsp_leaf, tmax + 1.5f)) continue;
            if(!world_bsp_leaf_ray_maybe_hit(w, e->bsp_leaf, ro, rd, tmin, tmax)) continue;
        }

        Vec3 c = v3(e->pos.x, e->pos.y + e->height*0.5f, e->pos.z);
        Vec3 ext = v3(e->radius, e->height*0.5f, e->radius);
        Vec3 bmin = v3(c.x - ext.x, c.y - ext.y, c.z - ext.z);
        Vec3 bmax = v3(c.x + ext.x, c.y + ext.y, c.z + ext.z);

        float ht;
        if(ray_aabb(ro, rd, bmin, bmax, tmin, tmax, &ht)){
            if(ht < best_t){
                best_t = ht;
                best_i = i;
            }
        }
    }

    if(best_i < 0) return false;

    Enemy* e = &s->items[best_i];

    Vec3 hit_pos = v3_add(ro, v3_mul(rd, best_t));
    Vec3 hit_n = v3_norm(v3(-rd.x, -rd.y, -rd.z));

    // Blood fountain at impact (subtle amount; overall gore reduced).
    spawn_blood_fountain(s, hit_pos, hit_n, 0.55f);

    // No full-red tint on the enemy when hit.
    e->bloodiness = 0.0f;
    // Apply damage. Shotgun = 1.0f, minigun = 1/3.
    // Corpse / dying targets can still be shot to bleed, but they don't take further damage.
    if(e->state == ENEMY_DYING || e->state == ENEMY_CORPSE || e->hp <= 0.0f){
        // Small extra splat on corpse hits.
        spawn_blood_pool(s, hit_pos, 0.12f);
        return true;
    }

    e->hp -= dmg;

    // If still alive, hit-stun + damage animation.
    if(e->hp > 0.0f){
        e->hurt_anim_t = 0.25f;
        enemy_play_sfx(&s->sfx_damage, "DATA\\general sound\\enemy\\en1_damage.wav");
        e->gettingup_anim_t = 0.0f;
        e->attack_anim_t = 0.0f;
        e->state = ENEMY_CHASE;
        e->seen_timer = 1.0f;
        return true;
    }

    // Death: play enemy1_dying1..5, then keep corpse forever.
    e->hp = 0.0f;
    enemy_play_sfx(&s->sfx_die, "DATA\\general sound\\enemy\\en1_die.wav");
    e->state = ENEMY_DYING;
    // 5 frames @ 8 fps = 0.625s (matches enemy_load.c).
    e->dying_t = (e->type == ENEMY_TYPE_DOG) ? 0.375f : 0.625f;
    e->corpse_t = -1.0f;
    e->hurt_anim_t = 0.0f;
    e->gettingup_anim_t = 0.0f;
    e->attack_anim_t = 0.0f;

    // Small pool + a mild burst on kill (overall gore reduced).
    spawn_blood_pool(s, e->pos, 0.22f);
    spawn_blood_fountain(s, e->pos, v3(0,1,0), 1.0f);

    return true;
}


void enemy_sys_shotgun_fire(EnemySystem* s, World* w, Vec3 ro, Vec3 fwd, Vec3 right, Vec3 up,
                            float spread, int pellets, float tmin, float tmax, float total_dmg,
                            const Texture* hole_tex){
    if(!s || !w) return;
    if(pellets < 1) pellets = 1;
    if(spread <= 0.0f) spread = 0.06f;
    if(total_dmg < 0.0f) total_dmg = 0.0f;

    const float dmg_per = total_dmg / (float)pellets;
    const fx16 ray_limit_fx = fx16_from_float(tmax + 0.5f);
    const int shot_leaf = world_bsp_leaf_at_point(w, ro.x, ro.z);

    for(int pi=0; pi<pellets; ++pi){
        float ox = (enemy_rng_f01()*2.0f - 1.0f) * spread;
        float oy = (enemy_rng_f01()*2.0f - 1.0f) * spread;
        Vec3 rd = v3_norm(v3_add(fwd, v3_add(v3_mul(right, ox), v3_mul(up, oy))));

        RayHit world_hit;
        bool hit_world = world_raycast(w, ro, rd, tmin, tmax, &world_hit);
        float best_t = hit_world ? world_hit.t : tmax;
        int best_i = -1;

        fx16 rox = fx16_from_float(ro.x);
        fx16 roz = fx16_from_float(ro.z);
        fx16 rdx = fx16_from_float(rd.x);
        fx16 rdz = fx16_from_float(rd.z);

        Vec3 ray_end = v3_add(ro, v3_mul(rd, best_t));
        int cand[512];
        int cand_count = enemy_sys_collect_leaf_candidates(s, w,
                                                           fminf(ro.x, ray_end.x) - 1.25f, fmaxf(ro.x, ray_end.x) + 1.25f,
                                                           fminf(ro.z, ray_end.z) - 1.25f, fmaxf(ro.z, ray_end.z) + 1.25f,
                                                           cand, 512);

        for(int ci=0; ci<cand_count; ++ci){
            int i = cand[ci];
            Enemy* e = &s->items[i];
            if(!e->active) continue;
            if(e->bsp_leaf >= 0){
                if(shot_leaf >= 0 && !world_bsp_leafs_near_each_other(w, shot_leaf, e->bsp_leaf, best_t + 1.5f)) continue;
                if(!world_bsp_leaf_ray_maybe_hit(w, e->bsp_leaf, ro, rd, tmin, best_t)) continue;
            }

            fx16 ex = fx16_from_float(e->pos.x);
            fx16 ez = fx16_from_float(e->pos.z);
            fx16 dx = ex - rox;
            fx16 dz = ez - roz;
            fx16 along = fx16_mul(dx, rdx) + fx16_mul(dz, rdz);
            if(along <= 0 || along > ray_limit_fx) continue;
            fx16 perp = fx16_abs(fx16_mul(dx, rdz) - fx16_mul(dz, rdx));
            fx16 max_perp = fx16_from_float(e->radius + 0.45f);
            if(perp > max_perp) continue;

            Vec3 c = v3(e->pos.x, e->pos.y + e->height*0.5f, e->pos.z);
            Vec3 ext = v3(e->radius, e->height*0.5f, e->radius);
            Vec3 bmin = v3(c.x - ext.x, c.y - ext.y, c.z - ext.z);
            Vec3 bmax = v3(c.x + ext.x, c.y + ext.y, c.z + ext.z);
            float ht;
            if(ray_aabb(ro, rd, bmin, bmax, tmin, best_t, &ht)){
                if(ht < best_t){
                    best_t = ht;
                    best_i = i;
                }
            }
        }

        if(best_i >= 0){
            enemy_apply_hit(s, &s->items[best_i], ro, rd, best_t, dmg_per);
        }else if(hit_world && hole_tex && hole_tex->pixels){
            float ssz = 0.11f + (enemy_rng_f01() - 0.5f) * 0.02f;
            world_add_decal(w, world_hit.pos, world_hit.n, ssz, hole_tex);
        }
    }
}



void enemy_sys_notify_gunshot(EnemySystem* s, Vec3 pos, float radius){
    if(!s) return;
    s->sound_active = true;
    s->sound_pos = pos;
    s->sound_radius = (radius > 0.0f) ? radius : ENEMY_GUNSHOT_RADIUS;
    s->sound_timer = ENEMY_GUNSHOT_ALERT_TIME;
}

bool enemy_sys_is_combat_active(const EnemySystem* s){
    if(!s) return false;
    for(int i=0;i<s->count;i++){
        const Enemy* e = &s->items[i];
        if(!e->active) continue;
        if(e->state == ENEMY_DYING || e->state == ENEMY_CORPSE) continue;
        if(e->state == ENEMY_CHASE || e->state == ENEMY_ATTACK) return true;
        if(e->seen_timer > 0.01f) return true;
    }
    return false;
}


bool enemy_sys_spawn_cheat(EnemySystem* s, const World* w, Vec3 pos, Vec3 forward, EnemyType type, float player_height){
    if(!s || !w) return false;
    const float height = player_height;
    const float radius = height * 0.25f;
    Enemy* e = enemy_sys_add(s);
    if(!e) return false;
    e->type = type;
    if(type == ENEMY_TYPE_DOG){
        e->height = height * 0.58f;
        e->radius = radius * 0.92f;
        e->desired_stop = 1.15f;
        e->hp = 1.5f;
    }else{
        e->height = height;
        e->radius = radius;
        e->desired_stop = 6.0f;
        e->hp = 2.0f;
    }
    Vec3 p = clamp_into_bounds(w, pos, e->radius + 0.10f);
    enemy_settle_capsule(w, &p, e->radius, e->height);
    e->pos = p;
    Vec3 f = forward;
    if(v2_len(f.x, f.z) < 1e-4f) f = v3(0,0,1);
    e->yaw = atan2f(f.z, f.x);
    e->state = ENEMY_CHASE;
    e->seen_timer = 1.0f;
    return true;
}

int enemy_sys_kill_all(EnemySystem* s){
    if(!s) return 0;
    int killed = 0;
    for(int i=0; i<s->count; ++i){
        Enemy* e = &s->items[i];
        if(!e->active) continue;
        if(e->state == ENEMY_DYING || e->state == ENEMY_CORPSE || e->hp <= 0.0f) continue;
        e->hp = 0.0f;
        e->state = ENEMY_DYING;
        e->dying_t = (e->type == ENEMY_TYPE_DOG) ? 0.375f : 0.625f;
        e->corpse_t = -1.0f;
        e->hurt_anim_t = 0.0f;
        e->gettingup_anim_t = 0.0f;
        e->attack_anim_t = 0.0f;
        spawn_blood_pool(s, e->pos, 0.22f);
        spawn_blood_fountain(s, e->pos, v3(0,1,0), 1.0f);
        killed++;
    }
    return killed;
}
