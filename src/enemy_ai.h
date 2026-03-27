/*
  enemy_ai.h
  Enemy AI update, drawing, hitscan damage, blood/gore effects.
*/

#pragma once
#include <stdbool.h>
#include "math3d.h"
#include "world.h"
#include "fps_controller.h"
#include "renderer.h"
#include "obj.h"
#include "bmp.h"
#include "enemy_load.h"
#include "platform_win32.h"

typedef enum {
    ENEMY_IDLE   = 0,
    ENEMY_CHASE  = 1,
    ENEMY_ATTACK = 2,
    ENEMY_DYING  = 3,
    ENEMY_CORPSE = 4,
} EnemyState;

typedef struct {
    bool active;

    Vec3 pos;
    float yaw;

    EnemyType type;

    float radius;
    float height;

    float hp;

    // Accumulates as the enemy takes damage (0..1). Used to tint the model "bloody".
    float bloodiness;

    EnemyState state;
    float seen_timer;
    float attack_cooldown;

    float attack_anim_t;
    float hurt_anim_t;
    float gettingup_anim_t;
    float dying_t;
    float corpse_t;

    // Death ragdoll (procedural). Uses mesh-level tilt; not per-bone physics.
    bool ragdoll_active;
    float ragdoll_t;
    float ragdoll_pitch_target;
    float ragdoll_roll_target;

    float desired_stop;

    float anim_time;
    float think_accum;
    float anim_accum;
    float los_accum;
    float next_los_dt;
    int   bsp_leaf;
    bool  cached_can_see;

    float move_amount;
} Enemy;


enum { ENEMY_MAX_GORES = 128 };

typedef struct {
    bool active;
    Vec3 pos;
    Vec3 vel;
    float yaw, pitch, roll;
    float yaw_v, pitch_v, roll_v;
    float scale;
    float life;
} GorePiece;

enum { ENEMY_MAX_BLOOD = 512 };

typedef struct {
    bool active;
    bool stuck;       // if true, rendered as a decal aligned to 'n'
    Vec3 pos;
    Vec3 vel;
    Vec3 n;           // surface normal when stuck
    float size;
    float life;
} BloodParticle;

typedef struct {
    Enemy* items;
    int count;
    int cap;

    // Combat alert: last loud sound (e.g., gunshot) propagated to nearby enemies.
    bool  sound_active;
    Vec3  sound_pos;
    float sound_radius;
    float sound_timer;

    // Gore / blood assets & runtime pieces
    Mesh guts_mesh;
    float guts_h;
    float guts_miny;
    bool guts_loaded;

    Texture blood_tex;
    bool blood_loaded;

    BloodParticle blood[ENEMY_MAX_BLOOD];

    GorePiece gores[ENEMY_MAX_GORES];

    AudioClip sfx_damage;
    AudioClip sfx_die;
    AudioClip sfx_attack;

    int* leaf_enemy_offsets;
    int* leaf_enemy_indices;
    int  leaf_enemy_index_count;
    int  leaf_enemy_leaf_cap;
    uint32_t* query_enemy_stamp;
    uint32_t  query_enemy_stamp_counter;
} EnemySystem;

void enemy_sys_init(EnemySystem* s);
void enemy_sys_free(EnemySystem* s);

// Optional: loads gore assets (guts.obj + blood.bmp) and enables gore effects.
bool enemy_sys_load_gore_assets(EnemySystem* s, const char* exe_dir);
bool enemy_sys_load_audio_assets(EnemySystem* s, const char* exe_dir);

void enemy_sys_spawn_from_world(EnemySystem* s, const World* w, float player_height);

void enemy_sys_update(EnemySystem* s, const World* w, FpsController* player, float dt, float* out_damage);

void enemy_sys_draw(const EnemySystem* s, const EnemyRenderAssets* assets,
                    Framebuffer* fb, const World* w, const Camera* cam, float fov_deg);

bool enemy_sys_shoot_ray(EnemySystem* s, World* w, Vec3 ro, Vec3 rd, float tmin, float tmax, float dmg);
void enemy_sys_shotgun_fire(EnemySystem* s, World* w, Vec3 ro, Vec3 fwd, Vec3 right, Vec3 up,
                            float spread, int pellets, float tmin, float tmax, float total_dmg,
                            const Texture* hole_tex);

// Notify enemies of a loud sound (e.g., the player fired a weapon).
void enemy_sys_notify_gunshot(EnemySystem* s, Vec3 pos, float radius);

// Returns true if any enemy is currently in an active combat state (chasing/attacking).
bool enemy_sys_is_combat_active(const EnemySystem* s);
bool enemy_sys_spawn_cheat(EnemySystem* s, const World* w, Vec3 pos, Vec3 forward, EnemyType type, float player_height);
int  enemy_sys_kill_all(EnemySystem* s);
