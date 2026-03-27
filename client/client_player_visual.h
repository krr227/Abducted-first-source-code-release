#pragma once
#include <stdbool.h>
#include "packet.h"
#include "../src/obj.h"
#include "../src/renderer.h"

typedef struct ClientPlayerVisualSet {
    Mesh idle[8];
    int idle_count;
    Mesh walk[8];
    int walk_count;
    Mesh attack[8];
    int attack_count;
    Mesh damage[8];
    int damage_count;
    Mesh dying[8];
    int dying_count;
    Mesh corpse;
    int corpse_ok;
    float scale;
} ClientPlayerVisualSet;

typedef struct ClientRemotePlayer {
    int active;
    uint32_t id;
    char name[MP_MAX_NAME + 1];
    Vec3 pos;
    Vec3 render_pos;
    float yaw;
    float render_yaw;
    int hp;
    int kills;
    int alive;
    PlayerAnimState anim;
    float anim_time;
} ClientRemotePlayer;

bool client_player_visuals_load(ClientPlayerVisualSet* out, const char* exe_dir);
void client_player_visuals_free(ClientPlayerVisualSet* set);
void client_remote_player_update(ClientRemotePlayer* rp, float dt, const NetPlayerState* st);
void client_remote_player_render(const ClientRemotePlayer* rp, const ClientPlayerVisualSet* set, Framebuffer* fb, const World* world, const Camera* cam, float fov_deg);
