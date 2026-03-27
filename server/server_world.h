#pragma once
#include <stdbool.h>

typedef struct ServerSpawnPoint {
    float x, y, z;
    int valid;
} ServerSpawnPoint;

typedef struct ServerMapInfo {
    ServerSpawnPoint player1;
    ServerSpawnPoint player2;
    float min_x, min_y, min_z;
    float max_x, max_y, max_z;
    int bounds_valid;
} ServerMapInfo;

bool server_world_load_map(ServerMapInfo* out, const char* obj_path);
void server_world_clamp_position(const ServerMapInfo* map, float* x, float* y, float* z);
