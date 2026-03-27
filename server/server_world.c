#include "server_world.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>

static void trim(char* s){
    size_t n;
    if(!s) return;
    while(*s && (unsigned char)*s <= ' ') memmove(s, s + 1, strlen(s));
    n = strlen(s);
    while(n > 0 && (unsigned char)s[n - 1] <= ' '){ s[n - 1] = 0; --n; }
}

static int strieq(const char* a, const char* b){
    while(*a && *b){
        if(tolower((unsigned char)*a) != tolower((unsigned char)*b)) return 0;
        ++a; ++b;
    }
    return *a == 0 && *b == 0;
}

static int is_player1_spawn_name(const char* name){
    if(!name) return 0;
    return strieq(name, "player1_respawn") || strieq(name, "player1_spawn");
}

static int is_player2_spawn_name(const char* name){
    if(!name) return 0;
    return strieq(name, "player2_respawn") || strieq(name, "player2_spawn");
}

static void bounds_add(ServerMapInfo* m, float x, float y, float z){
    if(!m->bounds_valid){
        m->min_x = m->max_x = x;
        m->min_y = m->max_y = y;
        m->min_z = m->max_z = z;
        m->bounds_valid = 1;
        return;
    }
    if(x < m->min_x) m->min_x = x;
    if(y < m->min_y) m->min_y = y;
    if(z < m->min_z) m->min_z = z;
    if(x > m->max_x) m->max_x = x;
    if(y > m->max_y) m->max_y = y;
    if(z > m->max_z) m->max_z = z;
}

bool server_world_load_map(ServerMapInfo* out, const char* obj_path){
    FILE* f;
    char line[1024];
    float vx[65536];
    float vy[65536];
    float vz[65536];
    int vcount = 0;
    char current_group[128] = {0};
    int mark_active = 0;
    float mark_min_x = 0, mark_min_y = 0, mark_min_z = 0;
    float mark_max_x = 0, mark_max_y = 0, mark_max_z = 0;
    int mark_valid = 0;

    if(!out || !obj_path) return false;
    memset(out, 0, sizeof(*out));
    f = fopen(obj_path, "rb");
    if(!f) return false;

    while(fgets(line, (int)sizeof(line), f)){
        trim(line);
        if(line[0] == 0 || line[0] == '#') continue;
        if(strncmp(line, "v ", 2) == 0){
            float x, y, z;
            if(sscanf(line + 2, "%f %f %f", &x, &y, &z) == 3 && vcount < (int)(sizeof(vx) / sizeof(vx[0]))){
                vx[vcount] = x; vy[vcount] = y; vz[vcount] = z;
                bounds_add(out, x, y, z);
                ++vcount;
            }
        }else if((strncmp(line, "g ", 2) == 0) || (strncmp(line, "o ", 2) == 0)){
            if(mark_active && mark_valid){
                float cx = (mark_min_x + mark_max_x) * 0.5f;
                float cy = (mark_min_y + mark_max_y) * 0.5f;
                float cz = (mark_min_z + mark_max_z) * 0.5f;
                if(is_player1_spawn_name(current_group)){
                    out->player1.x = cx; out->player1.y = cy; out->player1.z = cz; out->player1.valid = 1;
                }else if(is_player2_spawn_name(current_group)){
                    out->player2.x = cx; out->player2.y = cy; out->player2.z = cz; out->player2.valid = 1;
                }
            }
            memset(current_group, 0, sizeof(current_group));
            strncpy(current_group, line + 2, sizeof(current_group) - 1);
            trim(current_group);
            mark_active = is_player1_spawn_name(current_group) || is_player2_spawn_name(current_group);
            mark_valid = 0;
        }else if(mark_active && strncmp(line, "f ", 2) == 0){
            int vi[4] = {0};
            int got = sscanf(line + 2, "%d/%*d %d/%*d %d/%*d %d/%*d", &vi[0], &vi[1], &vi[2], &vi[3]);
            if(got < 3) got = sscanf(line + 2, "%d %d %d %d", &vi[0], &vi[1], &vi[2], &vi[3]);
            for(int i=0;i<got && i<4;i++){
                int idx = vi[i] - 1;
                if(idx >= 0 && idx < vcount){
                    float x = vx[idx], y = vy[idx], z = vz[idx];
                    if(!mark_valid){
                        mark_min_x = mark_max_x = x;
                        mark_min_y = mark_max_y = y;
                        mark_min_z = mark_max_z = z;
                        mark_valid = 1;
                    }else{
                        if(x < mark_min_x) mark_min_x = x;
                        if(x > mark_max_x) mark_max_x = x;
                        if(y < mark_min_y) mark_min_y = y;
                        if(y > mark_max_y) mark_max_y = y;
                        if(z < mark_min_z) mark_min_z = z;
                        if(z > mark_max_z) mark_max_z = z;
                    }
                }
            }
        }
    }
    if(mark_active && mark_valid){
        float cx = (mark_min_x + mark_max_x) * 0.5f;
        float cy = (mark_min_y + mark_max_y) * 0.5f;
        float cz = (mark_min_z + mark_max_z) * 0.5f;
        if(is_player1_spawn_name(current_group)){
            out->player1.x = cx; out->player1.y = cy; out->player1.z = cz; out->player1.valid = 1;
        }else if(is_player2_spawn_name(current_group)){
            out->player2.x = cx; out->player2.y = cy; out->player2.z = cz; out->player2.valid = 1;
        }
    }
    fclose(f);

    if(!out->player1.valid){ out->player1.x = 0.0f; out->player1.y = 0.0f; out->player1.z = 0.0f; out->player1.valid = 1; }
    if(!out->player2.valid){ out->player2.x = 2.0f; out->player2.y = 0.0f; out->player2.z = 0.0f; out->player2.valid = 1; }
    return true;
}

void server_world_clamp_position(const ServerMapInfo* map, float* x, float* y, float* z){
    if(!map || !map->bounds_valid || !x || !y || !z) return;
    if(*x < map->min_x - 1.0f) *x = map->min_x - 1.0f;
    if(*x > map->max_x + 1.0f) *x = map->max_x + 1.0f;
    if(*y < map->min_y - 1.0f) *y = map->min_y - 1.0f;
    if(*y > map->max_y + 3.0f) *y = map->max_y + 3.0f;
    if(*z < map->min_z - 1.0f) *z = map->min_z - 1.0f;
    if(*z > map->max_z + 1.0f) *z = map->max_z + 1.0f;
}
