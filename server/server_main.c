#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <string.h>
#include "server_net.h"
#include "server_world.h"

int main(void){
    char room_pw[MP_ROOM_PW_LEN + 1];
    char obj_path[MAX_PATH];
    char exe_path[MAX_PATH];
    char* slash;
    ServerMapInfo map;
    ServerNet net;
    srand((unsigned int)time(NULL));
    _snprintf(room_pw, sizeof(room_pw), "%05u", (unsigned)(rand() % 90000u) + 10000u);
    room_pw[5] = 0;

    printf("Server started\n");
    printf("Room PW: %s\n", room_pw);
    if(!GetModuleFileNameA(NULL, exe_path, (DWORD)sizeof(exe_path))){
        strcpy(exe_path, ".");
    }
    slash = strrchr(exe_path, '\\');
    if(slash) *slash = 0;
    _snprintf(obj_path, sizeof(obj_path), "%s\\DATA\\maps\\multiplay\\pvp.obj", exe_path);
    if(!server_world_load_map(&map, obj_path)){
        printf("failed to load %s\n", obj_path);
        return 1;
    }
    if(!server_net_init(&net, room_pw)){
        printf("network init failed\n");
        return 1;
    }
    printf("TCP/UDP listening on port %d\n", MP_SERVER_TCP_PORT);
    for(;;){
        server_net_tick(&net, &map);
        Sleep(16);
    }
    server_net_shutdown(&net);
    return 0;
}
