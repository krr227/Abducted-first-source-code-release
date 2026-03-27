#pragma once
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdbool.h>
#include "packet.h"
#include "server_world.h"

typedef struct ServerPlayer {
    int used;
    uint32_t client_id;
    int slot;
    SOCKET tcp_sock;
    struct sockaddr_in tcp_addr;
    struct sockaddr_in udp_addr;
    int udp_known;
    char name[MP_MAX_NAME + 1];
    float x, y, z;
    float yaw, pitch;
    int hp;
    int alive;
    int kills;
    PlayerAnimState anim_state;
    uint32_t anim_until_ms;
    uint32_t corpse_until_ms;
    uint32_t last_input_ms;
} ServerPlayer;

typedef struct ServerNet {
    SOCKET tcp_listen;
    SOCKET udp_sock;
    uint32_t next_client_id;
    char room_pw[MP_ROOM_PW_LEN + 1];
    ServerPlayer players[2];
    uint32_t tick;
} ServerNet;

bool server_net_init(ServerNet* sn, const char* room_pw);
void server_net_shutdown(ServerNet* sn);
void server_net_tick(ServerNet* sn, const ServerMapInfo* map);
