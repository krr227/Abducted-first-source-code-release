#pragma once
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdbool.h>
#include "packet.h"

typedef struct ClientNetState {
    int connected;
    int connect_failed;
    int in_multiplayer;
    SOCKET tcp_sock;
    SOCKET udp_sock;
    struct sockaddr_in server_tcp_addr;
    struct sockaddr_in server_udp_addr;
    uint32_t client_id;
    int slot;
    char server_addr[MP_SERVER_ADDR_MAX + 1];
    char room_pw[MP_ROOM_PW_LEN + 1];
    char player_name[MP_MAX_NAME + 1];
    PacketWorldState world_state;
    uint32_t input_sequence;
} ClientNetState;

bool client_net_startup(void);
void client_net_shutdown_lib(void);
void client_net_init(ClientNetState* st);
void client_net_shutdown(ClientNetState* st);
bool client_net_load_server_addr(const char* exe_dir, char* out_addr, int out_addr_sz);
bool client_net_connect(ClientNetState* st, const char* server_addr, const char* room_pw, const char* player_name, float* out_spawn_xyz3);
void client_net_send_input(ClientNetState* st, float x, float y, float z, float yaw, float pitch, float move_x, float move_z, int is_moving, int wants_fire);
void client_net_send_shoot(ClientNetState* st, float x, float y, float z, float yaw, float pitch, int weapon);
void client_net_pump(ClientNetState* st);
