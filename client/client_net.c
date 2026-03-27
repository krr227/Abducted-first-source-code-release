#include "client_net.h"
#include "net_shared.h"
#include <stdio.h>
#include <string.h>

bool client_net_startup(void){ return net_init_winsock(); }
void client_net_shutdown_lib(void){ net_shutdown_winsock(); }

void client_net_init(ClientNetState* st){ if(st){ memset(st, 0, sizeof(*st)); st->tcp_sock = INVALID_SOCKET; st->udp_sock = INVALID_SOCKET; } }

void client_net_shutdown(ClientNetState* st){
    PacketDisconnect d;
    if(!st) return;
    if(st->connected && st->udp_sock != INVALID_SOCKET){
        memset(&d, 0, sizeof(d)); pkt_fill_header(&d.h, PKT_DISCONNECT, (uint32_t)sizeof(d)); d.client_id = st->client_id;
        sendto(st->udp_sock, (const char*)&d, (int)sizeof(d), 0, (const struct sockaddr*)&st->server_udp_addr, (int)sizeof(st->server_udp_addr));
    }
    if(st->tcp_sock != INVALID_SOCKET) closesocket(st->tcp_sock);
    if(st->udp_sock != INVALID_SOCKET) closesocket(st->udp_sock);
    memset(st, 0, sizeof(*st));
    st->tcp_sock = INVALID_SOCKET;
    st->udp_sock = INVALID_SOCKET;
}

bool client_net_load_server_addr(const char* exe_dir, char* out_addr, int out_addr_sz){
    char path[1024];
    FILE* f;
    if(!out_addr || out_addr_sz <= 0) return false;
    _snprintf(path, sizeof(path), "%s\\saves\\server_addr.txt", exe_dir ? exe_dir : ".");
    path[sizeof(path)-1] = 0;
    f = fopen(path, "rb");
    if(!f){ strncpy(out_addr, "127.0.0.1", out_addr_sz - 1); out_addr[out_addr_sz - 1] = 0; return true; }
    out_addr[fread(out_addr, 1, out_addr_sz - 1, f)] = 0;
    fclose(f);
    for(int i=0; out_addr[i]; ++i){ if(out_addr[i] == '\r' || out_addr[i] == '\n') { out_addr[i] = 0; break; } }
    return out_addr[0] != 0;
}

bool client_net_connect(ClientNetState* st, const char* server_addr, const char* room_pw, const char* player_name, float* out_spawn_xyz3){
    PacketJoin j;
    PacketJoinResult r;
    struct sockaddr_in local_addr;
    int addrlen = (int)sizeof(local_addr);
    if(!st || !server_addr || !room_pw || !player_name) return false;
    client_net_shutdown(st);
    st->tcp_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    st->udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if(st->tcp_sock == INVALID_SOCKET || st->udp_sock == INVALID_SOCKET) return false;
    memset(&st->server_tcp_addr, 0, sizeof(st->server_tcp_addr));
    st->server_tcp_addr.sin_family = AF_INET;
    st->server_tcp_addr.sin_port = htons(MP_SERVER_TCP_PORT);
    if(inet_pton(AF_INET, server_addr, &st->server_tcp_addr.sin_addr) != 1) return false;
    if(connect(st->tcp_sock, (const struct sockaddr*)&st->server_tcp_addr, (int)sizeof(st->server_tcp_addr)) != 0) return false;

    memset(&local_addr, 0, sizeof(local_addr));
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    local_addr.sin_port = 0;
    bind(st->udp_sock, (const struct sockaddr*)&local_addr, (int)sizeof(local_addr));
    getsockname(st->udp_sock, (struct sockaddr*)&local_addr, &addrlen);

    memset(&j, 0, sizeof(j));
    pkt_fill_header(&j.h, PKT_JOIN, (uint32_t)sizeof(j));
    strncpy(j.name, player_name, MP_MAX_NAME);
    strncpy(j.room_pw, room_pw, MP_ROOM_PW_LEN);
    j.udp_port = ntohs(local_addr.sin_port);
    if(!net_send_all(st->tcp_sock, &j, (int)sizeof(j))) return false;
    if(!net_recv_all(st->tcp_sock, &r, (int)sizeof(r)) || !pkt_header_valid(&r.h, PKT_JOIN_RESULT, sizeof(r))) return false;
    if(r.result != JOIN_OK) return false;
    st->client_id = r.client_id;
    st->slot = (int)r.slot;
    st->server_udp_addr = st->server_tcp_addr;
    st->server_udp_addr.sin_port = htons(MP_SERVER_UDP_PORT);
    st->connected = 1;
    st->in_multiplayer = 1;
    strncpy(st->server_addr, server_addr, MP_SERVER_ADDR_MAX);
    strncpy(st->room_pw, room_pw, MP_ROOM_PW_LEN);
    strncpy(st->player_name, player_name, MP_MAX_NAME);
    net_set_nonblocking(st->udp_sock);
    if(out_spawn_xyz3){ out_spawn_xyz3[0] = r.spawn_x; out_spawn_xyz3[1] = r.spawn_y; out_spawn_xyz3[2] = r.spawn_z; }
    return true;
}

void client_net_send_input(ClientNetState* st, float x, float y, float z, float yaw, float pitch, float move_x, float move_z, int is_moving, int wants_fire){
    PacketPlayerInput p;
    if(!st || !st->connected) return;
    memset(&p, 0, sizeof(p));
    pkt_fill_header(&p.h, PKT_PLAYER_INPUT, (uint32_t)sizeof(p));
    p.client_id = st->client_id;
    p.sequence = ++st->input_sequence;
    p.pos_x = x; p.pos_y = y; p.pos_z = z; p.yaw = yaw; p.pitch = pitch;
    p.move_x = move_x; p.move_z = move_z;
    p.is_moving = (uint8_t)(is_moving ? 1 : 0);
    p.wants_fire = (uint8_t)(wants_fire ? 1 : 0);
    sendto(st->udp_sock, (const char*)&p, (int)sizeof(p), 0, (const struct sockaddr*)&st->server_udp_addr, (int)sizeof(st->server_udp_addr));
}

void client_net_send_shoot(ClientNetState* st, float x, float y, float z, float yaw, float pitch, int weapon){
    PacketPlayerShoot p;
    if(!st || !st->connected) return;
    memset(&p, 0, sizeof(p));
    pkt_fill_header(&p.h, PKT_PLAYER_SHOOT, (uint32_t)sizeof(p));
    p.client_id = st->client_id;
    p.sequence = ++st->input_sequence;
    p.pos_x = x; p.pos_y = y; p.pos_z = z; p.yaw = yaw; p.pitch = pitch;
    p.weapon = (uint8_t)weapon;
    sendto(st->udp_sock, (const char*)&p, (int)sizeof(p), 0, (const struct sockaddr*)&st->server_udp_addr, (int)sizeof(st->server_udp_addr));
}

void client_net_pump(ClientNetState* st){
    char buf[1024];
    int got;
    if(!st || !st->connected) return;
    got = recv(st->udp_sock, buf, (int)sizeof(buf), 0);
    while(got > 0){
        PacketHeader* h = (PacketHeader*)buf;
        if(pkt_header_valid(h, 0, sizeof(PacketHeader))){
            if(h->type == PKT_WORLD_STATE && got >= (int)sizeof(PacketWorldState)) memcpy(&st->world_state, buf, sizeof(PacketWorldState));
        }
        got = recv(st->udp_sock, buf, (int)sizeof(buf), 0);
    }
}
