#include "server_net.h"
#include "net_shared.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static void player_reset(ServerPlayer* p){ memset(p, 0, sizeof(*p)); p->tcp_sock = INVALID_SOCKET; }
static ServerPlayer* find_player(ServerNet* sn, uint32_t id){ for(int i=0;i<2;i++) if(sn->players[i].used && sn->players[i].client_id == id) return &sn->players[i]; return NULL; }
static int used_count(const ServerNet* sn){ int n=0; for(int i=0;i<2;i++) if(sn->players[i].used) ++n; return n; }

static void spawn_player(ServerPlayer* p, const ServerMapInfo* map){
    const ServerSpawnPoint* sp = (p->slot == 1) ? &map->player1 : &map->player2;
    p->x = sp->x; p->y = sp->y; p->z = sp->z;
    p->hp = 100; p->alive = 1; p->anim_state = PLAYER_ANIM_IDLE;
    p->corpse_until_ms = 0; p->anim_until_ms = 0;
    printf("[SPAWN] player %d at player%d_respawn\n", p->slot, p->slot);
}

static void send_udp(ServerNet* sn, const struct sockaddr_in* addr, const void* pkt, int sz){
    if(!addr || !pkt || sz <= 0) return;
    sendto(sn->udp_sock, (const char*)pkt, sz, 0, (const struct sockaddr*)addr, (int)sizeof(*addr));
}

static void broadcast_world(ServerNet* sn){
    PacketWorldState ws;
    memset(&ws, 0, sizeof(ws));
    pkt_fill_header(&ws.h, PKT_WORLD_STATE, (uint32_t)sizeof(ws));
    ws.server_tick = ++sn->tick;
    for(int i=0;i<2;i++){
        const ServerPlayer* p = &sn->players[i];
        NetPlayerState* d = &ws.players[i];
        if(!p->used) continue;
        d->id = p->client_id;
        d->slot = (uint8_t)p->slot;
        d->connected = 1;
        d->alive = (uint8_t)(p->alive ? 1 : 0);
        d->anim_state = (uint8_t)p->anim_state;
        d->pos_x = p->x; d->pos_y = p->y; d->pos_z = p->z;
        d->yaw = p->yaw; d->pitch = p->pitch;
        d->hp = p->hp; d->kills = p->kills;
        strncpy(d->name, p->name, MP_MAX_NAME);
    }
    for(int i=0;i<2;i++) if(sn->players[i].used && sn->players[i].udp_known) send_udp(sn, &sn->players[i].udp_addr, &ws, (int)sizeof(ws));
}

static void broadcast_damage(ServerNet* sn, uint32_t victim_id, uint32_t attacker_id, int victim_hp, int damage){
    PacketPlayerDamage pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt_fill_header(&pkt.h, PKT_PLAYER_DAMAGE, (uint32_t)sizeof(pkt));
    pkt.victim_id = victim_id; pkt.attacker_id = attacker_id; pkt.victim_hp = victim_hp; pkt.damage = damage;
    for(int i=0;i<2;i++) if(sn->players[i].used && sn->players[i].udp_known) send_udp(sn, &sn->players[i].udp_addr, &pkt, (int)sizeof(pkt));
}

static void broadcast_died(ServerNet* sn, const ServerPlayer* victim, const ServerPlayer* killer){
    PacketPlayerDied pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt_fill_header(&pkt.h, PKT_PLAYER_DIED, (uint32_t)sizeof(pkt));
    pkt.victim_id = victim ? victim->client_id : 0;
    pkt.killer_id = killer ? killer->client_id : 0;
    pkt.killer_kills = killer ? killer->kills : 0;
    pkt.victim_kills = victim ? victim->kills : 0;
    for(int i=0;i<2;i++) if(sn->players[i].used && sn->players[i].udp_known) send_udp(sn, &sn->players[i].udp_addr, &pkt, (int)sizeof(pkt));
}

static float clampf_local(float v, float lo, float hi){
    if(v < lo) return lo;
    if(v > hi) return hi;
    return v;
}

static float point_ray_distance_sq(float ox, float oy, float oz,
                                   float dx, float dy, float dz,
                                   float px, float py, float pz,
                                   float max_range,
                                   float* out_t){
    float vx = px - ox;
    float vy = py - oy;
    float vz = pz - oz;
    float t = vx*dx + vy*dy + vz*dz;
    float qx, qy, qz;
    if(t < 0.0f) t = 0.0f;
    if(t > max_range) t = max_range;
    qx = ox + dx * t;
    qy = oy + dy * t;
    qz = oz + dz * t;
    if(out_t) *out_t = t;
    vx = px - qx;
    vy = py - qy;
    vz = pz - qz;
    return vx*vx + vy*vy + vz*vz;
}

static int ray_hits_player(const ServerPlayer* shooter, const PacketPlayerShoot* pkt,
                           const ServerPlayer* target, float max_range, float radius, float height,
                           float* out_hit_t){
    float ox, oy, oz;
    float dx, dy, dz;
    float len;
    float torso_t = 0.0f, head_t = 0.0f, pelvis_t = 0.0f;
    float d2_torso, d2_head, d2_pelvis;
    float tx, ty, tz, dist2, inv_dist, aim_dot;
    const float max_origin_error = 2.5f;
    if(out_hit_t) *out_hit_t = 0.0f;
    if(!shooter || !pkt || !target) return 0;

    /*
       Use the shot packet's camera position for hit tests.
       The previous code used the last replicated server position only, which can lag behind
       the real muzzle/camera origin enough to make PvP hits fail consistently.
       We still validate the packet origin against the server-auth position so clients cannot
       freely shoot from arbitrary places.
    */
    ox = pkt->pos_x;
    oy = pkt->pos_y;
    oz = pkt->pos_z;
    tx = ox - shooter->x;
    ty = oy - (shooter->y + 1.55f);
    tz = oz - shooter->z;
    if(tx*tx + ty*ty + tz*tz > max_origin_error * max_origin_error) return 0;

    dx = cosf(pkt->pitch) * sinf(pkt->yaw);
    dy = sinf(pkt->pitch);
    dz = cosf(pkt->pitch) * cosf(pkt->yaw);
    len = sqrtf(dx*dx + dy*dy + dz*dz);
    if(len <= 0.0001f) return 0;
    dx /= len; dy /= len; dz /= len;

    tx = target->x - ox;
    ty = (target->y + height * 0.55f) - oy;
    tz = target->z - oz;
    dist2 = tx*tx + ty*ty + tz*tz;
    if(dist2 > max_range * max_range) return 0;

    if(dist2 > 0.0001f){
        inv_dist = 1.0f / sqrtf(dist2);
        aim_dot = (tx * inv_dist) * dx + (ty * inv_dist) * dy + (tz * inv_dist) * dz;
        if(aim_dot < 0.08f) return 0;
    }

    d2_torso = point_ray_distance_sq(ox, oy, oz, dx, dy, dz,
                                     target->x, target->y + height * 0.55f, target->z,
                                     max_range, &torso_t);
    d2_head = point_ray_distance_sq(ox, oy, oz, dx, dy, dz,
                                    target->x, target->y + height * 0.90f, target->z,
                                    max_range, &head_t);
    d2_pelvis = point_ray_distance_sq(ox, oy, oz, dx, dy, dz,
                                      target->x, target->y + height * 0.25f, target->z,
                                      max_range, &pelvis_t);

    if(d2_torso <= radius * radius){
        if(out_hit_t) *out_hit_t = torso_t;
        return 1;
    }
    if(d2_head <= (radius * 0.85f) * (radius * 0.85f)){
        if(out_hit_t) *out_hit_t = head_t;
        return 1;
    }
    if(d2_pelvis <= (radius * 0.95f) * (radius * 0.95f)){
        if(out_hit_t) *out_hit_t = pelvis_t;
        return 1;
    }
    return 0;
}

static ServerPlayer* find_hit_target(ServerNet* sn, const ServerPlayer* shooter, const PacketPlayerShoot* pkt,
                                     float max_range, float radius, float height){
    ServerPlayer* best = NULL;
    float best_t = max_range + 1.0f;
    for(int i = 0; i < 2; ++i){
        ServerPlayer* target = &sn->players[i];
        float hit_t = 0.0f;
        if(!target->used || target == shooter || !target->alive) continue;
        if(ray_hits_player(shooter, pkt, target, max_range, radius, height, &hit_t)){
            if(!best || hit_t < best_t){
                best = target;
                best_t = hit_t;
            }
        }
    }
    return best;
}

static void send_respawn(ServerNet* sn, const ServerPlayer* p){
    PacketPlayerRespawn pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt_fill_header(&pkt.h, PKT_PLAYER_RESPAWN, (uint32_t)sizeof(pkt));
    pkt.player_id = p->client_id;
    pkt.slot = (uint8_t)p->slot;
    pkt.pos_x = p->x; pkt.pos_y = p->y; pkt.pos_z = p->z;
    for(int i=0;i<2;i++) if(sn->players[i].used && sn->players[i].udp_known) send_udp(sn, &sn->players[i].udp_addr, &pkt, (int)sizeof(pkt));
}

static void handle_shoot(ServerNet* sn, ServerPlayer* shooter, const PacketPlayerShoot* pkt){
    ServerPlayer* target;
    int damage;
    float max_range;
    if(!sn || !shooter || !pkt || !shooter->alive) return;
    shooter->anim_state = PLAYER_ANIM_ATTACK;
    shooter->anim_until_ms = net_time_ms() + 220u;

    max_range = (pkt->weapon == NET_WEAPON_SHOTGUN) ? 80.0f : 95.0f;
    target = find_hit_target(sn, shooter, pkt, max_range, 0.95f, 1.80f);
    if(!target) return;

    damage = (pkt->weapon == NET_WEAPON_SHOTGUN) ? 40 : 18;
    target->hp -= damage;
    target->anim_state = PLAYER_ANIM_DAMAGE;
    target->anim_until_ms = net_time_ms() + 180u;
    broadcast_damage(sn, target->client_id, shooter->client_id, target->hp, damage);
    if(target->hp <= 0){
        target->hp = 0;
        target->alive = 0;
        target->anim_state = PLAYER_ANIM_DYING;
        target->anim_until_ms = net_time_ms() + 800u;
        target->corpse_until_ms = net_time_ms() + 5800u;
        shooter->kills++;
        printf("[KILL] player%d killed player%d\n", shooter->slot, target->slot);
        broadcast_died(sn, target, shooter);
    }
}

static void close_player(ServerPlayer* p){ if(p->tcp_sock != INVALID_SOCKET){ closesocket(p->tcp_sock); p->tcp_sock = INVALID_SOCKET; } player_reset(p); }

bool server_net_init(ServerNet* sn, const char* room_pw){
    struct sockaddr_in addr;
    int yes = 1;
    if(!sn) return false;
    memset(sn, 0, sizeof(*sn));
    sn->tcp_listen = INVALID_SOCKET;
    sn->udp_sock = INVALID_SOCKET;
    sn->next_client_id = 1000u;
    for(int i=0;i<2;i++) player_reset(&sn->players[i]);
    strncpy(sn->room_pw, room_pw ? room_pw : "00000", MP_ROOM_PW_LEN);
    if(!net_init_winsock()) return false;

    sn->tcp_listen = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sn->udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if(sn->tcp_listen == INVALID_SOCKET || sn->udp_sock == INVALID_SOCKET) return false;
    setsockopt(sn->tcp_listen, SOL_SOCKET, SO_REUSEADDR, (const char*)&yes, sizeof(yes));
    setsockopt(sn->udp_sock, SOL_SOCKET, SO_REUSEADDR, (const char*)&yes, sizeof(yes));
    net_set_nonblocking(sn->tcp_listen);
    net_set_nonblocking(sn->udp_sock);

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(MP_SERVER_TCP_PORT);
    if(bind(sn->tcp_listen, (struct sockaddr*)&addr, sizeof(addr)) != 0) return false;
    if(listen(sn->tcp_listen, 4) != 0) return false;

    addr.sin_port = htons(MP_SERVER_UDP_PORT);
    if(bind(sn->udp_sock, (struct sockaddr*)&addr, sizeof(addr)) != 0) return false;

    return true;
}

void server_net_shutdown(ServerNet* sn){
    if(!sn) return;
    for(int i=0;i<2;i++) close_player(&sn->players[i]);
    if(sn->tcp_listen != INVALID_SOCKET) closesocket(sn->tcp_listen);
    if(sn->udp_sock != INVALID_SOCKET) closesocket(sn->udp_sock);
    net_shutdown_winsock();
}

static void accept_join(ServerNet* sn, const ServerMapInfo* map){
    SOCKET s;
    struct sockaddr_in addr;
    int addrlen = (int)sizeof(addr);
    PacketJoin join;
    PacketJoinResult res;
    ServerPlayer* p = NULL;
    char addrbuf[128];
    s = accept(sn->tcp_listen, (struct sockaddr*)&addr, &addrlen);
    if(s == INVALID_SOCKET) return;
    if(!net_recv_all(s, &join, (int)sizeof(join)) || !pkt_header_valid(&join.h, PKT_JOIN, sizeof(join))){ closesocket(s); return; }

    memset(&res, 0, sizeof(res));
    pkt_fill_header(&res.h, PKT_JOIN_RESULT, (uint32_t)sizeof(res));
    if(strncmp(join.room_pw, sn->room_pw, MP_ROOM_PW_LEN) != 0){
        res.result = JOIN_ERR_BAD_PW;
        net_send_all(s, &res, (int)sizeof(res));
        closesocket(s);
        return;
    }
    if(used_count(sn) >= 2){
        res.result = JOIN_ERR_FULL;
        net_send_all(s, &res, (int)sizeof(res));
        closesocket(s);
        return;
    }
    for(int i=0;i<2;i++) if(!sn->players[i].used){ p = &sn->players[i]; break; }
    if(!p){ closesocket(s); return; }
    p->used = 1;
    p->client_id = sn->next_client_id++;
    p->slot = (sn->players[0].used && p != &sn->players[0]) ? 2 : 1;
    p->tcp_sock = s;
    p->tcp_addr = addr;
    p->udp_addr = addr;
    p->udp_addr.sin_port = htons(join.udp_port);
    p->udp_known = 0;
    strncpy(p->name, join.name, MP_MAX_NAME);
    spawn_player(p, map);

    res.result = JOIN_OK;
    res.client_id = p->client_id;
    res.slot = (uint8_t)p->slot;
    res.spawn_x = p->x; res.spawn_y = p->y; res.spawn_z = p->z;
    net_send_all(s, &res, (int)sizeof(res));
    net_set_nonblocking(s);
    net_addr_to_string(&addr, addrbuf, (int)sizeof(addrbuf));
    printf("[JOIN] %s connected from %s as slot %d\n", p->name, addrbuf, p->slot);
}

static void handle_udp(ServerNet* sn, const ServerMapInfo* map){
    char buf[1024];
    struct sockaddr_in from;
    int fromlen = (int)sizeof(from);
    int got;
    got = recvfrom(sn->udp_sock, buf, (int)sizeof(buf), 0, (struct sockaddr*)&from, &fromlen);
    while(got > 0){
        PacketHeader* h = (PacketHeader*)buf;
        if(pkt_header_valid(h, 0, sizeof(PacketHeader))){
            if(h->type == PKT_PLAYER_INPUT && got >= (int)sizeof(PacketPlayerInput)){
                const PacketPlayerInput* pkt = (const PacketPlayerInput*)buf;
                ServerPlayer* p = find_player(sn, pkt->client_id);
                if(p){
                    p->udp_addr = from;
                    p->udp_known = 1;
                    if(p->alive){
                        float nx = pkt->pos_x, ny = pkt->pos_y, nz = pkt->pos_z;
                        float dx = nx - p->x, dy = ny - p->y, dz = nz - p->z;
                        float move2 = dx*dx + dy*dy + dz*dz;
                        if(move2 < (3.5f * 3.5f)){
                            float max_step_y = 1.20f;
                            if(dy > max_step_y) ny = p->y + max_step_y;
                            if(dy < -2.50f) ny = p->y - 2.50f;
                            server_world_clamp_position(map, &nx, &ny, &nz);
                            p->x = nx;
                            p->y = ny;
                            p->z = nz;
                            p->yaw = pkt->yaw;
                            p->pitch = pkt->pitch;
                            if(p->anim_state != PLAYER_ANIM_ATTACK && p->anim_state != PLAYER_ANIM_DAMAGE){
                                p->anim_state = pkt->is_moving ? PLAYER_ANIM_WALK : PLAYER_ANIM_IDLE;
                            }
                        }
                        p->last_input_ms = net_time_ms();
                    }
                }
            }else if(h->type == PKT_PLAYER_SHOOT && got >= (int)sizeof(PacketPlayerShoot)){
                const PacketPlayerShoot* pkt = (const PacketPlayerShoot*)buf;
                ServerPlayer* p = find_player(sn, pkt->client_id);
                if(p){
                    p->udp_addr = from;
                    p->udp_known = 1;
                    p->yaw = pkt->yaw; p->pitch = pkt->pitch;
                    handle_shoot(sn, p, pkt);
                }
            }else if(h->type == PKT_DISCONNECT && got >= (int)sizeof(PacketDisconnect)){
                const PacketDisconnect* pkt = (const PacketDisconnect*)buf;
                ServerPlayer* p = find_player(sn, pkt->client_id);
                if(p){
                    printf("[LEAVE] %s disconnected\n", p->name);
                    close_player(p);
                }
            }
        }
        fromlen = (int)sizeof(from);
        got = recvfrom(sn->udp_sock, buf, (int)sizeof(buf), 0, (struct sockaddr*)&from, &fromlen);
    }
}

static void handle_tcp_disconnects(ServerNet* sn){
    char tmp[1];
    for(int i=0;i<2;i++){
        ServerPlayer* p = &sn->players[i];
        if(!p->used || p->tcp_sock == INVALID_SOCKET) continue;
        int r = recv(p->tcp_sock, tmp, 1, MSG_PEEK);
        if(r == 0){
            printf("[LEAVE] %s disconnected\n", p->name);
            close_player(p);
        }
    }
}

void server_net_tick(ServerNet* sn, const ServerMapInfo* map){
    uint32_t now = net_time_ms();
    accept_join(sn, map);
    handle_udp(sn, map);
    handle_tcp_disconnects(sn);
    for(int i=0;i<2;i++){
        ServerPlayer* p = &sn->players[i];
        if(!p->used) continue;
        if(!p->alive && p->anim_state == PLAYER_ANIM_DYING && now >= p->anim_until_ms){
            p->anim_state = PLAYER_ANIM_CORPSE;
        }
        if(p->alive && p->anim_until_ms && now >= p->anim_until_ms){
            p->anim_until_ms = 0;
            p->anim_state = PLAYER_ANIM_IDLE;
        }
        if(!p->alive && p->corpse_until_ms && now >= p->corpse_until_ms){
            spawn_player(p, map);
            send_respawn(sn, p);
            printf("[RESPAWN] player%d respawned\n", p->slot);
        }
    }
    broadcast_world(sn);
}
