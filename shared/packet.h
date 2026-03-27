#pragma once
#include <stdint.h>

#define MP_PROTO_VERSION 1u
#define MP_MAX_NAME      31
#define MP_ROOM_PW_LEN   5
#define MP_SERVER_TCP_PORT 27015
#define MP_SERVER_UDP_PORT 27015
#define MP_SERVER_ADDR_MAX 127
#define MP_MAGIC 0x4B525256u /* 'KRRV' */

typedef enum PacketType {
    PKT_NONE = 0,
    PKT_JOIN = 1,
    PKT_JOIN_RESULT = 2,
    PKT_PLAYER_INPUT = 3,
    PKT_WORLD_STATE = 4,
    PKT_PLAYER_SHOOT = 5,
    PKT_PLAYER_DAMAGE = 6,
    PKT_PLAYER_DIED = 7,
    PKT_PLAYER_RESPAWN = 8,
    PKT_DISCONNECT = 9
} PacketType;

typedef enum PlayerAnimState {
    PLAYER_ANIM_IDLE = 0,
    PLAYER_ANIM_WALK = 1,
    PLAYER_ANIM_ATTACK = 2,
    PLAYER_ANIM_DAMAGE = 3,
    PLAYER_ANIM_DYING = 4,
    PLAYER_ANIM_CORPSE = 5
} PlayerAnimState;

typedef enum JoinResultCode {
    JOIN_OK = 0,
    JOIN_ERR_BAD_PW = 1,
    JOIN_ERR_FULL = 2,
    JOIN_ERR_SERVER = 3
} JoinResultCode;

typedef enum WeaponNetType {
    NET_WEAPON_SHOTGUN = 0,
    NET_WEAPON_PLASMAGUN = 1
} WeaponNetType;

#pragma pack(push, 1)
typedef struct PacketHeader {
    uint32_t magic;
    uint16_t version;
    uint16_t type;
    uint32_t size;
} PacketHeader;

typedef struct PacketJoin {
    PacketHeader h;
    char name[MP_MAX_NAME + 1];
    char room_pw[MP_ROOM_PW_LEN + 1];
    uint16_t udp_port;
    uint16_t reserved;
} PacketJoin;

typedef struct PacketJoinResult {
    PacketHeader h;
    uint32_t client_id;
    uint8_t slot;
    uint8_t result;
    uint16_t reserved;
    float spawn_x;
    float spawn_y;
    float spawn_z;
} PacketJoinResult;

typedef struct PacketPlayerInput {
    PacketHeader h;
    uint32_t client_id;
    uint32_t sequence;
    float pos_x, pos_y, pos_z;
    float yaw, pitch;
    float move_x, move_z;
    uint8_t wants_fire;
    uint8_t is_moving;
    uint8_t reserved8[2];
} PacketPlayerInput;

typedef struct PacketPlayerShoot {
    PacketHeader h;
    uint32_t client_id;
    uint32_t sequence;
    float pos_x, pos_y, pos_z;
    float yaw, pitch;
    uint8_t weapon;
    uint8_t reserved8[3];
} PacketPlayerShoot;

typedef struct NetPlayerState {
    uint32_t id;
    uint8_t slot;
    uint8_t connected;
    uint8_t alive;
    uint8_t anim_state;
    float pos_x, pos_y, pos_z;
    float yaw, pitch;
    int32_t hp;
    int32_t kills;
    char name[MP_MAX_NAME + 1];
} NetPlayerState;

typedef struct PacketWorldState {
    PacketHeader h;
    uint32_t server_tick;
    NetPlayerState players[2];
} PacketWorldState;

typedef struct PacketPlayerDamage {
    PacketHeader h;
    uint32_t victim_id;
    uint32_t attacker_id;
    int32_t victim_hp;
    int32_t damage;
} PacketPlayerDamage;

typedef struct PacketPlayerDied {
    PacketHeader h;
    uint32_t victim_id;
    uint32_t killer_id;
    int32_t killer_kills;
    int32_t victim_kills;
} PacketPlayerDied;

typedef struct PacketPlayerRespawn {
    PacketHeader h;
    uint32_t player_id;
    uint8_t slot;
    uint8_t reserved8[3];
    float pos_x, pos_y, pos_z;
} PacketPlayerRespawn;

typedef struct PacketDisconnect {
    PacketHeader h;
    uint32_t client_id;
} PacketDisconnect;
#pragma pack(pop)

static inline void pkt_fill_header(PacketHeader* h, uint16_t type, uint32_t size){
    if(!h) return;
    h->magic = MP_MAGIC;
    h->version = MP_PROTO_VERSION;
    h->type = type;
    h->size = size;
}

static inline int pkt_header_valid(const PacketHeader* h, uint16_t expected_type, uint32_t min_size){
    if(!h) return 0;
    if(h->magic != MP_MAGIC) return 0;
    if(h->version != MP_PROTO_VERSION) return 0;
    if(expected_type && h->type != expected_type) return 0;
    if(h->size < min_size) return 0;
    return 1;
}
