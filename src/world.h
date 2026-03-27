/*
  world.h
  World data structures and API used by the renderer and gameplay.
*/

#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "math3d.h"
#include "bmp.h"

// Forward declaration: Mesh is defined in obj.h (which includes world.h), so we
// need this to store Mesh pointers inside world entities without circular types.
typedef struct Mesh Mesh;

typedef struct {
    Vec3 p0,p1,p2;
    Vec2 uv0,uv1,uv2;
    const Texture* tex;
    bool wrap;
    bool ztest;
    bool key_black;
    bool collidable;
} Tri3D;

typedef struct {

    Vec2 a;
    Vec2 b;
    float y0;
    float y1;
    float skin;
} WallSeg;

typedef struct {
    Vec3 bounds_min;
    Vec3 bounds_max;
    uint32_t start;
    uint32_t count;
    uint32_t wall_start;
    uint32_t wall_count;
    uint32_t door_start;
    uint32_t door_count;
    int32_t front;
    int32_t back;
    uint8_t axis;
    float split;
    uint8_t is_leaf;
} WorldBspNode;

typedef struct {
    Tri3D t0, t1;
} Decal;

enum { WORLD_MAX_DECALS = 256 };

typedef struct {
    char name[64];
    Vec3 pos;
    Vec3 scale;
    Vec3 forward;
} WorldMarker;

// Sliding door entity spawned from FBX nodes whose names contain "door".
// The FBX node's translation becomes closed_pos, and the node's Y-rotation is
// stored as yaw (radians). The generated mesh has the node's non-uniform scale
// baked into vertices so the door matches the map size exactly.
typedef struct {
    char name[64];
    Mesh* mesh;

    Vec3 closed_pos;
    Vec3 open_pos;
    Vec3 pos;

    float yaw;

    // Local (door-space) AABB for collision, in the same space as mesh vertices.
    Vec3 bbox_min;
    Vec3 bbox_max;

    // Local axis (X or Z) to slide along, and distance to slide.
    Vec3 slide_local_dir;
    float slide_dist;

    // 0..1 openness (0=closed, 1=open)
    float t;
    // +1 opening, -1 closing, 0 idle
    int dir;

    // Seconds remaining before auto-closing when fully open.
    float auto_close_timer;

    // Switch-gated doors stay locked until a nearby switch is pressed.
    int locked;
} Door;

typedef struct {
    Tri3D* tris;
    size_t tri_count;
    size_t tri_cap;

    WallSeg* walls;
    size_t wall_count;
    size_t wall_cap;

    WorldMarker* markers;
    size_t marker_count;
    size_t marker_cap;

    Door* doors;
    size_t door_count;
    size_t door_cap;

    bool bounds_valid;
    Vec3 bounds_min;
    Vec3 bounds_max;

    Decal decals[WORLD_MAX_DECALS];
    size_t decal_count;
    size_t decal_head;

    Decal preview;
    bool preview_active;

    bool has_spawn;
    Vec3 spawn_pos;
    bool has_mp_spawn1;
    Vec3 mp_spawn1_pos;
    bool has_mp_spawn2;
    Vec3 mp_spawn2_pos;

    struct Light* lights;
    size_t light_count;
    float ambient;

    const Texture* tex_wall;
    const Texture* tex_wall2;
    const Texture* tex_floor;
    const Texture* tex_floor2;
    const Texture* tex_ceil;
    const Texture* tex_ceil2;
    const Texture* tex_stair;
    const Texture* tex_door;
    const Texture* tex_destination;
    Texture room_textures[1000];
    uint8_t room_tex_loaded[1000];

    // Spatial hash grid for world triangles (XZ only). Dramatically reduces
    // per-frame triangle scanning for collision and raycasts.
    float grid_cell_size;
    int   grid_w;
    int   grid_h;
    Vec3  grid_origin; // (minx, _, minz)

    // Compressed sparse row (CSR) layout:
    //  - cell_offsets has (grid_w*grid_h + 1) entries
    //  - cell_tris stores triangle indices for all cells
    uint32_t* cell_offsets;
    uint32_t* cell_tris;
    uint32_t  cell_tris_count;

    // Query de-duplication (stamp per triangle).
    uint32_t* tri_stamp;
    uint32_t  stamp;

    // Simplified collision meshes:
    //  - floor/ceiling triangles are separated for fast vertical tests
    //  - wall hull remains in 2D segments for fast horizontal clipping
    uint32_t* floor_tri_indices;
    uint32_t  floor_tri_count;
    uint32_t* ceil_tri_indices;
    uint32_t  ceil_tri_count;

    // Internal BSP built from loaded world triangles. This is generated from OBJ
    // data at load time and used for renderer-side visibility traversal.
    WorldBspNode* bsp_nodes;
    uint32_t      bsp_node_count;
    uint32_t      bsp_node_cap;
    uint32_t      bsp_root;
    uint32_t*     bsp_tri_indices;
    uint32_t      bsp_tri_count;
    uint32_t*     bsp_wall_indices;
    uint32_t      bsp_wall_index_count;
    uint32_t*     wall_stamp;
    uint32_t      wall_stamp_counter;

    uint32_t*     bsp_door_indices;
    uint32_t      bsp_door_index_count;
    uint32_t*     door_stamp;
    uint32_t      door_stamp_counter;

    // Dynamic objects are kept separate from static BSP world geometry.
    uint32_t*     dynamic_door_indices;
    uint32_t      dynamic_door_count;
    uint32_t      dynamic_door_cap;
} World;

typedef struct Light{
    Vec3 pos;
    float intensity;
} Light;

#ifdef __cplusplus
extern "C" {
#endif

bool world_init(World* w, const Texture* wall, const Texture* floor, const Texture* ceil);
bool world_load_q1_bsp(World* w, const char* bsp_path,
                       const Texture* wall, const Texture* floor, const Texture* ceil, const Texture* stair);

bool world_load_obj_map(World* w, const char* obj_path,
                        const Texture* wall, const Texture* wall2, const Texture* wall3, const Texture* wall4, const Texture* wall5, const Texture* wall6, const Texture* wall7,
                        const Texture* floor, const Texture* floor2, const Texture* floor3, const Texture* floor4, const Texture* floor5, const Texture* floor6, const Texture* floor7,
                        const Texture* ceil, const Texture* ceil2, const Texture* ceil3, const Texture* ceil4, const Texture* ceil5, const Texture* ceil6, const Texture* ceil7,
                        const Texture* stair, const Texture* door,
                        const Texture* door_tex, const Texture* destination_tex, const Texture* switch_tex);

Door* world_alloc_door(World* w);
void  world_doors_update(World* w, float dt);
bool  world_doors_try_toggle(World* w, Vec3 cam_pos, Vec3 cam_fwd);
bool  world_switch_try_activate(World* w, Vec3 cam_pos, Vec3 cam_fwd);
bool  world_switch_near(const World* w, Vec3 cam_pos, Vec3 cam_fwd);
bool  world_locked_switch_door_near(const World* w, Vec3 cam_pos, Vec3 cam_fwd);
bool  world_add_runtime_marker(World* w, const char* name, Vec3 pos, Vec3 scale, Vec3 forward);
int   world_enable_all_switches(World* w);

void world__push_tri(World* w, Tri3D t);
void world__push_wall(World* w, Vec2 a, Vec2 b, float y0, float y1);
void world__rebuild_walls_from_tris(World* w);

bool world_floor_height_at(const World* w, float x, float z, float y_from, float y_min, float* out_y);
bool world_ceil_height_at (const World* w, float x, float z, float y_from, float y_max, float* out_y);
void world_free(World* w);

typedef struct {
    float t;
    Vec3 pos;
    Vec3 n;
    const Tri3D* tri;
} RayHit;

bool world_raycast(const World* w, Vec3 ro, Vec3 rd, float tmin, float tmax, RayHit* out_hit);

void world_add_decal(World* w, Vec3 pos, Vec3 n, float size, const Texture* tex);

void world_shotgun_fire(World* w, Vec3 ro, Vec3 fwd, Vec3 right, Vec3 up,
                        float spread, int pellets, const Texture* hole_tex);

bool world_collide(const World* w, Vec3* pos, float radius);

bool world_collide_entity(const World* w, Vec3* pos, float radius,
                         float entity_height, float step_height);

int  world_bsp_leaf_at_point(const World* w, float x, float z);
bool world_bsp_leaf_near_point(const World* w, int leaf_idx, Vec3 p, float radius);
bool world_bsp_leafs_near_each_other(const World* w, int leaf_a, int leaf_b, float radius);
bool world_bsp_leaf_visible_from_camera(const World* w, int leaf_idx, Vec3 cam_pos, Vec3 cam_fwd, float max_dist, float fov_deg);
bool world_bsp_leaf_ray_maybe_hit(const World* w, int leaf_idx, Vec3 ro, Vec3 rd, float tmin, float tmax);
int  world_bsp_gather_leafs_aabb(const World* w, float minx, float maxx, float minz, float maxz, int* out_leafs, int max_leafs);
int  world_query_doors_aabb(const World* w, float minx, float maxx, float minz, float maxz, uint32_t* out_doors, int max_doors);

#ifdef __cplusplus
}
#endif
