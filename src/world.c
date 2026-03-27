/*
  world.c
  World loading (OBJ map), tags (wall/floor/ceiling), raycasts, decals, doors.
*/

#include "world.h"
#ifndef KR_PI_F
#define KR_PI_F 3.14159265358979323846f
#endif
#include "obj.h"
#include "config.h"
#include "q1bsp.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <ctype.h>
#include "fixed16.h"

enum {
    Q1_SCALE_DENOM = 32,
    Q1_PLAYER_ORIGIN_TO_FLOOR = 24,
};

// Forward decls used by early helpers.
static void tri_bounds(const Tri3D* t, Vec3* mn, Vec3* mx);
static Vec3 tri_normal(const Tri3D* t);
static bool collide_seg(Vec2 a, Vec2 b, Vec2* pos, float r);
static void world__build_collision_meshes(World* w);
static void world__optimize_wall_hulls(World* w);
static inline Vec2 rot2(Vec2 p, float ang);
static bool collide_circle_aabb2(Vec2* p, float r, float minx, float maxx, float minz, float maxz);
static void world__bsp_free(World* w);
static bool world__bsp_build(World* w);
static void world__bsp_build_leaf_wall_ranges(World* w);
static void world__bsp_build_leaf_door_ranges(World* w);
static void world__rebuild_dynamic_lists(World* w);
static void world__bsp_query_tris_aabb(const World* w, uint32_t node_idx,
                                       float minx, float maxx, float minz, float maxz,
                                       uint32_t* out_count);
static void world__bsp_query_walls_aabb(const World* w, uint32_t node_idx,
                                        float minx, float maxx, float minz, float maxz,
                                        uint32_t* out_count);
static void world__bsp_query_doors_aabb(const World* w, uint32_t node_idx,
                                        float minx, float maxx, float minz, float maxz,
                                        uint32_t* out_count);
static int world__bsp_query_leafs_aabb_rec(const World* w, uint32_t node_idx,
                                           float minx, float maxx, float minz, float maxz,
                                           int* out_leafs, int max_leafs, int count);
static void world__bsp_query_tris_aabb(const World* w, uint32_t node_idx,
                                       float minx, float maxx, float minz, float maxz,
                                       uint32_t* out_count);
static void world__bsp_query_walls_aabb(const World* w, uint32_t node_idx,
                                        float minx, float maxx, float minz, float maxz,
                                        uint32_t* out_count);

static inline float f_abs(float x){ return (x < 0.0f) ? -x : x; }

static bool ray_tri_intersect(Vec3 ro, Vec3 rd, const Tri3D* t, float* out_t, float* out_u, float* out_v){
    if(!t) return false;
    const Vec3 e1 = v3_sub(t->p1, t->p0);
    const Vec3 e2 = v3_sub(t->p2, t->p0);
    const Vec3 p = v3_cross(rd, e2);
    const float det = v3_dot(e1, p);
    if(f_abs(det) < 1e-8f) return false;
    const float inv_det = 1.0f / det;
    const Vec3 s = v3_sub(ro, t->p0);
    const float u = v3_dot(s, p) * inv_det;
    if(u < 0.0f || u > 1.0f) return false;
    const Vec3 q = v3_cross(s, e1);
    const float v = v3_dot(rd, q) * inv_det;
    if(v < 0.0f || (u + v) > 1.0f) return false;
    const float tt = v3_dot(e2, q) * inv_det;
    if(tt < 0.0f) return false;
    if(out_t) *out_t = tt;
    if(out_u) *out_u = u;
    if(out_v) *out_v = v;
    return true;
}

static uint32_t world__next_wall_mark(World* w){
    if(!w || !w->wall_stamp) return 0u;
    w->wall_stamp_counter++;
    if(w->wall_stamp_counter == 0u){
        memset(w->wall_stamp, 0, w->wall_count * sizeof(uint32_t));
        w->wall_stamp_counter = 1u;
    }
    return w->wall_stamp_counter;
}

static uint32_t world__next_door_mark(World* w){
    if(!w || !w->door_stamp) return 0u;
    w->door_stamp_counter++;
    if(w->door_stamp_counter == 0u){
        memset(w->door_stamp, 0, w->door_count * sizeof(uint32_t));
        w->door_stamp_counter = 1u;
    }
    return w->door_stamp_counter;
}

// -------------------------------
// Internal BSP (loaded from OBJ / generated tris)
// -------------------------------

static void world__bsp_free(World* w){
    if(!w) return;
    free(w->bsp_nodes); w->bsp_nodes = NULL;
    free(w->bsp_tri_indices); w->bsp_tri_indices = NULL;
    free(w->bsp_wall_indices); w->bsp_wall_indices = NULL;
    free(w->wall_stamp); w->wall_stamp = NULL;
    free(w->bsp_door_indices); w->bsp_door_indices = NULL;
    free(w->door_stamp); w->door_stamp = NULL;
    w->bsp_node_count = 0;
    w->bsp_node_cap = 0;
    w->bsp_root = 0;
    w->bsp_tri_count = 0;
    w->bsp_wall_index_count = 0;
    w->wall_stamp_counter = 0;
    w->bsp_door_index_count = 0;
    w->door_stamp_counter = 0;
}

static const World* g_bsp_sort_world = NULL;
static int g_bsp_sort_axis = 0;

static float world__tri_axis_center(const World* w, uint32_t ti, int axis){
    const Tri3D* t = &w->tris[ti];
    const float c = (axis == 0)
        ? (t->p0.x + t->p1.x + t->p2.x) * (1.0f / 3.0f)
        : (t->p0.z + t->p1.z + t->p2.z) * (1.0f / 3.0f);
    return c;
}

static int world__bsp_qsort_cmp(const void* a, const void* b){
    const uint32_t ia = *(const uint32_t*)a;
    const uint32_t ib = *(const uint32_t*)b;
    const float ca = world__tri_axis_center(g_bsp_sort_world, ia, g_bsp_sort_axis);
    const float cb = world__tri_axis_center(g_bsp_sort_world, ib, g_bsp_sort_axis);
    if(ca < cb) return -1;
    if(ca > cb) return 1;
    return (ia < ib) ? -1 : (ia > ib);
}

static void world__bsp_range_bounds(const World* w, const uint32_t* idx, uint32_t start, uint32_t count, Vec3* out_min, Vec3* out_max){
    Vec3 mn = v3( 1e30f, 1e30f, 1e30f);
    Vec3 mx = v3(-1e30f,-1e30f,-1e30f);
    for(uint32_t i=0; i<count; ++i){
        Vec3 tbmin, tbmax;
        tri_bounds(&w->tris[idx[start + i]], &tbmin, &tbmax);
        if(tbmin.x < mn.x) mn.x = tbmin.x;
        if(tbmin.y < mn.y) mn.y = tbmin.y;
        if(tbmin.z < mn.z) mn.z = tbmin.z;
        if(tbmax.x > mx.x) mx.x = tbmax.x;
        if(tbmax.y > mx.y) mx.y = tbmax.y;
        if(tbmax.z > mx.z) mx.z = tbmax.z;
    }
    *out_min = mn;
    *out_max = mx;
}

static int aabb_overlap_xz(float aminx, float amaxx, float aminz, float amaxz,
                           float bminx, float bmaxx, float bminz, float bmaxz){
    if(amaxx < bminx || aminx > bmaxx) return 0;
    if(amaxz < bminz || aminz > bmaxz) return 0;
    return 1;
}

static int ray_aabb(Vec3 ro, Vec3 rd, float tmin, float tmax, Vec3 bmin, Vec3 bmax){
    for(int axis=0; axis<3; ++axis){
        const float o = (axis==0)?ro.x:((axis==1)?ro.y:ro.z);
        const float d = (axis==0)?rd.x:((axis==1)?rd.y:rd.z);
        const float mn = (axis==0)?bmin.x:((axis==1)?bmin.y:bmin.z);
        const float mx = (axis==0)?bmax.x:((axis==1)?bmax.y:bmax.z);
        if(fabsf(d) < 1e-8f){
            if(o < mn || o > mx) return 0;
            continue;
        }
        float inv = 1.0f / d;
        float t0 = (mn - o) * inv;
        float t1 = (mx - o) * inv;
        if(t0 > t1){ float tmp=t0; t0=t1; t1=tmp; }
        if(t0 > tmin) tmin = t0;
        if(t1 < tmax) tmax = t1;
        if(tmin > tmax) return 0;
    }
    return 1;
}

static void wall_bounds(const WallSeg* s, float* minx, float* maxx, float* minz, float* maxz){
    *minx = fminf(s->a.x, s->b.x); *maxx = fmaxf(s->a.x, s->b.x);
    *minz = fminf(s->a.y, s->b.y); *maxz = fmaxf(s->a.y, s->b.y);
}

static uint32_t world__bsp_new_node(World* w){
    if(w->bsp_node_count >= w->bsp_node_cap){
        uint32_t nc = w->bsp_node_cap ? (w->bsp_node_cap * 2u) : 128u;
        WorldBspNode* nn = (WorldBspNode*)realloc(w->bsp_nodes, (size_t)nc * sizeof(WorldBspNode));
        if(!nn) return UINT32_MAX;
        w->bsp_nodes = nn;
        w->bsp_node_cap = nc;
    }
    const uint32_t idx = w->bsp_node_count++;
    w->bsp_nodes[idx] = (WorldBspNode){0};
    w->bsp_nodes[idx].front = -1;
    w->bsp_nodes[idx].back = -1;
    return idx;
}

static uint32_t world__bsp_build_rec(World* w, uint32_t start, uint32_t count, int depth){
    const uint32_t node_idx = world__bsp_new_node(w);
    if(node_idx == UINT32_MAX) return UINT32_MAX;

    WorldBspNode* node = &w->bsp_nodes[node_idx];
    world__bsp_range_bounds(w, w->bsp_tri_indices, start, count, &node->bounds_min, &node->bounds_max);
    node->start = start;
    node->count = count;

    const float ex = node->bounds_max.x - node->bounds_min.x;
    const float ez = node->bounds_max.z - node->bounds_min.z;
    const int axis = (ex >= ez) ? 0 : 1;
    node->axis = (uint8_t)axis;

    const uint32_t leaf_max = 40u;
    if(count <= leaf_max || depth >= 24 || (ex < 1.5f && ez < 1.5f)){
        node->is_leaf = 1;
        return node_idx;
    }

    g_bsp_sort_world = w;
    g_bsp_sort_axis = axis;
    qsort(w->bsp_tri_indices + start, (size_t)count, sizeof(uint32_t), world__bsp_qsort_cmp);

    const uint32_t mid = start + count / 2u;
    if(mid <= start || mid >= start + count){
        node->is_leaf = 1;
        return node_idx;
    }

    const float split = world__tri_axis_center(w, w->bsp_tri_indices[mid], axis);
    node->split = split;
    node->is_leaf = 0;

    const uint32_t front = world__bsp_build_rec(w, start, mid - start, depth + 1);
    const uint32_t back  = world__bsp_build_rec(w, mid, start + count - mid, depth + 1);
    if(front == UINT32_MAX || back == UINT32_MAX){
        node->is_leaf = 1;
        node->front = -1;
        node->back = -1;
        return node_idx;
    }
    node->front = (int32_t)front;
    node->back  = (int32_t)back;
    return node_idx;
}

static void world__bsp_build_leaf_wall_ranges(World* w){
    if(!w || !w->bsp_nodes || w->bsp_node_count == 0) return;
    free(w->bsp_wall_indices); w->bsp_wall_indices = NULL; w->bsp_wall_index_count = 0;
    if(w->wall_count == 0) return;

    uint32_t cap = (uint32_t)(w->wall_count * 2u + 64u);
    w->bsp_wall_indices = (uint32_t*)malloc((size_t)cap * sizeof(uint32_t));
    if(!w->bsp_wall_indices) return;

    for(uint32_t ni=0; ni<w->bsp_node_count; ++ni){
        WorldBspNode* n = &w->bsp_nodes[ni];
        n->wall_start = w->bsp_wall_index_count;
        n->wall_count = 0;
        n->door_start = 0;
        n->door_count = 0;
        if(!n->is_leaf) continue;
        const float pad = 0.10f;
        for(uint32_t wi=0; wi<(uint32_t)w->wall_count; ++wi){
            const WallSeg* s = &w->walls[wi];
            float minx,maxx,minz,maxz;
            wall_bounds(s,&minx,&maxx,&minz,&maxz);
            if(!aabb_overlap_xz(minx,maxx,minz,maxz,
                                n->bounds_min.x - pad, n->bounds_max.x + pad,
                                n->bounds_min.z - pad, n->bounds_max.z + pad)) continue;
            if(w->bsp_wall_index_count >= cap){
                uint32_t ncap = cap * 2u;
                uint32_t* nw = (uint32_t*)realloc(w->bsp_wall_indices, (size_t)ncap * sizeof(uint32_t));
                if(!nw) return;
                w->bsp_wall_indices = nw;
                cap = ncap;
            }
            w->bsp_wall_indices[w->bsp_wall_index_count++] = wi;
            n->wall_count++;
        }
    }
    if(w->bsp_wall_index_count == 0){
        free(w->bsp_wall_indices); w->bsp_wall_indices = NULL;
    }else{
        uint32_t* nw = (uint32_t*)realloc(w->bsp_wall_indices, (size_t)w->bsp_wall_index_count * sizeof(uint32_t));
        if(nw) w->bsp_wall_indices = nw;
    }
    free(w->wall_stamp);
    w->wall_stamp = (uint32_t*)calloc(w->wall_count ? w->wall_count : 1u, sizeof(uint32_t));
    w->wall_stamp_counter = 1u;
}

static void world__bsp_build_leaf_door_ranges(World* w){
    if(!w || !w->bsp_nodes || w->bsp_node_count == 0) return;
    free(w->bsp_door_indices); w->bsp_door_indices = NULL; w->bsp_door_index_count = 0;
    free(w->door_stamp); w->door_stamp = NULL; w->door_stamp_counter = 0;
    for(uint32_t ni=0; ni<w->bsp_node_count; ++ni){
        w->bsp_nodes[ni].door_start = 0;
        w->bsp_nodes[ni].door_count = 0;
    }
    if(w->door_count == 0) return;

    uint32_t cap = (uint32_t)(w->door_count * 4u + 64u);
    w->bsp_door_indices = (uint32_t*)malloc((size_t)cap * sizeof(uint32_t));
    if(!w->bsp_door_indices) return;

    for(uint32_t ni=0; ni<w->bsp_node_count; ++ni){
        WorldBspNode* n = &w->bsp_nodes[ni];
        n->door_start = w->bsp_door_index_count;
        n->door_count = 0;
        if(!n->is_leaf) continue;
        const float pad = 0.15f;
        for(uint32_t di=0; di<(uint32_t)w->door_count; ++di){
            const Door* d = &w->doors[di];
            float dx0 = fminf(d->closed_pos.x + d->bbox_min.x, d->open_pos.x + d->bbox_min.x) - pad;
            float dx1 = fmaxf(d->closed_pos.x + d->bbox_max.x, d->open_pos.x + d->bbox_max.x) + pad;
            float dz0 = fminf(d->closed_pos.z + d->bbox_min.z, d->open_pos.z + d->bbox_min.z) - pad;
            float dz1 = fmaxf(d->closed_pos.z + d->bbox_max.z, d->open_pos.z + d->bbox_max.z) + pad;
            if(!aabb_overlap_xz(dx0,dx1,dz0,dz1,
                                n->bounds_min.x - pad, n->bounds_max.x + pad,
                                n->bounds_min.z - pad, n->bounds_max.z + pad)) continue;
            if(w->bsp_door_index_count >= cap){
                uint32_t ncap = cap * 2u;
                uint32_t* nd = (uint32_t*)realloc(w->bsp_door_indices, (size_t)ncap * sizeof(uint32_t));
                if(!nd) return;
                w->bsp_door_indices = nd;
                cap = ncap;
            }
            w->bsp_door_indices[w->bsp_door_index_count++] = di;
            n->door_count++;
        }
    }
    if(w->bsp_door_index_count == 0){
        free(w->bsp_door_indices); w->bsp_door_indices = NULL;
    }else{
        uint32_t* nd = (uint32_t*)realloc(w->bsp_door_indices, (size_t)w->bsp_door_index_count * sizeof(uint32_t));
        if(nd) w->bsp_door_indices = nd;
    }
    w->door_stamp = (uint32_t*)calloc(w->door_count ? w->door_count : 1u, sizeof(uint32_t));
    w->door_stamp_counter = 1u;
}

static void world__rebuild_dynamic_lists(World* w){
    if(!w) return;
    free(w->dynamic_door_indices); w->dynamic_door_indices = NULL; w->dynamic_door_count = 0; w->dynamic_door_cap = 0;
    if(w->door_count == 0) return;
    w->dynamic_door_indices = (uint32_t*)malloc(w->door_count * sizeof(uint32_t));
    if(!w->dynamic_door_indices) return;
    w->dynamic_door_cap = (uint32_t)w->door_count;
    for(uint32_t i=0; i<(uint32_t)w->door_count; ++i) w->dynamic_door_indices[w->dynamic_door_count++] = i;
}

static bool world__bsp_build(World* w){
    if(!w || w->tri_count == 0) return false;
    world__bsp_free(w);
    w->bsp_tri_indices = (uint32_t*)malloc(w->tri_count * sizeof(uint32_t));
    if(!w->bsp_tri_indices) return false;
    w->bsp_tri_count = (uint32_t)w->tri_count;
    for(uint32_t i=0; i<w->bsp_tri_count; ++i) w->bsp_tri_indices[i] = i;
    const uint32_t root = world__bsp_build_rec(w, 0, w->bsp_tri_count, 0);
    if(root == UINT32_MAX || w->bsp_node_count == 0){
        world__bsp_free(w);
        return false;
    }
    w->bsp_root = root;
    world__bsp_build_leaf_wall_ranges(w);
    world__bsp_build_leaf_door_ranges(w);
    return true;
}

// -------------------------------
// Triangle spatial grid (XZ)
// -------------------------------

static inline int clamp_i(int v, int lo, int hi){
    if(v < lo) return lo;
    if(v > hi) return hi;
    return v;
}

static inline int world__grid_cell_x(const World* w, float x){
    return (int)floorf((x - w->grid_origin.x) / w->grid_cell_size);
}

static inline int world__grid_cell_z(const World* w, float z){
    return (int)floorf((z - w->grid_origin.z) / w->grid_cell_size);
}

static inline uint32_t world__grid_cell_index(const World* w, int cx, int cz){
    return (uint32_t)(cz * w->grid_w + cx);
}

static void world__grid_free(World* w){
    if(!w) return;
    free(w->cell_offsets); w->cell_offsets = NULL;
    free(w->cell_tris);    w->cell_tris = NULL;
    w->cell_tris_count = 0;
    free(w->tri_stamp);    w->tri_stamp = NULL;
    w->stamp = 0;
    w->grid_cell_size = 0.0f;
    w->grid_w = 0;
    w->grid_h = 0;
    w->grid_origin = v3(0,0,0);
}

static bool world__grid_build(World* w, float cell_size){
    if(!w || w->tri_count == 0) return false;
    if(cell_size <= 0.01f) cell_size = 1.0f;

    world__grid_free(w);

    if(!w->bounds_valid){
        // Should not happen (bounds are updated when tris are pushed), but keep safe.
        Vec3 mn = v3( 1e30f, 1e30f, 1e30f);
        Vec3 mx = v3(-1e30f,-1e30f,-1e30f);
        for(size_t i=0;i<w->tri_count;i++){
            const Tri3D* t = &w->tris[i];
            Vec3 p[3] = {t->p0,t->p1,t->p2};
            for(int k=0;k<3;k++){
                if(p[k].x < mn.x) mn.x = p[k].x;
                if(p[k].y < mn.y) mn.y = p[k].y;
                if(p[k].z < mn.z) mn.z = p[k].z;
                if(p[k].x > mx.x) mx.x = p[k].x;
                if(p[k].y > mx.y) mx.y = p[k].y;
                if(p[k].z > mx.z) mx.z = p[k].z;
            }
        }
        w->bounds_valid = true;
        w->bounds_min = mn;
        w->bounds_max = mx;
    }

    // Expand slightly to avoid boundary precision issues.
    const float pad = 0.01f;
    float minx = w->bounds_min.x - pad;
    float minz = w->bounds_min.z - pad;
    float maxx = w->bounds_max.x + pad;
    float maxz = w->bounds_max.z + pad;

    int gw = (int)ceilf((maxx - minx) / cell_size);
    int gh = (int)ceilf((maxz - minz) / cell_size);
    if(gw < 1) gw = 1;
    if(gh < 1) gh = 1;

    // Guard against pathological maps.
    const int MAX_DIM = 4096;
    if(gw > MAX_DIM) gw = MAX_DIM;
    if(gh > MAX_DIM) gh = MAX_DIM;

    const uint32_t cell_count = (uint32_t)(gw * gh);
    uint32_t* counts = (uint32_t*)calloc(cell_count, sizeof(uint32_t));
    if(!counts) return false;

    // Pass 1: count refs.
    for(size_t ti=0; ti<w->tri_count; ++ti){
        const Tri3D* t = &w->tris[ti];
        Vec3 mn, mx;
        tri_bounds(t, &mn, &mx);

        int cx0 = (int)floorf((mn.x - minx) / cell_size);
        int cx1 = (int)floorf((mx.x - minx) / cell_size);
        int cz0 = (int)floorf((mn.z - minz) / cell_size);
        int cz1 = (int)floorf((mx.z - minz) / cell_size);

        cx0 = clamp_i(cx0, 0, gw-1);
        cx1 = clamp_i(cx1, 0, gw-1);
        cz0 = clamp_i(cz0, 0, gh-1);
        cz1 = clamp_i(cz1, 0, gh-1);

        for(int cz=cz0; cz<=cz1; ++cz){
            for(int cx=cx0; cx<=cx1; ++cx){
                counts[(uint32_t)(cz*gw + cx)]++;
            }
        }
    }

    uint32_t* offsets = (uint32_t*)malloc((cell_count + 1) * sizeof(uint32_t));
    if(!offsets){ free(counts); return false; }
    offsets[0] = 0;
    for(uint32_t i=0; i<cell_count; ++i){
        offsets[i+1] = offsets[i] + counts[i];
    }
    const uint32_t total = offsets[cell_count];
    uint32_t* tris = (uint32_t*)malloc(total * sizeof(uint32_t));
    if(!tris){ free(counts); free(offsets); return false; }

    // Reuse counts as write cursor (reset to 0).
    memset(counts, 0, cell_count * sizeof(uint32_t));

    // Pass 2: fill.
    for(size_t ti=0; ti<w->tri_count; ++ti){
        const Tri3D* t = &w->tris[ti];
        Vec3 mn, mx;
        tri_bounds(t, &mn, &mx);

        int cx0 = (int)floorf((mn.x - minx) / cell_size);
        int cx1 = (int)floorf((mx.x - minx) / cell_size);
        int cz0 = (int)floorf((mn.z - minz) / cell_size);
        int cz1 = (int)floorf((mx.z - minz) / cell_size);

        cx0 = clamp_i(cx0, 0, gw-1);
        cx1 = clamp_i(cx1, 0, gw-1);
        cz0 = clamp_i(cz0, 0, gh-1);
        cz1 = clamp_i(cz1, 0, gh-1);

        for(int cz=cz0; cz<=cz1; ++cz){
            for(int cx=cx0; cx<=cx1; ++cx){
                const uint32_t ci = (uint32_t)(cz*gw + cx);
                const uint32_t woff = offsets[ci] + counts[ci]++;
                tris[woff] = (uint32_t)ti;
            }
        }
    }

    free(counts);

    w->grid_cell_size = cell_size;
    w->grid_w = gw;
    w->grid_h = gh;
    w->grid_origin = v3(minx, 0.0f, minz);
    w->cell_offsets = offsets;
    w->cell_tris = tris;
    w->cell_tris_count = total;
    w->tri_stamp = (uint32_t*)calloc(w->tri_count, sizeof(uint32_t));
    w->stamp = 1;
    return w->tri_stamp != NULL;
}

static inline void world__grid_query_begin(World* w){
    if(!w || !w->tri_stamp) return;
    w->stamp++;
    if(w->stamp == 0){
        // Wraparound: clear stamps.
        memset(w->tri_stamp, 0, w->tri_count * sizeof(uint32_t));
        w->stamp = 1;
    }
}

static inline bool world__grid_mark(World* w, uint32_t tri_index){
    if(!w || !w->tri_stamp) return true; // no dedupe available
    if(w->tri_stamp[tri_index] == w->stamp) return false;
    w->tri_stamp[tri_index] = w->stamp;
    return true;
}

// Forward declarations for file-local helpers used before definition.


static bool tri_is_walkable_floor(const World* w, const Tri3D* t){
    Vec3 n = tri_normal(t);
    if(w->tex_ceil && t->tex == w->tex_ceil) return false;
    if(w->tex_floor && t->tex == w->tex_floor) return true;
    if(w->tex_stair && t->tex == w->tex_stair) return true;
    return n.y > 0.55f;
}

static bool tri_is_ceiling_surface(const World* w, const Tri3D* t){
    Vec3 n = tri_normal(t);
    if(w->tex_floor && t->tex == w->tex_floor) return false;
    if(w->tex_stair && t->tex == w->tex_stair) return false;
    if(w->tex_ceil && t->tex == w->tex_ceil) return true;
    return n.y < -0.55f;
}

static float tri_y_at_xz(const Tri3D* t, float x, float z, bool* ok){
    const float x0=t->p0.x, z0=t->p0.z;
    const float x1=t->p1.x, z1=t->p1.z;
    const float x2=t->p2.x, z2=t->p2.z;
    const float den = (z1-z2)*(x0-x2) + (x2-x1)*(z0-z2);
    if(fabsf(den) < 1e-10f){ if(ok) *ok=false; return 0.0f; }
    const float l0 = ((z1-z2)*(x-x2) + (x2-x1)*(z-z2)) / den;
    const float l1 = ((z2-z0)*(x-x2) + (x0-x2)*(z-z2)) / den;
    const float l2 = 1.0f - l0 - l1;
    const float eps = -1e-4f;
    if(l0 < eps || l1 < eps || l2 < eps){ if(ok) *ok=false; return 0.0f; }
    if(ok) *ok=true;
    return l0*t->p0.y + l1*t->p1.y + l2*t->p2.y;
}

static inline float wallseg_len2(const WallSeg* s){
    const float dx = s->b.x - s->a.x;
    const float dz = s->b.y - s->a.y;
    return dx*dx + dz*dz;
}

static inline bool wallseg_is_degenerate(const WallSeg* s){
    return wallseg_len2(s) < 1e-8f;
}

static inline bool v2_near(Vec2 a, Vec2 b, float eps){
    return fabsf(a.x - b.x) <= eps && fabsf(a.y - b.y) <= eps;
}

static inline bool ranges_overlap(float a0, float a1, float b0, float b1, float eps){
    return !(a1 < b0 - eps || b1 < a0 - eps);
}

static inline float overlap_amount(float a0, float a1, float b0, float b1){
    float lo = (a0 > b0) ? a0 : b0;
    float hi = (a1 < b1) ? a1 : b1;
    return hi - lo;
}

static bool wallseg_same_line(const WallSeg* a, const WallSeg* b, float ang_eps, float dist_eps){
    const float adx = a->b.x - a->a.x, adz = a->b.y - a->a.y;
    const float bdx = b->b.x - b->a.x, bdz = b->b.y - b->a.y;
    const float al2 = adx*adx + adz*adz;
    const float bl2 = bdx*bdx + bdz*bdz;
    if(al2 < 1e-8f || bl2 < 1e-8f) return false;
    const float al = sqrtf(al2), bl = sqrtf(bl2);
    const float cross = fabsf(adx*bdz - adz*bdx) / (al * bl);
    if(cross > ang_eps) return false;
    const float nx = -adz / al, nz = adx / al;
    const float da = fabsf((b->a.x - a->a.x)*nx + (b->a.y - a->a.y)*nz);
    const float db = fabsf((b->b.x - a->a.x)*nx + (b->b.y - a->a.y)*nz);
    return da <= dist_eps && db <= dist_eps;
}

static bool wallseg_merge_if_possible(WallSeg* a, const WallSeg* b){
    const float y_eps = 0.08f;
    const float p_eps = 0.03f;
    if(fabsf(a->y0 - b->y0) > y_eps || fabsf(a->y1 - b->y1) > y_eps) return false;
    if(!wallseg_same_line(a, b, 0.01f, 0.03f)) return false;

    const float dx = a->b.x - a->a.x, dz = a->b.y - a->a.y;
    const float l2 = dx*dx + dz*dz;
    if(l2 < 1e-8f) return false;

    const float ax1 = l2;
    const float bx0 = (b->a.x - a->a.x)*dx + (b->a.y - a->a.y)*dz;
    const float bx1 = (b->b.x - a->a.x)*dx + (b->b.y - a->a.y)*dz;
    float bmin = (bx0 < bx1) ? bx0 : bx1;
    float bmax = (bx0 < bx1) ? bx1 : bx0;
    if(bmax < -p_eps || bmin > ax1 + p_eps) return false;

    float tmin = 0.0f, tmax = ax1;
    Vec2 pts[4] = {a->a, a->b, b->a, b->b};
    for(int i=0;i<4;i++){
        float t = (pts[i].x - a->a.x)*dx + (pts[i].y - a->a.y)*dz;
        if(t < tmin) tmin = t;
        if(t > tmax) tmax = t;
    }
    const float inv = 1.0f / l2;
    a->a = v2(a->a.x + dx * (tmin * inv), a->a.y + dz * (tmin * inv));
    a->b = v2(a->a.x + dx * ((tmax - tmin) * inv), a->a.y + dz * ((tmax - tmin) * inv));
    if(a->y0 > b->y0) a->y0 = b->y0;
    if(a->y1 < b->y1) a->y1 = b->y1;
    if(a->skin < b->skin) a->skin = b->skin;
    return true;
}

static bool wallseg_duplicate_or_reverse(const WallSeg* a, const WallSeg* b){
    const float eps = 0.02f;
    if(!ranges_overlap(a->y0, a->y1, b->y0, b->y1, 0.05f)) return false;
    return (v2_near(a->a, b->a, eps) && v2_near(a->b, b->b, eps)) ||
           (v2_near(a->a, b->b, eps) && v2_near(a->b, b->a, eps));
}

static void world__optimize_wall_hulls(World* w){
    if(!w || w->wall_count == 0 || !w->walls) return;

    size_t out = 0;
    for(size_t i=0; i<w->wall_count; ++i){
        WallSeg s = w->walls[i];
        if(wallseg_is_degenerate(&s)) continue;
        if(s.y1 < s.y0){ float tmp=s.y0; s.y0=s.y1; s.y1=tmp; }
        s.skin = 0.008f;
        w->walls[out++] = s;
    }
    w->wall_count = out;

    for(size_t i=0; i<w->wall_count; ++i){
        for(size_t j=i+1; j<w->wall_count; ){
            if(wallseg_duplicate_or_reverse(&w->walls[i], &w->walls[j])){
                if(w->walls[i].y0 > w->walls[j].y0) w->walls[i].y0 = w->walls[j].y0;
                if(w->walls[i].y1 < w->walls[j].y1) w->walls[i].y1 = w->walls[j].y1;
                if(w->walls[i].skin < w->walls[j].skin) w->walls[i].skin = w->walls[j].skin;
                w->walls[j] = w->walls[w->wall_count - 1];
                --w->wall_count;
                continue;
            }
            ++j;
        }
    }

    bool changed = true;
    int pass = 0;
    while(changed && pass < 6){
        changed = false;
        ++pass;
        for(size_t i=0; i<w->wall_count; ++i){
            for(size_t j=i+1; j<w->wall_count; ){
                WallSeg merged = w->walls[i];
                if(wallseg_merge_if_possible(&merged, &w->walls[j])){
                    w->walls[i] = merged;
                    w->walls[j] = w->walls[w->wall_count - 1];
                    --w->wall_count;
                    changed = true;
                    continue;
                }
                ++j;
            }
        }
    }

    for(size_t i=0; i<w->wall_count; ++i){
        WallSeg* a = &w->walls[i];
        const float adx = a->b.x - a->a.x, adz = a->b.y - a->a.y;
        const float al2 = adx*adx + adz*adz;
        if(al2 < 1e-8f) continue;
        const float al = sqrtf(al2);
        const float anx = -adz / al, anz = adx / al;
        float best_dist = 1e30f;
        float best_overlap = 0.0f;
        for(size_t j=0; j<w->wall_count; ++j){
            if(i == j) continue;
            WallSeg* b = &w->walls[j];
            if(!ranges_overlap(a->y0, a->y1, b->y0, b->y1, 0.12f)) continue;
            if(!wallseg_same_line(a, b, 0.05f, 0.18f)) continue;
            const float dist = fabsf((b->a.x - a->a.x)*anx + (b->a.y - a->a.y)*anz);
            if(dist < 1e-5f || dist > 0.18f) continue;
            const float bx0 = (b->a.x - a->a.x)*adx + (b->a.y - a->a.y)*adz;
            const float bx1 = (b->b.x - a->a.x)*adx + (b->b.y - a->a.y)*adz;
            float bmin = (bx0 < bx1) ? bx0 : bx1;
            float bmax = (bx0 < bx1) ? bx1 : bx0;
            const float ov = overlap_amount(0.0f, al2, bmin, bmax);
            if(ov > al2 * 0.35f && dist < best_dist){
                best_dist = dist;
                best_overlap = ov;
            }
        }
        if(best_overlap > 0.0f){
            float extra = 0.030f;
            if(best_dist < 0.08f) extra = 0.040f;
            if(a->skin < extra) a->skin = extra;
        }
    }
}

static void world__build_collision_meshes(World* w){
    if(!w) return;
    free(w->floor_tri_indices); w->floor_tri_indices = NULL; w->floor_tri_count = 0;
    free(w->ceil_tri_indices);  w->ceil_tri_indices  = NULL; w->ceil_tri_count  = 0;
    if(w->tri_count == 0) return;

    uint32_t* floors = (uint32_t*)malloc(w->tri_count * sizeof(uint32_t));
    uint32_t* ceils  = (uint32_t*)malloc(w->tri_count * sizeof(uint32_t));
    if(!floors || !ceils){
        free(floors); free(ceils);
        return;
    }

    uint32_t fc = 0, cc = 0;
    for(uint32_t i=0; i<(uint32_t)w->tri_count; ++i){
        const Tri3D* t = &w->tris[i];
        if(!t->collidable) continue;
        if(tri_is_walkable_floor(w, t)) floors[fc++] = i;
        else if(tri_is_ceiling_surface(w, t)) ceils[cc++] = i;
    }

    if(fc > 0){
        w->floor_tri_indices = (uint32_t*)realloc(floors, fc * sizeof(uint32_t));
        w->floor_tri_count = fc;
    } else {
        free(floors);
    }
    if(cc > 0){
        w->ceil_tri_indices = (uint32_t*)realloc(ceils, cc * sizeof(uint32_t));
        w->ceil_tri_count = cc;
    } else {
        free(ceils);
    }
}

static bool collide_hull_once(const World* w, Vec2* p2, float bottom_y, float top_y, float radius, bool include_doors){
    bool any = false;
    const float qpad = radius + 0.20f;
    const float qminx = p2->x - qpad, qmaxx = p2->x + qpad;
    const float qminz = p2->y - qpad, qmaxz = p2->y + qpad;
    if(w->bsp_nodes && w->bsp_wall_indices && w->wall_stamp && w->bsp_node_count > 0 && w->bsp_root < w->bsp_node_count){
        World* mw = (World*)w;
        const uint32_t mark = world__next_wall_mark(mw);
        uint32_t dummy_count = 0;
        world__bsp_query_walls_aabb(w, w->bsp_root, qminx, qmaxx, qminz, qmaxz, &dummy_count);
        for(size_t i=0; i<w->wall_count; ++i){
            if(mw->wall_stamp[i] != mark) continue;
            const WallSeg* s = &w->walls[i];
            if(s->y0 >= top_y - 1e-4f) continue;
            if(s->y1 <= bottom_y + 1e-4f) continue;
            if(collide_seg(s->a, s->b, p2, radius + s->skin)) any = true;
        }
    }else{
        for(size_t i=0; i<w->wall_count; ++i){
            const WallSeg* s = &w->walls[i];
            if(s->y0 >= top_y - 1e-4f) continue;
            if(s->y1 <= bottom_y + 1e-4f) continue;
            if(collide_seg(s->a, s->b, p2, radius + s->skin)) any = true;
        }
    }
    if(include_doors){
        uint32_t door_ids[128];
        int door_count = world_query_doors_aabb(w, qminx, qmaxx, qminz, qmaxz, door_ids, 128);
        for(int dii=0; dii<door_count; ++dii){
            const Door* d = &w->doors[door_ids[dii]];
            if(!d->mesh) continue;
            if(d->t >= 0.90f) continue;
            float dy0 = d->pos.y + d->bbox_min.y;
            float dy1 = d->pos.y + d->bbox_max.y;
            if(dy0 >= top_y - 1e-4f) continue;
            if(dy1 <= bottom_y + 1e-4f) continue;
            Vec2 rel = v2(p2->x - d->pos.x, p2->y - d->pos.z);
            Vec2 local = rot2(rel, -d->yaw);
            if(collide_circle_aabb2(&local, radius + 0.008f,
                                    d->bbox_min.x, d->bbox_max.x,
                                    d->bbox_min.z, d->bbox_max.z)){
                Vec2 new_rel = rot2(local, d->yaw);
                p2->x = d->pos.x + new_rel.x;
                p2->y = d->pos.z + new_rel.y;
                any = true;
            }
        }
    }
    return any;
}

static bool collide_hull_swept_fixed(const World* w, Vec2 from, Vec2 to, float bottom_y, float top_y, float radius, Vec2* out){
    if(!w || !out) return false;
    Vec2 cur = from;
    const fx16 dx = fx16_abs(fx16_from_float(to.x - from.x));
    const fx16 dz = fx16_abs(fx16_from_float(to.y - from.y));
    const fx16 total = fx16_max(dx, dz);
    const fx16 max_step = fx16_from_float(0.10f);
    int steps = (total > 0) ? (int)((total + max_step - 1) / max_step) : 1;
    if(steps < 1) steps = 1;
    if(steps > 8) steps = 8;
    bool corrected = false;
    for(int i=0; i<steps; ++i){
        const float t = (float)(i + 1) / (float)steps;
        Vec2 probe = v2(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t);
        for(int iter=0; iter<2; ++iter){
            if(!collide_hull_once(w, &probe, bottom_y, top_y, radius, true)) break;
            corrected = true;
        }
        cur = probe;
    }
    *out = cur;
    return corrected;
}

static Vec3 q_to_world(Q1Vec3 q){
    const float s = 1.0f / (float)Q1_SCALE_DENOM;

    return v3(q.x * s, q.z * s, -q.y * s);
}

static float q_dot3(Q1Vec3 p, const float v[4]){
    return p.x*v[0] + p.y*v[1] + p.z*v[2] + v[3];
}

void world__push_tri(World* w, Tri3D t){
    if(w->tri_count + 1 > w->tri_cap){
        size_t new_cap = (w->tri_cap == 0) ? 256 : (w->tri_cap * 2);
        while(new_cap < w->tri_count + 1) new_cap *= 2;
        Tri3D* nt = (Tri3D*)realloc(w->tris, new_cap * sizeof(Tri3D));
        if(!nt) return;
        w->tris = nt;
        w->tri_cap = new_cap;
    }
    w->tris[w->tri_count++] = t;

    Vec3 pts[3] = { t.p0, t.p1, t.p2 };
    for(int i=0;i<3;i++){
        Vec3 p = pts[i];
        if(!w->bounds_valid){
            w->bounds_valid = true;
            w->bounds_min = p;
            w->bounds_max = p;
        }else{
            if(p.x < w->bounds_min.x) w->bounds_min.x = p.x;
            if(p.y < w->bounds_min.y) w->bounds_min.y = p.y;
            if(p.z < w->bounds_min.z) w->bounds_min.z = p.z;
            if(p.x > w->bounds_max.x) w->bounds_max.x = p.x;
            if(p.y > w->bounds_max.y) w->bounds_max.y = p.y;
            if(p.z > w->bounds_max.z) w->bounds_max.z = p.z;
        }
    }
}

void world__push_wall(World* w, Vec2 a, Vec2 b, float y0, float y1){
    if(w->wall_count + 1 > w->wall_cap){
        size_t new_cap = (w->wall_cap == 0) ? 256 : (w->wall_cap * 2);
        while(new_cap < w->wall_count + 1) new_cap *= 2;
        WallSeg* nw = (WallSeg*)realloc(w->walls, new_cap * sizeof(WallSeg));
        if(!nw) return;
        w->walls = nw;
        w->wall_cap = new_cap;
    }

    float lo = (y0 < y1) ? y0 : y1;
    float hi = (y0 < y1) ? y1 : y0;
    w->walls[w->wall_count++] = (WallSeg){a,b, lo, hi, 0.008f};
}

static Vec2 uv_planar(float u, float v){ return v2(u, v); }

static void add_quad(World* w,
                     Vec3 a, Vec3 b, Vec3 c, Vec3 d,
                     Vec2 uva, Vec2 uvb, Vec2 uvc, Vec2 uvd,
                     const Texture* tex, bool wrap){

    Tri3D t0 = {a,b,c, uva,uvb,uvc, tex, wrap, true, false, true};
    Tri3D t1 = {a,c,d, uva,uvc,uvd, tex, wrap, true, false, true};
    world__push_tri(w, t0);
    world__push_tri(w, t1);
}

static void add_room(World* w, float x0, float x1, float z0, float z1, float y0, float y1,
                     const Texture* wall, const Texture* floor, const Texture* ceil){
    const float S = 0.20f;

    add_quad(w,
        v3(x0,y0,z0), v3(x1,y0,z0), v3(x1,y0,z1), v3(x0,y0,z1),
        uv_planar((x0)*S,(z0)*S), uv_planar((x1)*S,(z0)*S), uv_planar((x1)*S,(z1)*S), uv_planar((x0)*S,(z1)*S),
        floor, true);

    add_quad(w,
        v3(x0,y1,z1), v3(x1,y1,z1), v3(x1,y1,z0), v3(x0,y1,z0),
        uv_planar((x0)*S,(z1)*S), uv_planar((x1)*S,(z1)*S), uv_planar((x1)*S,(z0)*S), uv_planar((x0)*S,(z0)*S),
        ceil, true);

    add_quad(w,
        v3(x0,y0,z0), v3(x1,y0,z0), v3(x1,y1,z0), v3(x0,y1,z0),
        uv_planar((x0)*S,0), uv_planar((x1)*S,0), uv_planar((x1)*S,(y1-y0)*S), uv_planar((x0)*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(x1,y0,z1), v3(x0,y0,z1), v3(x0,y1,z1), v3(x1,y1,z1),
        uv_planar((x1)*S,0), uv_planar((x0)*S,0), uv_planar((x0)*S,(y1-y0)*S), uv_planar((x1)*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(x0,y0,z1), v3(x0,y0,z0), v3(x0,y1,z0), v3(x0,y1,z1),
        uv_planar((z1)*S,0), uv_planar((z0)*S,0), uv_planar((z0)*S,(y1-y0)*S), uv_planar((z1)*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(x1,y0,z0), v3(x1,y0,z1), v3(x1,y1,z1), v3(x1,y1,z0),
        uv_planar((z0)*S,0), uv_planar((z1)*S,0), uv_planar((z1)*S,(y1-y0)*S), uv_planar((z0)*S,(y1-y0)*S),
        wall, true);
}

bool world_init(World* w, const Texture* wall, const Texture* floor, const Texture* ceil){
    if(!w) return false;
    *w = (World){0};
    w->decal_count = 0;
    w->decal_head = 0;
    w->preview_active = false;

    w->tex_wall  = wall;
    w->tex_wall2 = NULL;
    w->tex_floor = floor;
    w->tex_floor2 = NULL;
    w->tex_ceil  = ceil;
    w->tex_ceil2 = NULL;
    w->tex_stair = NULL;
    w->tex_door  = NULL;
    w->tex_destination = NULL;

    const float y0 = 0.0f, y1 = 3.0f;

    add_room(w, 0.0f, 10.0f, 0.0f, 10.0f, y0, y1, wall, floor, ceil);
    add_room(w, 10.0f, 20.0f, 0.0f, 10.0f, y0, y1, wall, floor, ceil);

    const float x = 10.0f;
    const float eps = 0.01f;
    const float S = 0.20f;

    const float door_z0 = 4.0f;
    const float door_z1 = 6.0f;
    const float door_y1 = 2.2f;

    add_quad(w,
        v3(x-eps,y0,0.0f), v3(x-eps,y0,door_z0), v3(x-eps,y1,door_z0), v3(x-eps,y1,0.0f),
        uv_planar(0.0f*S,0), uv_planar(door_z0*S,0), uv_planar(door_z0*S,(y1-y0)*S), uv_planar(0.0f*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(x-eps,y0,door_z1), v3(x-eps,y0,10.0f), v3(x-eps,y1,10.0f), v3(x-eps,y1,door_z1),
        uv_planar(door_z1*S,0), uv_planar(10.0f*S,0), uv_planar(10.0f*S,(y1-y0)*S), uv_planar(door_z1*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(x-eps,door_y1,door_z0), v3(x-eps,door_y1,door_z1), v3(x-eps,y1,door_z1), v3(x-eps,y1,door_z0),
        uv_planar(door_z0*S,door_y1*S), uv_planar(door_z1*S,door_y1*S), uv_planar(door_z1*S,y1*S), uv_planar(door_z0*S,y1*S),
        wall, true);

    const float wx0 = 5.0f - 0.075f;
    const float wx1 = 5.0f + 0.075f;
    const float wz0 = 3.0f;
    const float wz1 = 7.0f;

    add_quad(w,
        v3(wx0,y0,wz1), v3(wx0,y0,wz0), v3(wx0,y1,wz0), v3(wx0,y1,wz1),
        uv_planar(wz1*S,0), uv_planar(wz0*S,0), uv_planar(wz0*S,(y1-y0)*S), uv_planar(wz1*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(wx1,y0,wz0), v3(wx1,y0,wz1), v3(wx1,y1,wz1), v3(wx1,y1,wz0),
        uv_planar(wz0*S,0), uv_planar(wz1*S,0), uv_planar(wz1*S,(y1-y0)*S), uv_planar(wz0*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(wx0,y0,wz0), v3(wx1,y0,wz0), v3(wx1,y1,wz0), v3(wx0,y1,wz0),
        uv_planar(wx0*S,0), uv_planar(wx1*S,0), uv_planar(wx1*S,(y1-y0)*S), uv_planar(wx0*S,(y1-y0)*S),
        wall, true);

    add_quad(w,
        v3(wx1,y0,wz1), v3(wx0,y0,wz1), v3(wx0,y1,wz1), v3(wx1,y1,wz1),
        uv_planar(wx1*S,0), uv_planar(wx0*S,0), uv_planar(wx0*S,(y1-y0)*S), uv_planar(wx1*S,(y1-y0)*S),
        wall, true);

    world__push_wall(w, v2(0,0), v2(20,0), y0, y1);
    world__push_wall(w, v2(20,0), v2(20,10), y0, y1);
    world__push_wall(w, v2(20,10), v2(0,10), y0, y1);
    world__push_wall(w, v2(0,10), v2(0,0), y0, y1);

    world__push_wall(w, v2(10,0), v2(10,4), y0, y1);
    world__push_wall(w, v2(10,6), v2(10,10), y0, y1);

    world__push_wall(w, v2(wx0,wz0), v2(wx1,wz0), y0, y1);
    world__push_wall(w, v2(wx1,wz0), v2(wx1,wz1), y0, y1);
    world__push_wall(w, v2(wx1,wz1), v2(wx0,wz1), y0, y1);
    world__push_wall(w, v2(wx0,wz1), v2(wx0,wz0), y0, y1);

    world__build_collision_meshes(w);
    world__optimize_wall_hulls(w);
    (void)world__bsp_build(w);
    world__rebuild_dynamic_lists(w);
    return true;
}

static int str_ieq(const char* a, const char* b){
    if(!a || !b) return 0;
    while(*a && *b){
        char ca = *a, cb = *b;
        if(ca>='A' && ca<='Z') ca = (char)(ca - 'A' + 'a');
        if(cb>='A' && cb<='Z') cb = (char)(cb - 'A' + 'a');
        if(ca != cb) return 0;
        ++a; ++b;
    }
    return *a==0 && *b==0;
}


static int str_istartswith(const char* s, const char* prefix){
    if(!s || !prefix) return 0;
    while(*prefix){
        char a = *s++;
        char b = *prefix++;
        if(a == 0) return 0;
        if(a>='A' && a<='Z') a = (char)(a - 'A' + 'a');
        if(b>='A' && b<='Z') b = (char)(b - 'A' + 'a');
        if(a != b) return 0;
    }
    return 1;
}

static int is_player_spawn_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_ieq(name, "spawn")) return 1;
    // Blender duplicates often become spawn.001, spawn.002, ...
    if(str_istartswith(name, "spawn.")) return 1;
    return 0;
}

static int is_player1_respawn_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "player1_respawn")) return 1;
    return 0;
}

static int is_player2_respawn_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "player2_respawn")) return 1;
    return 0;
}

static int is_enemy1_spawn_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "enemy1_spawn")) return 1;
    return 0;
}

static int is_enemy_dog_spawn_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "enemy_dog")) return 1;
    return 0;
}

static int is_door1_name(const char* name){
    if(!name || !name[0]) return 0;
    // Allow door1, door1.001, ...
    if(str_istartswith(name, "door1")) return 1;
    return 0;
}

static int is_destination_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "destination")) return 1;
    return 0;
}

static int is_door2_name(const char* name){
    if(!name || !name[0]) return 0;
    // Allow door2, door2.001, ...
    if(str_istartswith(name, "door2")) return 1;
    return 0;
}

static int is_shells_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "shells")) return 1;
    return 0;
}

static int is_armor_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "armor")) return 1;
    return 0;
}

static int is_medkit_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "medkit")) return 1;
    return 0;
}

static int is_plasmagun_item_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "plasmagun_item")) return 1;
    return 0;
}

static int is_plasmaball_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "plasmaball")) return 1;
    return 0;
}

static int is_secret_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "secret")) return 1;
    return 0;
}

static int is_switch_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "switch")) return 1;
    return 0;
}

static int is_switch_door_name(const char* name){
    if(!name || !name[0]) return 0;
    if(str_istartswith(name, "switch_door")) return 1;
    return 0;
}

static void world__push_marker(World* w, const char* name, Vec3 pos){
    if(!w || !name || !name[0]) return;
    if(w->marker_count + 1 > w->marker_cap){
        size_t nc = w->marker_cap ? (w->marker_cap * 2) : 32;
        WorldMarker* nm = (WorldMarker*)realloc(w->markers, nc * sizeof(WorldMarker));
        if(!nm) return;
        w->markers = nm;
        w->marker_cap = nc;
    }
    WorldMarker* m = &w->markers[w->marker_count++];
    memset(m, 0, sizeof(*m));
    strncpy(m->name, name, sizeof(m->name)-1);
    m->name[sizeof(m->name)-1] = 0;
    m->pos = pos;
    m->scale = v3(1,1,1);
    m->forward = v3(0,0,0);
}


typedef enum {
    SURF_TAG_OTHER = 0,
    SURF_TAG_WALL,
    SURF_TAG_WALL2,
    SURF_TAG_WALL3,
    SURF_TAG_WALL4,
    SURF_TAG_WALL5,
    SURF_TAG_WALL6,
    SURF_TAG_WALL7,
    SURF_TAG_FLOOR,
    SURF_TAG_FLOOR2,
    SURF_TAG_FLOOR3,
    SURF_TAG_FLOOR4,
    SURF_TAG_FLOOR5,
    SURF_TAG_FLOOR6,
    SURF_TAG_FLOOR7,
    SURF_TAG_CEILING,
    SURF_TAG_CEILING2,
    SURF_TAG_CEILING3,
    SURF_TAG_CEILING4,
    SURF_TAG_CEILING5,
    SURF_TAG_CEILING6,
    SURF_TAG_CEILING7,
    SURF_TAG_STAIRS,
} SurfaceTag;

static int is_ws(char c){
    return c==' ' || c=='\t' || c=='\n' || c=='\r';
}

static void canon_tex_tag(const char* in, char* out, size_t out_cap){

    if(!out || out_cap == 0){ return; }
    out[0] = 0;
    if(!in) return;

    const char* a = in;
    while(*a && is_ws(*a)) ++a;
    const char* b = a + strlen(a);
    while(b > a && is_ws(b[-1])) --b;
    if(b <= a) return;

    const char* base = a;
    for(const char* p=a; p<b; ++p){
        if(*p=='/' || *p=='\\') base = p + 1;
    }

    const char* end = b;
    for(const char* p=base; p<b; ++p){
        if(*p=='.'){ end = p; break; }
    }

    size_t oi = 0;
    for(const char* p=base; p<end && *p; ++p){
        char c = *p;
        if(c>='A' && c<='Z') c = (char)(c - 'A' + 'a');
        if(oi + 1 < out_cap) out[oi++] = c;
    }
    out[oi] = 0;
}

static SurfaceTag surface_tag_from_texname(const char* texname){
    char t[32];
    canon_tex_tag(texname, t, sizeof(t));
    if(!t[0]) return SURF_TAG_OTHER;
    if(strcmp(t, "wall") == 0) return SURF_TAG_WALL;
    if(strcmp(t, "wall2") == 0) return SURF_TAG_WALL2;
    if(strcmp(t, "wall3") == 0) return SURF_TAG_WALL3;
    if(strcmp(t, "wall4") == 0) return SURF_TAG_WALL4;
    if(strcmp(t, "wall5") == 0) return SURF_TAG_WALL5;
    if(strcmp(t, "wall6") == 0) return SURF_TAG_WALL6;
    if(strcmp(t, "wall7") == 0) return SURF_TAG_WALL7;
    if(strcmp(t, "floor") == 0) return SURF_TAG_FLOOR;
    if(strcmp(t, "floor2") == 0) return SURF_TAG_FLOOR2;
    if(strcmp(t, "floor3") == 0) return SURF_TAG_FLOOR3;
    if(strcmp(t, "floor4") == 0) return SURF_TAG_FLOOR4;
    if(strcmp(t, "floor5") == 0) return SURF_TAG_FLOOR5;
    if(strcmp(t, "floor6") == 0) return SURF_TAG_FLOOR6;
    if(strcmp(t, "floor7") == 0) return SURF_TAG_FLOOR7;
    if(strcmp(t, "ceiling") == 0 || strcmp(t, "ceil") == 0) return SURF_TAG_CEILING;
    if(strcmp(t, "ceiling2") == 0 || strcmp(t, "ceil2") == 0) return SURF_TAG_CEILING2;
    if(strcmp(t, "ceiling3") == 0 || strcmp(t, "ceil3") == 0) return SURF_TAG_CEILING3;
    if(strcmp(t, "ceiling4") == 0 || strcmp(t, "ceil4") == 0) return SURF_TAG_CEILING4;
    if(strcmp(t, "ceiling5") == 0 || strcmp(t, "ceil5") == 0) return SURF_TAG_CEILING5;
    if(strcmp(t, "ceiling6") == 0 || strcmp(t, "ceil6") == 0) return SURF_TAG_CEILING6;
    if(strcmp(t, "ceiling7") == 0 || strcmp(t, "ceil7") == 0) return SURF_TAG_CEILING7;
    if(strcmp(t, "stairs") == 0 || strcmp(t, "stair") == 0) return SURF_TAG_STAIRS;
    if(strcmp(t, "ramp") == 0 || strcmp(t, "slope") == 0) return SURF_TAG_STAIRS;
    return SURF_TAG_OTHER;
}

static SurfaceTag surface_tag_from_face(const char* texname, Vec3 face_nrm){

    SurfaceTag t = surface_tag_from_texname(texname);
    if(t != SURF_TAG_OTHER) return t;

    char canon[32];
    canon_tex_tag(texname, canon, sizeof(canon));
    if(canon[0]) return SURF_TAG_OTHER;

    if(face_nrm.y >= 0.65f) return SURF_TAG_FLOOR;
    if(face_nrm.y <= -0.65f) return SURF_TAG_CEILING;
    if(fabsf(face_nrm.y) <= 0.25f) return SURF_TAG_WALL;

    if(face_nrm.y > 0.0f) return SURF_TAG_STAIRS;
    return SURF_TAG_WALL;
}

static const Texture* pick_tex_from_tag(SurfaceTag tag,
                                       const Texture* wall, const Texture* wall2, const Texture* wall3, const Texture* wall4, const Texture* wall5, const Texture* wall6, const Texture* wall7,
                                       const Texture* floor, const Texture* floor2, const Texture* floor3, const Texture* floor4, const Texture* floor5, const Texture* floor6, const Texture* floor7,
                                       const Texture* ceil, const Texture* ceil2, const Texture* ceil3, const Texture* ceil4, const Texture* ceil5, const Texture* ceil6, const Texture* ceil7,
                                       const Texture* stair){
    switch(tag){
        case SURF_TAG_WALL: return wall;
        case SURF_TAG_WALL2: return wall2 ? wall2 : wall;
        case SURF_TAG_WALL3: return wall3 ? wall3 : wall;
        case SURF_TAG_WALL4: return wall4 ? wall4 : wall;
        case SURF_TAG_WALL5: return wall5 ? wall5 : wall;
        case SURF_TAG_WALL6: return wall6 ? wall6 : wall;
        case SURF_TAG_WALL7: return wall7 ? wall7 : wall;
        case SURF_TAG_FLOOR: return floor;
        case SURF_TAG_FLOOR2: return floor2 ? floor2 : floor;
        case SURF_TAG_FLOOR3: return floor3 ? floor3 : floor;
        case SURF_TAG_FLOOR4: return floor4 ? floor4 : floor;
        case SURF_TAG_FLOOR5: return floor5 ? floor5 : floor;
        case SURF_TAG_FLOOR6: return floor6 ? floor6 : floor;
        case SURF_TAG_FLOOR7: return floor7 ? floor7 : floor;
        case SURF_TAG_CEILING: return ceil;
        case SURF_TAG_CEILING2: return ceil2 ? ceil2 : ceil;
        case SURF_TAG_CEILING3: return ceil3 ? ceil3 : ceil;
        case SURF_TAG_CEILING4: return ceil4 ? ceil4 : ceil;
        case SURF_TAG_CEILING5: return ceil5 ? ceil5 : ceil;
        case SURF_TAG_CEILING6: return ceil6 ? ceil6 : ceil;
        case SURF_TAG_CEILING7: return ceil7 ? ceil7 : ceil;
        case SURF_TAG_STAIRS: return stair ? stair : floor;
        default: return wall;
    }
}

static void gen_tiled_uv_for_tri(const Tri3D* t, SurfaceTag tag, Vec2* out0, Vec2* out1, Vec2* out2){
    const float inv = 1.0f / WORLD_TEX_TILE_SIZE;

    Vec3 e1 = v3_sub(t->p1, t->p0);
    Vec3 e2 = v3_sub(t->p2, t->p0);
    Vec3 n = v3_norm(v3_cross(e1, e2));

    if(tag == SURF_TAG_FLOOR || tag == SURF_TAG_FLOOR2 || tag == SURF_TAG_FLOOR3 || tag == SURF_TAG_FLOOR4 || tag == SURF_TAG_FLOOR5 || tag == SURF_TAG_FLOOR6 || tag == SURF_TAG_FLOOR7 || tag == SURF_TAG_CEILING || tag == SURF_TAG_CEILING2 || tag == SURF_TAG_CEILING3 || tag == SURF_TAG_CEILING4 || tag == SURF_TAG_CEILING5 || tag == SURF_TAG_CEILING6 || tag == SURF_TAG_CEILING7){
        *out0 = v2(t->p0.x * inv, t->p0.z * inv);
        *out1 = v2(t->p1.x * inv, t->p1.z * inv);
        *out2 = v2(t->p2.x * inv, t->p2.z * inv);
        return;
    }

    if(fabsf(n.z) >= fabsf(n.x)){

        *out0 = v2(t->p0.x * inv, t->p0.y * inv);
        *out1 = v2(t->p1.x * inv, t->p1.y * inv);
        *out2 = v2(t->p2.x * inv, t->p2.y * inv);
    }else{

        *out0 = v2(t->p0.z * inv, t->p0.y * inv);
        *out1 = v2(t->p1.z * inv, t->p1.y * inv);
        *out2 = v2(t->p2.z * inv, t->p2.y * inv);
    }
}

static inline void tri_flip_winding(Tri3D* t){

    Vec3 tp = t->p1; t->p1 = t->p2; t->p2 = tp;
    Vec2 tu = t->uv1; t->uv1 = t->uv2; t->uv2 = tu;
}

static void add_light(World* w, Vec3 pos, float intensity){
    w->lights = (Light*)realloc(w->lights, (w->light_count+1)*sizeof(Light));
    w->lights[w->light_count++] = (Light){ pos, intensity };
}

static bool parse_origin3(const char* s, Q1Vec3* out){
    if(!s || !out) return false;
    float x=0,y=0,z=0;
    if(sscanf(s, "%f %f %f", &x, &y, &z) != 3) return false;
    out->x = x; out->y = y; out->z = z;
    return true;
}

static void parse_entities(World* w, const char* ent_text){
    if(!w || !ent_text) return;

    const char* p = ent_text;
    while(*p){
        while(*p && *p!='{') ++p;
        if(!*p) break;
        ++p;

        char classname[128] = {0};
        char origin[128] = {0};
        char lightv[64] = {0};

        char key[64];
        char val[256];
        key[0]=0; val[0]=0;

        while(*p && *p!='}'){
            while(*p && (*p==' ' || *p=='\n' || *p=='\r' || *p=='\t')) ++p;
            if(*p=='"'){

                ++p;
                size_t ki=0;
                while(*p && *p!='"' && ki+1<sizeof(key)) key[ki++] = *p++;
                key[ki]=0;
                while(*p && *p!='"') ++p;
                if(*p=='"') ++p;

                while(*p && (*p==' ' || *p=='\n' || *p=='\r' || *p=='\t')) ++p;
                if(*p!='"') continue;

                ++p;
                size_t vi=0;
                while(*p && *p!='"' && vi+1<sizeof(val)) val[vi++] = *p++;
                val[vi]=0;
                while(*p && *p!='"') ++p;
                if(*p=='"') ++p;

                if(str_ieq(key, "classname")){
                    strncpy(classname, val, sizeof(classname)-1);
                    classname[sizeof(classname)-1] = 0;
                }else if(str_ieq(key, "origin")){
                    strncpy(origin, val, sizeof(origin)-1);
                    origin[sizeof(origin)-1] = 0;
                }else if(str_ieq(key, "light")){
                    strncpy(lightv, val, sizeof(lightv)-1);
                    lightv[sizeof(lightv)-1] = 0;
                }
            }else{
                ++p;
            }
        }

        while(*p && *p!='}') ++p;
        if(*p=='}') ++p;

        if(classname[0]){
            if(str_ieq(classname, "info_player_start") && origin[0]){
                Q1Vec3 o;
                if(parse_origin3(origin, &o)){

                    o.z -= (float)Q1_PLAYER_ORIGIN_TO_FLOOR;

                    w->has_spawn = true;
                    w->spawn_pos = q_to_world(o);
                }
            }else if(str_ieq(classname, "light") && origin[0]){
                Q1Vec3 o;
                if(parse_origin3(origin, &o)){
                    float inten = 1.0f;
                    if(lightv[0]){
                        float lv = 0.0f;
                        if(sscanf(lightv, "%f", &lv)==1 && lv>0.0f){

                            inten = 0.6f + (lv / 400.0f);
                            if(inten < 0.3f) inten = 0.3f;
                            if(inten > 2.5f) inten = 2.5f;
                        }
                    }
                    add_light(w, q_to_world(o), inten);
                }
            }
        }
    }
}

bool world_load_q1_bsp(World* w, const char* bsp_path,
                       const Texture* wall, const Texture* floor, const Texture* ceil, const Texture* stair){
    if(!w || !bsp_path) return false;

    world_free(w);
    *w = (World){0};
    w->ambient = 0.25f;

    const Texture* wall2 = wall;
    const Texture* floor2 = floor;
    const Texture* ceil2  = ceil;
    w->tex_wall  = wall;
    w->tex_wall2 = wall2;
    w->tex_floor = floor;
    w->tex_floor2 = floor2;
    w->tex_ceil  = ceil;
    w->tex_ceil2 = ceil2;
    w->tex_stair = stair;
    w->tex_door  = NULL;
    w->tex_destination = NULL;

    Q1Bsp bsp;
    if(!q1bsp_load(&bsp, bsp_path)){
        return false;
    }

    parse_entities(w, bsp.entities);
    if(w->light_count == 0){

        add_light(w, v3(0,2,0), 1.0f);
    }

    float ground_y = 1e30f;

    for(size_t fi=0; fi<bsp.face_count; ++fi){
        const Q1Face* f = &bsp.faces[fi];
        if(f->numedges < 3) continue;
        if(f->texinfo < 0 || (size_t)f->texinfo >= bsp.texinfo_count) continue;
        const Q1Texinfo* ti = &bsp.texinfo[f->texinfo];
        const char* texname = "";
        int texw = 64, texh = 64;
        if(ti->miptex >= 0 && (size_t)ti->miptex < bsp.miptex_count){
            texname = bsp.miptex[ti->miptex].name;
            texw = bsp.miptex[ti->miptex].width;
            texh = bsp.miptex[ti->miptex].height;
        }

        const Texture* tex = NULL;

        const int n = f->numedges;
        if(f->firstedge < 0 || (size_t)(f->firstedge + n) > bsp.surfedge_count) continue;

        Q1Vec3* qpoly = (Q1Vec3*)malloc((size_t)n * sizeof(Q1Vec3));
        Vec3*  wpoly  = (Vec3*)malloc((size_t)n * sizeof(Vec3));
        Vec2*  uvpoly = (Vec2*)malloc((size_t)n * sizeof(Vec2));
        if(!qpoly || !wpoly || !uvpoly){
            free(qpoly); free(wpoly); free(uvpoly);
            continue;
        }

        for(int i=0;i<n;i++){
            int se = bsp.surfedges[f->firstedge + i];
            int ei = se;
            int vidx = -1;
            if(ei >= 0){
                if((size_t)ei >= bsp.edge_count){ vidx = -1; }
                else vidx = (int)bsp.edges[(size_t)ei*2 + 0];
            }else{
                ei = -ei;
                if((size_t)ei >= bsp.edge_count){ vidx = -1; }
                else vidx = (int)bsp.edges[(size_t)ei*2 + 1];
            }
            if(vidx < 0 || (size_t)vidx >= bsp.vert_count){
                qpoly[i] = (Q1Vec3){0,0,0};
            }else{
                qpoly[i] = bsp.verts[vidx];
            }

            wpoly[i] = q_to_world(qpoly[i]);
            if(wpoly[i].y < ground_y) ground_y = wpoly[i].y;

            float u = q_dot3(qpoly[i], ti->s) / (float)texw;
            float v = q_dot3(qpoly[i], ti->t) / (float)texh;

            v = 1.0f - v;
            uvpoly[i] = v2(u, v);
        }

        Vec3 e1 = v3_sub(wpoly[1], wpoly[0]);
        Vec3 e2 = v3_sub(wpoly[2], wpoly[0]);
        Vec3 nrm = v3_norm(v3_cross(e1, e2));

        SurfaceTag tag = surface_tag_from_face(texname, nrm);
        tex = pick_tex_from_tag(tag, wall, wall2, wall, wall2, wall, wall2, wall, floor, floor2, floor, floor2, floor, floor2, floor, ceil, ceil2, ceil, ceil2, ceil, ceil2, ceil, stair);
        if(!tex) tex = wall;

        for(int i=1;i+1<n;i++){
            Tri3D t = {
                wpoly[0], wpoly[i], wpoly[i+1],
                uvpoly[0], uvpoly[i], uvpoly[i+1],
                tex, true, true, false, true
            };
            world__push_tri(w, t);
        }

        free(qpoly); free(wpoly); free(uvpoly);
    }

    if(ground_y > 1e20f) ground_y = 0.0f;
    (void)ground_y;

    const float eps = 0.08f;
    for(size_t fi=0; fi<bsp.face_count; ++fi){
        const Q1Face* f = &bsp.faces[fi];
        if(f->numedges < 3) continue;
        if(f->texinfo < 0 || (size_t)f->texinfo >= bsp.texinfo_count) continue;
        const Q1Texinfo* ti = &bsp.texinfo[f->texinfo];

        const char* texname = "";
        if(ti->miptex >= 0 && (size_t)ti->miptex < bsp.miptex_count){
            texname = bsp.miptex[ti->miptex].name;
        }

        const int n = f->numedges;
        if(f->firstedge < 0 || (size_t)(f->firstedge + n) > bsp.surfedge_count) continue;

        Vec3* poly = (Vec3*)malloc((size_t)n * sizeof(Vec3));
        if(!poly) continue;

        float min_y = 1e30f;
        float max_y = -1e30f;
        for(int i=0;i<n;i++){
            int se = bsp.surfedges[f->firstedge + i];
            int ei = se;
            int vidx = -1;
            if(ei >= 0){
                if((size_t)ei < bsp.edge_count) vidx = (int)bsp.edges[(size_t)ei*2 + 0];
            }else{
                ei = -ei;
                if((size_t)ei < bsp.edge_count) vidx = (int)bsp.edges[(size_t)ei*2 + 1];
            }
            if(vidx < 0 || (size_t)vidx >= bsp.vert_count) poly[i] = v3(0,0,0);
            else poly[i] = q_to_world(bsp.verts[vidx]);
            if(poly[i].y < min_y) min_y = poly[i].y;
            if(poly[i].y > max_y) max_y = poly[i].y;
        }

        Vec3 e1 = v3_sub(poly[1], poly[0]);
        Vec3 e2 = v3_sub(poly[2], poly[0]);
        Vec3 nrm = v3_norm(v3_cross(e1, e2));

        SurfaceTag tag = surface_tag_from_face(texname, nrm);

        if(tag == SURF_TAG_FLOOR || tag == SURF_TAG_FLOOR2 || tag == SURF_TAG_FLOOR3 || tag == SURF_TAG_FLOOR4 || tag == SURF_TAG_FLOOR5 || tag == SURF_TAG_FLOOR6 || tag == SURF_TAG_FLOOR7 || tag == SURF_TAG_CEILING || tag == SURF_TAG_CEILING2 || tag == SURF_TAG_CEILING3 || tag == SURF_TAG_CEILING4 || tag == SURF_TAG_CEILING5 || tag == SURF_TAG_CEILING6 || tag == SURF_TAG_CEILING7){
            free(poly);
            continue;
        }

        if(fabsf(nrm.y) >= 0.35f){
            free(poly);
            continue;
        }

        for(int i=0;i<n;i++){
            Vec3 a = poly[i];
            Vec3 b = poly[(i+1)%n];
            if(fabsf(a.y - min_y) < eps && fabsf(b.y - min_y) < eps){
                world__push_wall(w, v2(a.x, a.z), v2(b.x, b.z), min_y, max_y);
            }
        }

        free(poly);
    }

    q1bsp_free(&bsp);

    return w->tri_count > 0;
}

// Kept for potential future use; silence -Wunused-function.
static int __attribute__((unused)) str_ieq_local(const char* a, const char* b){
    while(*a && *b){
        char ca = (char)tolower((unsigned char)*a++);
        char cb = (char)tolower((unsigned char)*b++);
        if(ca != cb) return 0;
    }
    return *a==0 && *b==0;
}
static inline Vec3 obj_to_world(Vec3 p){
    return p;
}

static void str_trim_inplace(char* s){
    if(!s) return;
    size_t n = strlen(s);
    while(n && (s[n-1]=='\n' || s[n-1]=='\r' || is_ws(s[n-1]))) s[--n] = 0;
    size_t i = 0;
    while(s[i] && is_ws(s[i])) i++;
    if(i) memmove(s, s+i, strlen(s+i)+1);
}

static int parse_face_index_obj(const char* s, int* out_v, int* out_vt){

    int v = 0, vt = 0;
    const char* p = s;
    v = (int)strtol(p, (char**)&p, 10);
    if(*p == '/'){
        p++;
        if(*p != '/'){
            vt = (int)strtol(p, (char**)&p, 10);
        }
        if(*p == '/'){
            p++;
            strtol(p, (char**)&p, 10);
        }
    }
    *out_v = v;
    *out_vt = vt;
    return 1;
}

typedef struct {
    Tri3D tri;
    SurfaceTag tag;
    int is_destination;
    int is_secret;
} ObjTempTri;

static void obj_push_temp(ObjTempTri** arr, size_t* cnt, ObjTempTri v){
    *arr = (ObjTempTri*)realloc(*arr, (*cnt + 1) * sizeof(ObjTempTri));
    (*arr)[(*cnt)++] = v;
}
static Vec3 tri_normal(const Tri3D* t);

bool world_load_obj_map(World* w, const char* obj_path,
                        const Texture* wall, const Texture* wall2, const Texture* wall3, const Texture* wall4, const Texture* wall5, const Texture* wall6, const Texture* wall7,
                        const Texture* floor, const Texture* floor2, const Texture* floor3, const Texture* floor4, const Texture* floor5, const Texture* floor6, const Texture* floor7,
                        const Texture* ceil, const Texture* ceil2, const Texture* ceil3, const Texture* ceil4, const Texture* ceil5, const Texture* ceil6, const Texture* ceil7,
                        const Texture* stair, const Texture* door,
                        const Texture* door_tex, const Texture* destination_tex, const Texture* switch_tex)
{
    if(!w || !obj_path) return false;

    world_free(w);
    *w = (World){0};
    w->ambient = 0.25f;

    w->tex_wall  = wall;
    w->tex_wall2 = wall2;
    w->tex_floor = floor;
    w->tex_floor2 = floor2;
    w->tex_ceil  = ceil;
    w->tex_ceil2 = ceil2;
    w->tex_stair = stair;
    w->tex_door  = door_tex;
    w->tex_destination = destination_tex;

    FILE* f = fopen(obj_path, "rb");
    if(!f) return false;

    Vec3* pos = NULL; size_t pos_count = 0;
    Vec2* uv  = NULL; size_t uv_count  = 0;

    Vec3 bbmin = v3( 1e30f, 1e30f, 1e30f);
    Vec3 bbmax = v3(-1e30f,-1e30f,-1e30f);

    char cur_mtl[128] = {0};
    char cur_grp[128] = {0};

int cur_marker_kind = 0; // 0 none, 1 player spawn, 2 enemy1 spawn, 3 door1, 4 door2, 5 destination, 6 shells, 7 armor, 8 medkit, 9 enemy_dog, 10 secret, 11 switch, 12 switch_door, 13 plasmagun_item, 14 plasmaball, 15 mp_spawn1, 16 mp_spawn2
char cur_marker_name[128] = {0};

bool mark_bb_valid = false;
Vec3 mark_bbmin = v3( 1e30f, 1e30f, 1e30f);
Vec3 mark_bbmax = v3(-1e30f,-1e30f,-1e30f);
bool mark_point_valid = false;
Vec3 mark_point = {0};


    ObjTempTri* temp = NULL;
    size_t temp_count = 0;

    // Door-local triangle collection for the current door object.
    ObjTempTri* door_temp = NULL;
    size_t door_temp_count = 0;

    char line[1024];
    while(fgets(line, sizeof(line), f)){
        str_trim_inplace(line);
        if(line[0] == 0 || line[0] == '#') continue;

        if(strncmp(line, "v ", 2) == 0){
            Vec3 pb = {0};
            if(sscanf(line+2, "%f %f %f", &pb.x, &pb.y, &pb.z) == 3){
                Vec3 pe = obj_to_world(pb);
                pos = (Vec3*)realloc(pos, (pos_count + 1) * sizeof(Vec3));
                pos[pos_count++] = pe;
                if(pe.x < bbmin.x) bbmin.x = pe.x;
                if(pe.y < bbmin.y) bbmin.y = pe.y;
                if(pe.z < bbmin.z) bbmin.z = pe.z;
                if(pe.x > bbmax.x) bbmax.x = pe.x;
                if(pe.y > bbmax.y) bbmax.y = pe.y;
                if(pe.z > bbmax.z) bbmax.z = pe.z;
            }
        }else if(strncmp(line, "vt ", 3) == 0){
            Vec2 t2 = {0};
            if(sscanf(line+3, "%f %f", &t2.x, &t2.y) >= 2){
                uv = (Vec2*)realloc(uv, (uv_count + 1) * sizeof(Vec2));
                uv[uv_count++] = t2;
            }
        }else if(strncmp(line, "usemtl", 6) == 0 && is_ws(line[6])){
            char name[127] = {0};
            sscanf(line+6, "%127s", name);
            strncpy(cur_mtl, name, sizeof(cur_mtl)-1);
        
}else if((strncmp(line, "g ", 2) == 0) || (strncmp(line, "o ", 2) == 0)){
    // Finalize any active marker object before switching groups.
    if(cur_marker_kind != 0){
        Vec3 mpos = v3(0,0,0);
        bool mvalid = false;

        if(mark_point_valid){
            mpos = mark_point;
            mvalid = true;
        }else if(mark_bb_valid){
            mpos = v3_mul(v3_add(mark_bbmin, mark_bbmax), 0.5f);
            mvalid = true;
        }

        if(mvalid){
            if(cur_marker_kind == 1){
                // Player spawn: only take the first spawn marker encountered.
                if(!w->has_spawn){
                    w->has_spawn = true;
                    w->spawn_pos = mpos;
                }
            }else if(cur_marker_kind == 15){
                w->has_mp_spawn1 = true;
                w->mp_spawn1_pos = mpos;
            }else if(cur_marker_kind == 16){
                w->has_mp_spawn2 = true;
                w->mp_spawn2_pos = mpos;
            }else if(cur_marker_kind == 2 || cur_marker_kind == 5 || cur_marker_kind == 6 || cur_marker_kind == 7 || cur_marker_kind == 8 || cur_marker_kind == 9 || cur_marker_kind == 10 || cur_marker_kind == 11 || cur_marker_kind == 13 || cur_marker_kind == 14){
                // Enemy spawn / destination / pickups / secret / switch markers.
                world__push_marker(w, cur_marker_name, mpos);
            }else if(cur_marker_kind == 3 || cur_marker_kind == 4 || cur_marker_kind == 12){
                // Door: build a local-space mesh from the collected triangles.
                if(door_temp_count > 0){
                    Door* d = world_alloc_door(w);
                    if(d){
                        strncpy(d->name, cur_marker_name, sizeof(d->name)-1);
                        d->name[sizeof(d->name)-1] = 0;

                        d->closed_pos = mpos;
                        d->pos = mpos;
                        d->yaw = 0.0f;

                        d->mesh = (Mesh*)calloc(1, sizeof(Mesh));
                        if(d->mesh){
                            // Convert collected tris into a local mesh.
                            Vec3 bbmin_l = v3( 1e30f, 1e30f, 1e30f);
                            Vec3 bbmax_l = v3(-1e30f,-1e30f,-1e30f);

                            for(size_t ti=0; ti<door_temp_count; ++ti){
                                Tri3D t = door_temp[ti].tri;

                                Vec3 e1 = v3_sub(t.p1, t.p0);
                                Vec3 e2 = v3_sub(t.p2, t.p0);
                                Vec3 nrm = v3_norm(v3_cross(e1, e2));

                                SurfaceTag tag = door_temp[ti].tag;
                                if(tag == SURF_TAG_OTHER){
                                    tag = surface_tag_from_face("", nrm);
                                }

                                // Ensure winding consistent for ceilings/floors.
                                if((tag == SURF_TAG_FLOOR || tag == SURF_TAG_FLOOR2 || tag == SURF_TAG_FLOOR3 || tag == SURF_TAG_FLOOR4 || tag == SURF_TAG_FLOOR5 || tag == SURF_TAG_FLOOR6 || tag == SURF_TAG_FLOOR7 || tag == SURF_TAG_STAIRS) && nrm.y < 0.0f){
                                    tri_flip_winding(&t);
                                    e1 = v3_sub(t.p1, t.p0);
                                    e2 = v3_sub(t.p2, t.p0);
                                    nrm = v3_norm(v3_cross(e1, e2));
                                }else if((tag == SURF_TAG_CEILING || tag == SURF_TAG_CEILING2 || tag == SURF_TAG_CEILING3 || tag == SURF_TAG_CEILING4 || tag == SURF_TAG_CEILING5 || tag == SURF_TAG_CEILING6 || tag == SURF_TAG_CEILING7) && nrm.y > 0.0f){
                                    tri_flip_winding(&t);
                                    e1 = v3_sub(t.p1, t.p0);
                                    e2 = v3_sub(t.p2, t.p0);
                                    nrm = v3_norm(v3_cross(e1, e2));
                                }

                                gen_tiled_uv_for_tri(&t, tag, &t.uv0, &t.uv1, &t.uv2);
                                t.tex = ((cur_marker_kind == 12) && wall7) ? wall7 : (door ? door : pick_tex_from_tag(tag, wall, wall2, wall3, wall4, wall5, wall6, wall7, floor, floor2, floor3, floor4, floor5, floor6, floor7, ceil, ceil2, ceil3, ceil4, ceil5, ceil6, ceil7, stair));
                                if(!t.tex) t.tex = wall;
                                t.wrap = true;
                                t.ztest = true;

                                // Convert to local space around the door origin.
                                t.p0 = v3_sub(t.p0, mpos);
                                t.p1 = v3_sub(t.p1, mpos);
                                t.p2 = v3_sub(t.p2, mpos);

                                // Push into mesh.
                                Mesh* mm = d->mesh;
                                mm->tris = (Tri3D*)realloc(mm->tris, (mm->tri_count + 1) * sizeof(Tri3D));
                                mm->tris[mm->tri_count++] = t;

                                Vec3 ps[3] = {t.p0, t.p1, t.p2};
                                for(int k=0;k<3;k++){
                                    Vec3 p = ps[k];
                                    if(p.x < bbmin_l.x) bbmin_l.x = p.x;
                                    if(p.y < bbmin_l.y) bbmin_l.y = p.y;
                                    if(p.z < bbmin_l.z) bbmin_l.z = p.z;
                                    if(p.x > bbmax_l.x) bbmax_l.x = p.x;
                                    if(p.y > bbmax_l.y) bbmax_l.y = p.y;
                                    if(p.z > bbmax_l.z) bbmax_l.z = p.z;
                                }
                            }

                            d->bbox_min = bbmin_l;
                            d->bbox_max = bbmax_l;

                            // Slide axis is global X for door1/door2.
                            d->slide_local_dir = v3(1,0,0);
                            d->slide_dist = (bbmax_l.x - bbmin_l.x) + 0.10f;

                            float sign = (cur_marker_kind == 3) ? -1.0f : 1.0f;
                            d->open_pos = v3_add(d->closed_pos, v3(sign * d->slide_dist, 0, 0));

                            d->t = 0.0f;
                            d->dir = 0;
                            d->auto_close_timer = 0.0f;
                            d->locked = (cur_marker_kind == 12) ? 1 : 0;
                        }
                    }
                }
                free(door_temp);
                door_temp = NULL;
                door_temp_count = 0;
            }
        }
    }

    char name[127] = {0};
    sscanf(line+2, "%127s", name);
    strncpy(cur_grp, name, sizeof(cur_grp)-1);
    cur_grp[sizeof(cur_grp)-1] = 0;

    // Start new marker state.
    cur_marker_kind = 0;

    // Reset per-object door temp list.
    free(door_temp);
    door_temp = NULL;
    door_temp_count = 0;
    cur_marker_name[0] = 0;
    mark_bb_valid = false;
    mark_bbmin = v3( 1e30f, 1e30f, 1e30f);
    mark_bbmax = v3(-1e30f,-1e30f,-1e30f);
    mark_point_valid = false;
    mark_point = v3(0,0,0);

    if(cur_grp[0]){
        if(is_player1_respawn_name(cur_grp)){
            cur_marker_kind = 15;
        }else if(is_player2_respawn_name(cur_grp)){
            cur_marker_kind = 16;
        }else if(is_player_spawn_name(cur_grp)){
            cur_marker_kind = 1;
        }else if(is_enemy1_spawn_name(cur_grp)){
            cur_marker_kind = 2;
        }else if(is_enemy_dog_spawn_name(cur_grp)){
            cur_marker_kind = 9;
        }else if(is_door1_name(cur_grp)){
            cur_marker_kind = 3;
        }else if(is_door2_name(cur_grp)){
            cur_marker_kind = 4;
        }else if(is_destination_name(cur_grp)){
            cur_marker_kind = 5;
        }else if(is_shells_name(cur_grp)){
            cur_marker_kind = 6;
        }else if(is_armor_name(cur_grp)){
            cur_marker_kind = 7;
        }else if(is_medkit_name(cur_grp)){
            cur_marker_kind = 8;
        }else if(is_secret_name(cur_grp)){
            cur_marker_kind = 10;
        }else if(is_plasmagun_item_name(cur_grp)){
            cur_marker_kind = 13;
        }else if(is_plasmaball_name(cur_grp)){
            cur_marker_kind = 14;
        }else if(is_switch_door_name(cur_grp)){
            cur_marker_kind = 12;
        }else if(is_switch_name(cur_grp)){
            cur_marker_kind = 11;
        }
        if(cur_marker_kind != 0){
            strncpy(cur_marker_name, cur_grp, sizeof(cur_marker_name)-1);
            cur_marker_name[sizeof(cur_marker_name)-1] = 0;
        }
    }
}else if(strncmp(line, "p ", 2) == 0){
    // Point elements (common when exporting empties/points). Use the first point vertex as marker origin.
    if(cur_marker_kind != 0){
        const char* p = line + 2;
        while(*p && is_ws(*p)) ++p;
        int vidx = (int)strtol(p, NULL, 10);
        if(vidx < 0) vidx = (int)pos_count + vidx + 1;
        vidx--;
        if(vidx >= 0 && (size_t)vidx < pos_count){
            mark_point = pos[vidx];
            mark_point_valid = true;
        }
    }
}else if(strncmp(line, "f ", 2) == 0){

	            // Marker groups (spawn points, etc.) must not
	            // contribute renderable / collidable geometry.
	            // However, they still need a position: we compute a marker AABB while
	            // parsing faces and then discard the triangles.

            char* ptr = line + 2;
            char* tok[32];
            int tokc = 0;
            while(*ptr && tokc < 32){
                while(*ptr && is_ws(*ptr)) ptr++;
                if(!*ptr) break;
                tok[tokc++] = ptr;
                while(*ptr && !is_ws(*ptr)) ptr++;
                if(*ptr){ *ptr = 0; ptr++; }
            }
            if(tokc < 3) continue;

            int vi[32] = {0};
            int vti[32] = {0};
            for(int i=0;i<tokc;i++){
                parse_face_index_obj(tok[i], &vi[i], &vti[i]);
                if(vi[i] < 0) vi[i] = (int)pos_count + vi[i] + 1;
                if(vti[i] < 0) vti[i] = (int)uv_count + vti[i] + 1;
                vi[i]--; vti[i]--;
                if(vi[i] < 0 || (size_t)vi[i] >= pos_count) vi[i] = -1;
                if(vti[i] < 0 || (size_t)vti[i] >= uv_count) vti[i] = -1;
            }

            SurfaceTag base_tag = SURF_TAG_OTHER;
            if(cur_mtl[0]) base_tag = surface_tag_from_texname(cur_mtl);
            if(base_tag == SURF_TAG_OTHER && cur_grp[0]) base_tag = surface_tag_from_texname(cur_grp);

            for(int i=1; i<tokc-1; ++i){
                int i0 = 0, i1 = i, i2 = i+1;
                if(vi[i0] < 0 || vi[i1] < 0 || vi[i2] < 0) continue;

                Vec3 p0 = pos[vi[i0]];
                Vec3 p1 = pos[vi[i1]];
                Vec3 p2 = pos[vi[i2]];
                Vec2 t0 = (vti[i0] >= 0) ? uv[vti[i0]] : v2(0,0);
                Vec2 t1 = (vti[i1] >= 0) ? uv[vti[i1]] : v2(0,0);
                Vec2 t2 = (vti[i2] >= 0) ? uv[vti[i2]] : v2(0,0);

                Tri3D tri = (Tri3D){ p0,p1,p2, t0,t1,t2, NULL, true, true, false, true };

 
if(cur_marker_kind != 0){
    // Update marker bounds (used as a fallback if no point marker exists).
    Vec3 ps[3] = {p0,p1,p2};
    for(int k=0;k<3;k++){
        Vec3 p = ps[k];
        if(p.x < mark_bbmin.x) mark_bbmin.x = p.x;
        if(p.y < mark_bbmin.y) mark_bbmin.y = p.y;
        if(p.z < mark_bbmin.z) mark_bbmin.z = p.z;
        if(p.x > mark_bbmax.x) mark_bbmax.x = p.x;
        if(p.y > mark_bbmax.y) mark_bbmax.y = p.y;
        if(p.z > mark_bbmax.z) mark_bbmax.z = p.z;
    }
    mark_bb_valid = true;

    // Doors keep their geometry separately; destination keeps geometry in the static world
    // and also acts as a completion marker.
    if(cur_marker_kind == 3 || cur_marker_kind == 4 || cur_marker_kind == 12){
        obj_push_temp(&door_temp, &door_temp_count, (ObjTempTri){ tri, base_tag, 0, 0 });
        continue; // do not include door geometry in the static world
    }else if(cur_marker_kind == 5){
        obj_push_temp(&temp, &temp_count, (ObjTempTri){ tri, base_tag, 1, 0 });
        continue;
    }else if(cur_marker_kind == 10){
        // Secret markers should not leave visible or collidable world geometry behind.
        // We only keep their authored bounds/point so gameplay can detect contact and
        // show the secret notification when the player reaches the marker position.
        continue;
    }else if(cur_marker_kind == 11){
        tri.tex = switch_tex ? switch_tex : (wall7 ? wall7 : wall);
        tri.wrap = true;
        tri.ztest = true;
        obj_push_temp(&temp, &temp_count, (ObjTempTri){ tri, SURF_TAG_OTHER, 0, 0 });
        continue;
    }
    continue; // non-render marker geometry is ignored
}

                obj_push_temp(&temp, &temp_count, (ObjTempTri){ tri, base_tag, (cur_marker_kind == 5) ? 1 : 0, 0 });
            }
        }
    }

// Finalize last marker object if the file ended while it was active.
if(cur_marker_kind != 0){
    Vec3 mpos = v3(0,0,0);
    bool mvalid = false;

    if(mark_point_valid){
        mpos = mark_point;
        mvalid = true;
    }else if(mark_bb_valid){
        mpos = v3_mul(v3_add(mark_bbmin, mark_bbmax), 0.5f);
        mvalid = true;
    }

    if(mvalid){
        if(cur_marker_kind == 1){
            if(!w->has_spawn){
                w->has_spawn = true;
                w->spawn_pos = mpos;
            }
        }else if(cur_marker_kind == 15){
            w->has_mp_spawn1 = true;
            w->mp_spawn1_pos = mpos;
        }else if(cur_marker_kind == 16){
            w->has_mp_spawn2 = true;
            w->mp_spawn2_pos = mpos;
        }else if(cur_marker_kind == 2 || cur_marker_kind == 5 || cur_marker_kind == 6 || cur_marker_kind == 7 || cur_marker_kind == 8 || cur_marker_kind == 9 || cur_marker_kind == 10 || cur_marker_kind == 11 || cur_marker_kind == 13 || cur_marker_kind == 14){
            world__push_marker(w, cur_marker_name, mpos);
        }
    }
}

    fclose(f);
    free(pos);
    free(uv);

    if(temp_count == 0){
        free(temp);
        return false;
    }

    (void)bbmin; (void)bbmax;

    add_light(w, v3(0,2,0), 1.0f);

    for(size_t i=0; i<temp_count; ++i){
        Tri3D t = temp[i].tri;

        Vec3 e1 = v3_sub(t.p1, t.p0);
        Vec3 e2 = v3_sub(t.p2, t.p0);
        Vec3 nrm = v3_norm(v3_cross(e1, e2));

        SurfaceTag tag = temp[i].tag;
        if(tag == SURF_TAG_OTHER){

            tag = surface_tag_from_face("", nrm);
        }

        if((tag == SURF_TAG_FLOOR || tag == SURF_TAG_FLOOR2 || tag == SURF_TAG_FLOOR3 || tag == SURF_TAG_FLOOR4 || tag == SURF_TAG_FLOOR5 || tag == SURF_TAG_FLOOR6 || tag == SURF_TAG_FLOOR7 || tag == SURF_TAG_STAIRS) && nrm.y < 0.0f){
            tri_flip_winding(&t);

            e1 = v3_sub(t.p1, t.p0);
            e2 = v3_sub(t.p2, t.p0);
            nrm = v3_norm(v3_cross(e1, e2));
        }else if((tag == SURF_TAG_CEILING || tag == SURF_TAG_CEILING2 || tag == SURF_TAG_CEILING3 || tag == SURF_TAG_CEILING4 || tag == SURF_TAG_CEILING5 || tag == SURF_TAG_CEILING6 || tag == SURF_TAG_CEILING7) && nrm.y > 0.0f){
            tri_flip_winding(&t);
            e1 = v3_sub(t.p1, t.p0);
            e2 = v3_sub(t.p2, t.p0);
            nrm = v3_norm(v3_cross(e1, e2));
        }

        gen_tiled_uv_for_tri(&t, tag, &t.uv0, &t.uv1, &t.uv2);

        if(temp[i].is_destination && destination_tex){
            t.tex = destination_tex;
        }else{
            t.tex = pick_tex_from_tag(tag, wall, wall2, wall3, wall4, wall5, wall6, wall7, floor, floor2, floor3, floor4, floor5, floor6, floor7, ceil, ceil2, ceil3, ceil4, ceil5, ceil6, ceil7, stair);
        }
        if(!t.tex) t.tex = wall;
        t.wrap = true;
        t.ztest = true;
        if(temp[i].is_secret){
            t.key_black = true;
            t.collidable = false;
        }
        world__push_tri(w, t);
    }

    world__rebuild_walls_from_tris(w);
    world__build_collision_meshes(w);
    world__optimize_wall_hulls(w);
    (void)world__bsp_build(w);
    world__rebuild_dynamic_lists(w);
    // Build spatial grid for fast collision/raycast broadphase.
    (void)world__grid_build(w, WORLD_TRI_GRID_CELL);
    free(temp);
    return w->tri_count > 0;
}

void world_free(World* w){
    if(!w) return;

    for(int i=0; i<1000; ++i){
        if(w->room_tex_loaded[i]){
            tex_free(&w->room_textures[i]);
            w->room_tex_loaded[i] = 0;
        }
    }
    free(w->tris); w->tris = NULL; w->tri_count = 0; w->tri_cap = 0;
    world__grid_free(w);
    world__bsp_free(w);
    free(w->walls); w->walls = NULL; w->wall_count = 0; w->wall_cap = 0;
    free(w->floor_tri_indices); w->floor_tri_indices = NULL; w->floor_tri_count = 0;
    free(w->ceil_tri_indices);  w->ceil_tri_indices  = NULL; w->ceil_tri_count  = 0;
    free(w->markers); w->markers = NULL; w->marker_count = 0; w->marker_cap = 0;

    if(w->doors){
        for(size_t i=0; i<w->door_count; ++i){
            Door* d = &w->doors[i];
            if(d->mesh){
                mesh_free(d->mesh);
                free(d->mesh);
                d->mesh = NULL;
            }
        }
    }
    free(w->doors); w->doors = NULL; w->door_count = 0; w->door_cap = 0;
    free(w->dynamic_door_indices); w->dynamic_door_indices = NULL; w->dynamic_door_count = 0; w->dynamic_door_cap = 0;

    free(w->lights); w->lights = NULL; w->light_count = 0;
    w->has_spawn = false;
    w->bounds_valid = false;
    w->bounds_min = v3(0,0,0);
    w->bounds_max = v3(0,0,0);
}

Door* world_alloc_door(World* w){
    if(!w) return NULL;
    if(w->door_count + 1 > w->door_cap){
        size_t nc = w->door_cap ? (w->door_cap * 2) : 8;
        Door* nd = (Door*)realloc(w->doors, nc * sizeof(Door));
        if(!nd) return NULL;
        w->doors = nd;
        w->door_cap = nc;
    }
    Door* d = &w->doors[w->door_count++];
    memset(d, 0, sizeof(*d));
    d->t = 0.0f;
    d->dir = 0;
    return d;
}

static inline Vec2 rot2(Vec2 p, float ang){
    float c = cosf(ang), s = sinf(ang);
    return v2(p.x * c - p.y * s, p.x * s + p.y * c);
}

static bool collide_circle_aabb2(Vec2* p, float r, float minx, float maxx, float minz, float maxz){
    float cx = clampf(p->x, minx, maxx);
    float cz = clampf(p->y, minz, maxz);
    float dx = p->x - cx;
    float dz = p->y - cz;
    float d2 = dx*dx + dz*dz;
    float r2 = r*r;
    if(d2 >= r2) return false;

    if(d2 > 1e-10f){
        float d = sqrtf(d2);
        float push = (r - d);
        p->x += dx * (push / d);
        p->y += dz * (push / d);
        return true;
    }

    // Center is inside the rectangle: push out through the least penetration side.
    float left = (p->x - minx);
    float right = (maxx - p->x);
    float down = (p->y - minz);
    float up = (maxz - p->y);
    float m = left; int side = 0;
    if(right < m){ m = right; side = 1; }
    if(down  < m){ m = down;  side = 2; }
    if(up    < m){ m = up;    side = 3; }
    switch(side){
        case 0: p->x = minx - r; break;
        case 1: p->x = maxx + r; break;
        case 2: p->y = minz - r; break;
        case 3: p->y = maxz + r; break;
    }
    return true;
}

void world_doors_update(World* w, float dt){
    const float DOOR_AUTO_CLOSE_SECS = 2.0f;

    if(!w || !w->doors) return;
    const float speed = 1.25f; // seconds^-1
    for(size_t i=0; i<w->door_count; ++i){
        Door* d = &w->doors[i];
        if(!d->mesh) continue;
        if(d->dir != 0){
            // While moving, don't count down the auto-close timer.
            d->auto_close_timer = 0.0f;
            d->t += (float)d->dir * speed * dt;
            if(d->t <= 0.0f){ d->t = 0.0f; d->dir = 0; }
            if(d->t >= 1.0f){ d->t = 1.0f; d->dir = 0; d->auto_close_timer = DOOR_AUTO_CLOSE_SECS; }
        }

        if(d->dir == 0 && d->t >= 0.999f && d->auto_close_timer > 0.0f){
            d->auto_close_timer -= dt;
            if(d->auto_close_timer <= 0.0f){
                d->auto_close_timer = 0.0f;
                d->dir = -1; // start closing
            }
        }
        d->pos = v3_add(d->closed_pos, v3_mul(v3_sub(d->open_pos, d->closed_pos), d->t));
    }
}

bool world_doors_try_toggle(World* w, Vec3 cam_pos, Vec3 cam_fwd){
    if(!w || !w->doors) return false;

    size_t best_i = (size_t)-1;
    float best_d2 = 1e30f;
    const float use_r = 2.0f;
    const float use_dot = 0.2f;

    Vec3 fwd = cam_fwd;
    fwd.y = 0.0f;
    if(v3_len(fwd) < 1e-6f) fwd = v3(1,0,0);
    fwd = v3_norm(fwd);

    uint32_t door_ids[128];
    int near_count = world_query_doors_aabb(w,
                                            cam_pos.x - use_r, cam_pos.x + use_r,
                                            cam_pos.z - use_r, cam_pos.z + use_r,
                                            door_ids, 128);
    for(int qi=0; qi<near_count; ++qi){
        const uint32_t idx = door_ids[qi];
        if(idx >= w->door_count) continue;
        Door* d = &w->doors[idx];
        if(!d->mesh || d->locked) continue;
        Vec3 to = v3_sub(d->pos, cam_pos);
        to.y = 0.0f;
        float d2 = v3_dot(to,to);
        if(d2 > use_r * use_r) continue;
        float L = sqrtf(d2);
        if(L > 1e-6f){
            Vec3 dir = v3_mul(to, 1.0f/L);
            if(v3_dot(dir, fwd) < use_dot) continue;
        }
        if(d2 < best_d2){ best_d2 = d2; best_i = (size_t)idx; }
    }
    if(best_i == (size_t)-1) return false;

    Door* d = &w->doors[best_i];
    d->auto_close_timer = 0.0f;

    if(d->t >= 0.999f){
        d->dir = -1;
    }else if(d->t <= 0.001f){
        d->dir = +1;
    }else{
        d->dir = -d->dir;
        if(d->dir == 0) d->dir = +1;
    }
    return true;
}

static bool world__use_target_visible(Vec3 cam_pos, Vec3 cam_fwd, Vec3 target, float use_r, float use_dot){
    Vec3 to = v3_sub(target, cam_pos);
    to.y = 0.0f;
    float d2 = v3_dot(to, to);
    if(d2 > use_r * use_r) return false;
    Vec3 fwd = cam_fwd;
    fwd.y = 0.0f;
    if(v3_len(fwd) < 1e-6f) fwd = v3(1,0,0);
    fwd = v3_norm(fwd);
    float L = sqrtf(d2);
    if(L > 1e-6f){
        Vec3 dir = v3_mul(to, 1.0f/L);
        if(v3_dot(dir, fwd) < use_dot) return false;
    }
    return true;
}


int world_enable_all_switches(World* w){
    if(!w || !w->doors) return 0;
    int changed = 0;
    for(size_t i=0; i<w->door_count; ++i){
        Door* d = &w->doors[i];
        if(!d->mesh) continue;
        if(!is_switch_door_name(d->name)) continue;
        d->locked = 0;
        d->auto_close_timer = 0.0f;
        if(d->t <= 0.001f){
            d->dir = +1;
            changed++;
        }else if(d->t < 0.999f){
            if(d->dir == 0) d->dir = +1;
            changed++;
        }else{
            changed++;
        }
    }
    return changed;
}

bool world_add_runtime_marker(World* w, const char* name, Vec3 pos, Vec3 scale, Vec3 forward){
    if(!w || !name || !name[0]) return false;
    if(w->marker_count + 1 > w->marker_cap){
        size_t nc = w->marker_cap ? (w->marker_cap * 2) : 32;
        if(nc < w->marker_count + 1) nc = w->marker_count + 1;
        WorldMarker* nm = (WorldMarker*)realloc(w->markers, nc * sizeof(WorldMarker));
        if(!nm) return false;
        w->markers = nm;
        w->marker_cap = nc;
    }
    WorldMarker* m = &w->markers[w->marker_count++];
    memset(m, 0, sizeof(*m));
    strncpy(m->name, name, sizeof(m->name) - 1);
    m->name[sizeof(m->name) - 1] = 0;
    m->pos = pos;
    m->scale = scale;
    m->forward = forward;
    return true;
}

bool world_switch_near(const World* w, Vec3 cam_pos, Vec3 cam_fwd){
    if(!w || !w->markers) return false;
    const float use_r = 1.8f;
    const float use_dot = 0.05f;
    for(size_t i=0; i<w->marker_count; ++i){
        const WorldMarker* m = &w->markers[i];
        if(!is_switch_name(m->name)) continue;
        if(world__use_target_visible(cam_pos, cam_fwd, m->pos, use_r, use_dot)) return true;
    }
    return false;
}

bool world_locked_switch_door_near(const World* w, Vec3 cam_pos, Vec3 cam_fwd){
    if(!w || !w->doors) return false;
    const float use_r = 2.0f;
    const float use_dot = 0.15f;
    for(size_t i=0; i<w->door_count; ++i){
        const Door* d = &w->doors[i];
        if(!d->mesh || !d->locked) continue;
        if(!is_switch_door_name(d->name)) continue;
        if(world__use_target_visible(cam_pos, cam_fwd, d->pos, use_r, use_dot)) return true;
    }
    return false;
}

bool world_switch_try_activate(World* w, Vec3 cam_pos, Vec3 cam_fwd){
    if(!w || !w->markers || !w->doors) return false;
    const float use_r = 1.8f;
    const float use_dot = 0.05f;
    size_t best_i = (size_t)-1;
    float best_d2 = 1e30f;
    for(size_t i=0; i<w->marker_count; ++i){
        const WorldMarker* m = &w->markers[i];
        if(!is_switch_name(m->name)) continue;
        if(!world__use_target_visible(cam_pos, cam_fwd, m->pos, use_r, use_dot)) continue;
        Vec3 to = v3_sub(m->pos, cam_pos);
        to.y = 0.0f;
        float d2 = v3_dot(to, to);
        if(d2 < best_d2){ best_d2 = d2; best_i = i; }
    }
    if(best_i == (size_t)-1) return false;

    bool any = false;
    for(size_t i=0; i<w->door_count; ++i){
        Door* d = &w->doors[i];
        if(!d->mesh) continue;
        if(!is_switch_door_name(d->name)) continue;
        d->locked = 0;
        d->auto_close_timer = 0.0f;
        if(d->t <= 0.001f){
            d->dir = +1;
            any = true;
        }else if(d->t < 0.999f){
            if(d->dir == 0) d->dir = +1;
            any = true;
        }
    }
    return any;
}

static void world__bsp_query_tris_aabb(const World* w, uint32_t node_idx,
                                       float minx, float maxx, float minz, float maxz,
                                       uint32_t* out_count){
    if(!w || !w->bsp_nodes || node_idx >= w->bsp_node_count || !out_count) return;
    const WorldBspNode* n = &w->bsp_nodes[node_idx];
    if(!aabb_overlap_xz(minx,maxx,minz,maxz, n->bounds_min.x,n->bounds_max.x,n->bounds_min.z,n->bounds_max.z)) return;
    if(n->is_leaf || (n->front < 0 && n->back < 0)){
        World* mw = (World*)w;
        for(uint32_t it=n->start; it<n->start+n->count; ++it){
            const uint32_t ti = w->bsp_tri_indices[it];
            if(world__grid_mark(mw, ti)) (*out_count)++;
        }
        return;
    }
    if(n->front >= 0) world__bsp_query_tris_aabb(w, (uint32_t)n->front, minx,maxx,minz,maxz, out_count);
    if(n->back  >= 0) world__bsp_query_tris_aabb(w, (uint32_t)n->back , minx,maxx,minz,maxz, out_count);
}

static void world__bsp_query_walls_aabb(const World* w, uint32_t node_idx,
                                        float minx, float maxx, float minz, float maxz,
                                        uint32_t* out_count){
    if(!w || !w->bsp_nodes || node_idx >= w->bsp_node_count || !out_count) return;
    const WorldBspNode* n = &w->bsp_nodes[node_idx];
    if(!aabb_overlap_xz(minx,maxx,minz,maxz, n->bounds_min.x,n->bounds_max.x,n->bounds_min.z,n->bounds_max.z)) return;
    if(n->is_leaf || (n->front < 0 && n->back < 0)){
        if(!w->wall_stamp || !w->bsp_wall_indices) return;
        World* mw = (World*)w;
        const uint32_t mark = mw->wall_stamp_counter;
        for(uint32_t i=0; i<n->wall_count; ++i){
            uint32_t wi = w->bsp_wall_indices[n->wall_start + i];
            if(wi >= w->wall_count) continue;
            if(mw->wall_stamp[wi] == mark) continue;
            mw->wall_stamp[wi] = mark;
            (*out_count)++;
        }
        return;
    }
    if(n->front >= 0) world__bsp_query_walls_aabb(w, (uint32_t)n->front, minx,maxx,minz,maxz, out_count);
    if(n->back  >= 0) world__bsp_query_walls_aabb(w, (uint32_t)n->back , minx,maxx,minz,maxz, out_count);
}

static void world__bsp_query_doors_aabb(const World* w, uint32_t node_idx,
                                        float minx, float maxx, float minz, float maxz,
                                        uint32_t* out_count){
    if(!w || !w->bsp_nodes || node_idx >= w->bsp_node_count || !out_count) return;
    const WorldBspNode* n = &w->bsp_nodes[node_idx];
    if(!aabb_overlap_xz(minx,maxx,minz,maxz, n->bounds_min.x,n->bounds_max.x,n->bounds_min.z,n->bounds_max.z)) return;
    if(n->is_leaf || (n->front < 0 && n->back < 0)){
        if(!w->door_stamp || !w->bsp_door_indices) return;
        World* mw = (World*)w;
        const uint32_t mark = mw->door_stamp_counter;
        for(uint32_t i=n->door_start; i<n->door_start + n->door_count && i<w->bsp_door_index_count; ++i){
            uint32_t di = w->bsp_door_indices[i];
            if(di >= w->door_count) continue;
            if(mw->door_stamp[di] == mark) continue;
            mw->door_stamp[di] = mark;
            (*out_count)++;
        }
        return;
    }
    if(n->front >= 0) world__bsp_query_doors_aabb(w, (uint32_t)n->front, minx,maxx,minz,maxz, out_count);
    if(n->back  >= 0) world__bsp_query_doors_aabb(w, (uint32_t)n->back , minx,maxx,minz,maxz, out_count);
}

static int world__bsp_query_leafs_aabb_rec(const World* w, uint32_t node_idx,
                                           float minx, float maxx, float minz, float maxz,
                                           int* out_leafs, int max_leafs, int count){
    if(!w || !w->bsp_nodes || node_idx >= w->bsp_node_count) return count;
    const WorldBspNode* n = &w->bsp_nodes[node_idx];
    if(!aabb_overlap_xz(minx,maxx,minz,maxz, n->bounds_min.x,n->bounds_max.x,n->bounds_min.z,n->bounds_max.z)) return count;
    if(n->is_leaf || (n->front < 0 && n->back < 0)){
        if(out_leafs && count < max_leafs) out_leafs[count] = (int)node_idx;
        return count + 1;
    }
    if(n->front >= 0) count = world__bsp_query_leafs_aabb_rec(w, (uint32_t)n->front, minx,maxx,minz,maxz, out_leafs, max_leafs, count);
    if(n->back  >= 0) count = world__bsp_query_leafs_aabb_rec(w, (uint32_t)n->back , minx,maxx,minz,maxz, out_leafs, max_leafs, count);
    return count;
}

int world_bsp_gather_leafs_aabb(const World* w, float minx, float maxx, float minz, float maxz, int* out_leafs, int max_leafs){
    if(!w || !w->bsp_nodes || w->bsp_node_count == 0 || max_leafs <= 0) return 0;
    return world__bsp_query_leafs_aabb_rec(w, w->bsp_root, minx, maxx, minz, maxz, out_leafs, max_leafs, 0);
}

int world_query_doors_aabb(const World* w, float minx, float maxx, float minz, float maxz, uint32_t* out_doors, int max_doors){
    if(!w || max_doors <= 0) return 0;
    if(w->bsp_nodes && w->bsp_door_indices && w->door_stamp && w->bsp_root < w->bsp_node_count){
        World* mw = (World*)w;
        const uint32_t mark = world__next_door_mark(mw);
        uint32_t count = 0;
        world__bsp_query_doors_aabb(w, w->bsp_root, minx, maxx, minz, maxz, &count);
        int out_count = 0;
        for(uint32_t i=0; i<(uint32_t)w->door_count && out_count < max_doors; ++i){
            if(mw->door_stamp[i] == mark) out_doors[out_count++] = i;
        }
        return out_count;
    }
    int out_count = 0;
    for(uint32_t di=0; di<(uint32_t)w->door_count && out_count < max_doors; ++di){
        const Door* d = &w->doors[di];
        float dx0 = d->pos.x + d->bbox_min.x;
        float dx1 = d->pos.x + d->bbox_max.x;
        float dz0 = d->pos.z + d->bbox_min.z;
        float dz1 = d->pos.z + d->bbox_max.z;
        if(!aabb_overlap_xz(minx,maxx,minz,maxz, dx0,dx1,dz0,dz1)) continue;
        out_doors[out_count++] = di;
    }
    return out_count;
}

static int world__bsp_leaf_at_point_rec(const World* w, uint32_t node_idx, float x, float z){
    if(!w || !w->bsp_nodes || node_idx >= w->bsp_node_count) return -1;
    const WorldBspNode* n = &w->bsp_nodes[node_idx];
    if(n->is_leaf || (n->front < 0 && n->back < 0)) return (int)node_idx;
    const float v = (n->axis == 0) ? x : z;
    if(v <= n->split){
        if(n->front >= 0) return world__bsp_leaf_at_point_rec(w, (uint32_t)n->front, x, z);
        if(n->back  >= 0) return world__bsp_leaf_at_point_rec(w, (uint32_t)n->back , x, z);
    }else{
        if(n->back  >= 0) return world__bsp_leaf_at_point_rec(w, (uint32_t)n->back , x, z);
        if(n->front >= 0) return world__bsp_leaf_at_point_rec(w, (uint32_t)n->front, x, z);
    }
    return (int)node_idx;
}

int world_bsp_leaf_at_point(const World* w, float x, float z){
    if(!w || !w->bsp_nodes || !w->bsp_tri_indices || w->bsp_node_count == 0 || w->bsp_root >= w->bsp_node_count) return -1;
    return world__bsp_leaf_at_point_rec(w, w->bsp_root, x, z);
}

bool world_bsp_leaf_near_point(const World* w, int leaf_idx, Vec3 p, float radius){
    if(!w || !w->bsp_nodes || leaf_idx < 0 || (uint32_t)leaf_idx >= w->bsp_node_count) return true;
    const WorldBspNode* n = &w->bsp_nodes[(uint32_t)leaf_idx];
    float dx = 0.0f;
    float dz = 0.0f;
    if(p.x < n->bounds_min.x) dx = n->bounds_min.x - p.x;
    else if(p.x > n->bounds_max.x) dx = p.x - n->bounds_max.x;
    if(p.z < n->bounds_min.z) dz = n->bounds_min.z - p.z;
    else if(p.z > n->bounds_max.z) dz = p.z - n->bounds_max.z;
    return (dx*dx + dz*dz) <= radius*radius;
}

bool world_bsp_leafs_near_each_other(const World* w, int leaf_a, int leaf_b, float radius){
    if(!w || !w->bsp_nodes || leaf_a < 0 || leaf_b < 0) return true;
    if((uint32_t)leaf_a >= w->bsp_node_count || (uint32_t)leaf_b >= w->bsp_node_count) return true;
    const WorldBspNode* a = &w->bsp_nodes[(uint32_t)leaf_a];
    const WorldBspNode* b = &w->bsp_nodes[(uint32_t)leaf_b];
    float dx = 0.0f;
    float dz = 0.0f;
    if(a->bounds_max.x < b->bounds_min.x) dx = b->bounds_min.x - a->bounds_max.x;
    else if(b->bounds_max.x < a->bounds_min.x) dx = a->bounds_min.x - b->bounds_max.x;
    if(a->bounds_max.z < b->bounds_min.z) dz = b->bounds_min.z - a->bounds_max.z;
    else if(b->bounds_max.z < a->bounds_min.z) dz = a->bounds_min.z - b->bounds_max.z;
    return (dx*dx + dz*dz) <= radius*radius;
}

static bool world__leaf_visible_bounds(const WorldBspNode* n, Vec3 cam_pos, Vec3 cam_fwd, float maxd2, float fov_deg){
    if(!n) return false;
    const Vec3 c = v3((n->bounds_min.x + n->bounds_max.x) * 0.5f,
                      (n->bounds_min.y + n->bounds_max.y) * 0.5f,
                      (n->bounds_min.z + n->bounds_max.z) * 0.5f);
    Vec3 d = v3_sub(c, cam_pos);
    const float d2 = v3_dot(d, d);
    if(d2 > maxd2) return false;
    const float ex = (n->bounds_max.x - n->bounds_min.x) * 0.5f;
    const float ey = (n->bounds_max.y - n->bounds_min.y) * 0.5f;
    const float ez = (n->bounds_max.z - n->bounds_min.z) * 0.5f;
    const float r = sqrtf(ex*ex + ey*ey + ez*ez);
    const float dist = sqrtf(fmaxf(d2, 1e-8f));
    const float ca = cosf((fov_deg * (float)KR_PI_F / 180.0f) * 0.5f);
    return v3_dot(v3_mul(d, 1.0f/dist), cam_fwd) >= (ca - (r / fmaxf(dist, 1.0f)));
}

bool world_bsp_leaf_visible_from_camera(const World* w, int leaf_idx, Vec3 cam_pos, Vec3 cam_fwd, float max_dist, float fov_deg){
    if(!w || !w->bsp_nodes || leaf_idx < 0 || (uint32_t)leaf_idx >= w->bsp_node_count) return true;
    return world__leaf_visible_bounds(&w->bsp_nodes[(uint32_t)leaf_idx], cam_pos, v3_norm(cam_fwd), max_dist*max_dist, fov_deg);
}

bool world_bsp_leaf_ray_maybe_hit(const World* w, int leaf_idx, Vec3 ro, Vec3 rd, float tmin, float tmax){
    if(!w || !w->bsp_nodes || leaf_idx < 0 || (uint32_t)leaf_idx >= w->bsp_node_count) return true;
    const WorldBspNode* n = &w->bsp_nodes[(uint32_t)leaf_idx];
    return ray_aabb(ro, rd, tmin, tmax, n->bounds_min, n->bounds_max);
}

static bool world__bsp_raycast_node(const World* w, uint32_t node_idx, Vec3 ro, Vec3 rd, float tmin, float* io_best, const Tri3D** out_tri, float* out_u, float* out_v){
    if(!w || !w->bsp_nodes || node_idx >= w->bsp_node_count) return false;
    const WorldBspNode* n = &w->bsp_nodes[node_idx];
    if(!ray_aabb(ro, rd, tmin, *io_best, n->bounds_min, n->bounds_max)) return false;
    bool hit = false;
    if(n->is_leaf || (n->front < 0 && n->back < 0)){
        for(uint32_t it=n->start; it<n->start+n->count; ++it){
            const Tri3D* t = &w->tris[w->bsp_tri_indices[it]];
            float tt,u,v;
            if(!ray_tri_intersect(ro, rd, t, &tt, &u, &v)) continue;
            if(tt < tmin || tt > *io_best) continue;
            *io_best = tt; *out_tri = t; if(out_u) *out_u=u; if(out_v) *out_v=v; hit = true;
        }
        return hit;
    }
    float origin_axis = (n->axis == 0) ? ro.x : ro.z;
    const int front_first = (origin_axis <= n->split);
    if(front_first){
        if(n->front >= 0) hit |= world__bsp_raycast_node(w, (uint32_t)n->front, ro, rd, tmin, io_best, out_tri, out_u, out_v);
        if(n->back  >= 0) hit |= world__bsp_raycast_node(w, (uint32_t)n->back , ro, rd, tmin, io_best, out_tri, out_u, out_v);
    }else{
        if(n->back  >= 0) hit |= world__bsp_raycast_node(w, (uint32_t)n->back , ro, rd, tmin, io_best, out_tri, out_u, out_v);
        if(n->front >= 0) hit |= world__bsp_raycast_node(w, (uint32_t)n->front, ro, rd, tmin, io_best, out_tri, out_u, out_v);
    }
    return hit;
}

bool world_raycast(const World* w, Vec3 ro, Vec3 rd, float tmin, float tmax, RayHit* out_hit){
    if(!w) return false;
    float best = tmax;
    const Tri3D* best_tri = NULL;
    float best_u = 0.0f, best_v = 0.0f;

    if(w->bsp_nodes && w->bsp_tri_indices && w->bsp_node_count > 0 && w->bsp_root < w->bsp_node_count){
        (void)world__bsp_raycast_node(w, w->bsp_root, ro, rd, tmin, &best, &best_tri, &best_u, &best_v);
    }else if(w->cell_offsets && w->cell_tris && w->tri_stamp && w->grid_w > 0 && w->grid_h > 0){
        Vec3 p0 = ro;
        Vec3 p1 = v3_add(ro, v3_mul(rd, tmax));
        float minx = fminf(p0.x, p1.x) - 0.05f;
        float maxx = fmaxf(p0.x, p1.x) + 0.05f;
        float minz = fminf(p0.z, p1.z) - 0.05f;
        float maxz = fmaxf(p0.z, p1.z) + 0.05f;
        int cx0 = clamp_i(world__grid_cell_x(w, minx), 0, w->grid_w-1);
        int cx1 = clamp_i(world__grid_cell_x(w, maxx), 0, w->grid_w-1);
        int cz0 = clamp_i(world__grid_cell_z(w, minz), 0, w->grid_h-1);
        int cz1 = clamp_i(world__grid_cell_z(w, maxz), 0, w->grid_h-1);
        World* mw = (World*)w; world__grid_query_begin(mw);
        for(int gz=cz0; gz<=cz1; ++gz) for(int gx=cx0; gx<=cx1; ++gx){
            const uint32_t ci = world__grid_cell_index(w, gx, gz);
            for(uint32_t k=w->cell_offsets[ci]; k<w->cell_offsets[ci+1]; ++k){
                const uint32_t ti = w->cell_tris[k];
                if(!world__grid_mark(mw, ti)) continue;
                const Tri3D* t = &w->tris[ti];
                float tt,u,v;
                if(!ray_tri_intersect(ro, rd, t, &tt, &u, &v)) continue;
                if(tt < tmin || tt > best) continue;
                best = tt; best_tri = t; best_u = u; best_v = v;
            }
        }
    }else{
        for(size_t i=0; i<w->tri_count; ++i){
            const Tri3D* t = &w->tris[i];
            float tt,u,v;
            if(!ray_tri_intersect(ro, rd, t, &tt, &u, &v)) continue;
            if(tt < tmin || tt > best) continue;
            best = tt; best_tri = t; best_u = u; best_v = v;
        }
    }

    if(!best_tri) return false;
    if(out_hit){
        out_hit->t = best;
        out_hit->pos = v3_add(ro, v3_mul(rd, best));
        Vec3 e1 = v3_sub(best_tri->p1, best_tri->p0);
        Vec3 e2 = v3_sub(best_tri->p2, best_tri->p0);
        Vec3 n = v3_norm(v3_cross(e1, e2));
        if(v3_dot(n, rd) > 0.0f) n = v3_mul(n, -1.0f);
        out_hit->n = n;
        out_hit->tri = best_tri;
        (void)best_u; (void)best_v;
    }
    return true;
}

void world_add_decal(World* w, Vec3 pos, Vec3 n, float size, const Texture* tex){
    if(!w || !tex || !tex->pixels) return;
    if(size <= 0.0f) size = 0.10f;

    Vec3 up = (f_abs(n.y) < 0.99f) ? v3(0,1,0) : v3(1,0,0);
    Vec3 t = v3_norm(v3_cross(up, n));
    Vec3 b = v3_norm(v3_cross(n, t));

    float hs = 0.5f * size;

    const float eps = 0.002f;
    Vec3 c = v3_add(pos, v3_mul(n, eps));

    Vec3 p0 = v3_add(v3_add(c, v3_mul(t, -hs)), v3_mul(b, -hs));
    Vec3 p1 = v3_add(v3_add(c, v3_mul(t, +hs)), v3_mul(b, -hs));
    Vec3 p2 = v3_add(v3_add(c, v3_mul(t, +hs)), v3_mul(b, +hs));
    Vec3 p3 = v3_add(v3_add(c, v3_mul(t, -hs)), v3_mul(b, +hs));

    Tri3D a = {p0,p1,p2, v2(0,0),v2(1,0),v2(1,1), tex, false, true, false, false};
    Tri3D btri = {p0,p2,p3, v2(0,0),v2(1,1),v2(0,1), tex, false, true, false, false};
    Decal d = {a, btri};

    w->decals[w->decal_head] = d;
    w->decal_head = (w->decal_head + 1) % WORLD_MAX_DECALS;
    if(w->decal_count < WORLD_MAX_DECALS) w->decal_count++;
}

static uint32_t rng_state = 0x12345678u;
static uint32_t rng_u32(void){

    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static float rng_f01(void){
    return (float)(rng_u32() & 0x00FFFFFFu) / (float)0x01000000u;
}

void world_shotgun_fire(World* w, Vec3 ro, Vec3 fwd, Vec3 right, Vec3 up,
                        float spread, int pellets, const Texture* hole_tex)
{
    if(!w || !hole_tex || !hole_tex->pixels) return;
    if(pellets < 1) pellets = 1;
    if(spread <= 0.0f) spread = 0.06f;

    for(int i=0;i<pellets;++i){
        float rx = (rng_f01()*2.0f - 1.0f) * spread;
        float ry = (rng_f01()*2.0f - 1.0f) * spread;
        Vec3 rd = v3_norm(v3_add(fwd, v3_add(v3_mul(right, rx), v3_mul(up, ry))));

        RayHit hit;
        if(world_raycast(w, ro, rd, 0.05f, 50.0f, &hit)){

            float s = 0.11f + (rng_f01() - 0.5f) * 0.02f;
            world_add_decal(w, hit.pos, hit.n, s, hole_tex);
        }
    }
}

static float clamp01(float x){ return x<0?0:(x>1?1:x); }

// --- Robust "everything clips" collision ----------------------------------
//
// The original project used Quake-style 2.5D horizontal wall segments for
// performance. That works only if wall segmentation is correct. For authored OBJ
// maps (and mixed tagging), it's easy to end up with missing/incorrect wall
// segments, which makes clipping appear broken.
//
// To satisfy the requirement "everything must clip" (walls/floors/ceilings,
// any triangle/edge/point), we additionally perform iterative capsule-vs-triangle
// collision against the full world triangle list. This is conservative and a bit
// heavier, but it is reliable and removes dependency on tag-derived wall lists.

// Closest point on triangle to point (Christer Ericson, Real-Time Collision Detection).
static Vec3 closest_point_on_tri(Vec3 p, Vec3 a, Vec3 b, Vec3 c){
    Vec3 ab = v3_sub(b, a);
    Vec3 ac = v3_sub(c, a);
    Vec3 ap = v3_sub(p, a);
    float d1 = v3_dot(ab, ap);
    float d2 = v3_dot(ac, ap);
    if(d1 <= 0.0f && d2 <= 0.0f) return a;

    Vec3 bp = v3_sub(p, b);
    float d3 = v3_dot(ab, bp);
    float d4 = v3_dot(ac, bp);
    if(d3 >= 0.0f && d4 <= d3) return b;

    float vc = d1*d4 - d3*d2;
    if(vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f){
        float v = d1 / (d1 - d3);
        return v3_add(a, v3_mul(ab, v));
    }

    Vec3 cp = v3_sub(p, c);
    float d5 = v3_dot(ab, cp);
    float d6 = v3_dot(ac, cp);
    if(d6 >= 0.0f && d5 <= d6) return c;

    float vb = d5*d2 - d1*d6;
    if(vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f){
        float w = d2 / (d2 - d6);
        return v3_add(a, v3_mul(ac, w));
    }

    float va = d3*d6 - d5*d4;
    if(va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f){
        Vec3 bc = v3_sub(c, b);
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return v3_add(b, v3_mul(bc, w));
    }

    // Inside face region.
    float denom = (va + vb + vc);
    // denom should be > 0 here, but guard anyway.
    if(denom <= 1e-20f) return a;
    float v = vb / denom;
    float w = vc / denom;
    return v3_add(a, v3_add(v3_mul(ab, v), v3_mul(ac, w)));
}

// Ray / triangle intersection (Moller–Trumbore). Returns true if hit at t>eps.
static void tri_bounds(const Tri3D* t, Vec3* mn, Vec3* mx);
static bool ray_hit_tri(Vec3 o, Vec3 d, const Tri3D* t, float* out_t){
    const float EPS = 1e-7f;
    Vec3 v0 = t->p0, v1 = t->p1, v2 = t->p2;
    Vec3 e1 = v3_sub(v1, v0);
    Vec3 e2 = v3_sub(v2, v0);
    Vec3 p  = v3_cross(d, e2);
    float det = v3_dot(e1, p);
    if(fabsf(det) < EPS) return false;
    float inv_det = 1.0f / det;
    Vec3 s = v3_sub(o, v0);
    float u = v3_dot(s, p) * inv_det;
    if(u < 0.0f || u > 1.0f) return false;
    Vec3 q = v3_cross(s, e1);
    float v = v3_dot(d, q) * inv_det;
    if(v < 0.0f || (u + v) > 1.0f) return false;
    float tt = v3_dot(e2, q) * inv_det;
    if(tt <= 1e-5f) return false;
    if(out_t) *out_t = tt;
    return true;
}

// Odd/even test against only triangles using a specific texture pointer.
// We use it ONLY as a safety net for closed "solid" meshes (e.g., wall2 pillars)
// to avoid getting trapped inside due to tunneling.
static int ray_count_hits_by_tex(const World* w, Vec3 o, Vec3 d, const Texture* tex){
    if(!w || !tex) return 0;
    int hits = 0;
    // Small origin offset to reduce vertex/edge degeneracy.
    o = v3_add(o, v3_mul(d, 1e-3f));
    for(size_t i=0; i<w->tri_count; ++i){
        const Tri3D* t = &w->tris[i];
        if(t->tex != tex) continue;
        // Very cheap broadphase: if ray is axis-aligned, quickly reject by bounds.
        Vec3 mn, mx;
        tri_bounds(t, &mn, &mx);
        // Expand a hair to be tolerant.
        mn.x -= 1e-4f; mn.y -= 1e-4f; mn.z -= 1e-4f;
        mx.x += 1e-4f; mx.y += 1e-4f; mx.z += 1e-4f;

        if(d.x > 0.5f){
            if(o.y < mn.y || o.y > mx.y || o.z < mn.z || o.z > mx.z) continue;
            if(mx.x < o.x) continue;
        }else if(d.z > 0.5f){
            if(o.x < mn.x || o.x > mx.x || o.y < mn.y || o.y > mx.y) continue;
            if(mx.z < o.z) continue;
        }else if(d.y > 0.5f){
            if(o.x < mn.x || o.x > mx.x || o.z < mn.z || o.z > mx.z) continue;
            if(mx.y < o.y) continue;
        }

        float tt;
        if(ray_hit_tri(o, d, t, &tt)) hits++;
    }
    return hits;
}

static __attribute__((unused)) bool point_inside_closed_by_tex_majority(const World* w, Vec3 p, const Texture* tex){
    // Majority vote across 3 axes. For open sheets, this tends to be false.
    int odd = 0;
    if((ray_count_hits_by_tex(w, p, v3(1,0,0), tex) & 1) != 0) odd++;
    if((ray_count_hits_by_tex(w, p, v3(0,0,1), tex) & 1) != 0) odd++;
    if((ray_count_hits_by_tex(w, p, v3(0,1,0), tex) & 1) != 0) odd++;
    return odd >= 2;
}

static void tri_bounds(const Tri3D* t, Vec3* mn, Vec3* mx){
    Vec3 a = t->p0, b = t->p1, c = t->p2;
    mn->x = fminf(a.x, fminf(b.x, c.x));
    mn->y = fminf(a.y, fminf(b.y, c.y));
    mn->z = fminf(a.z, fminf(b.z, c.z));
    mx->x = fmaxf(a.x, fmaxf(b.x, c.x));
    mx->y = fmaxf(a.y, fmaxf(b.y, c.y));
    mx->z = fmaxf(a.z, fmaxf(b.z, c.z));
}

// ---------------------------------------------------------------------------
// "wall2" pillars/cylinders: robust inside/outside handling
//
// Some authored wall2 meshes are closed solids (pillars). If their triangle
// winding is inconsistent, a strict front-face-only collision can create tiny
// gaps that allow the capsule to slip inside. Once inside, the usual push-out
// direction can become inverted and the player gets "teleported" deeper.
//
// To make this robust without requiring perfect winding, we detect whether the
// capsule sample point is inside *wall2* volumes via ray parity, and if so we
// flip the push direction for wall2 triangles to force an exit.
// ---------------------------------------------------------------------------

static bool point_inside_wall2_parity(const World* w, Vec3 p){
    if(!w || !w->tex_wall2) return false;

    // A few fixed directions; take majority vote to reduce interference from
    // other nearby wall2 solids.
    const Vec3 dirs[3] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
        {0.70710678f, 0.0f, 0.70710678f}
    };

    int votes_inside = 0;
    for(int di=0; di<3; ++di){
        Vec3 rd = dirs[di];
        Vec3 ro = v3_add(p, v3_mul(rd, 1e-4f));
        int hits = 0;
        for(size_t ti=0; ti<w->tri_count; ++ti){
            const Tri3D* t = &w->tris[ti];
            if(t->tex != w->tex_wall2) continue;
            float tt;
            if(ray_tri_intersect(ro, rd, t, &tt, NULL, NULL)){
                if(tt > 1e-4f) hits++;
            }
        }
        if(hits & 1) votes_inside++;
    }

    return (votes_inside >= 2);
}

static void capsule__process_tri(const World* w, const Tri3D* t,
                                 const Vec3 centers[3], const bool inside_wall2[3],
                                 float posx, float posz,
                                 float radius, float r2,
                                 float cb, float ct,
                                 float* io_best_push, Vec3* io_best_dp)
{
    if(!w || !t || !io_best_push || !io_best_dp) return;

    Vec3 tn = {0};
    {
        Vec3 e1 = v3_sub(t->p1, t->p0);
        Vec3 e2 = v3_sub(t->p2, t->p0);
        tn = v3_cross(e1, e2);
        float ln2 = v3_dot(tn, tn);
        if(ln2 > 1e-20f) tn = v3_mul(tn, 1.0f / sqrtf(ln2));
        else tn = v3(0,0,0);
    }

    const bool is_wall2 = (w->tex_wall2 && t->tex == w->tex_wall2);
    const bool collide_double_sided = true;

    Vec3 mn, mx;
    tri_bounds(t, &mn, &mx);
    mn.x -= radius; mn.y -= radius; mn.z -= radius;
    mx.x += radius; mx.y += radius; mx.z += radius;
    if(posx < mn.x || posx > mx.x || posz < mn.z || posz > mx.z) return;
    if(ct < mn.y || cb > mx.y) return;

    for(int si=0; si<3; ++si){
        Vec3 c = centers[si];
        if(c.y < mn.y || c.y > mx.y) continue;

        if(!collide_double_sided){
            if(v3_dot(tn, tn) > 1e-12f){
                float sd = v3_dot(tn, v3_sub(c, t->p0));
                if(sd <= 0.0f) continue;
            }
        }

        Vec3 q = closest_point_on_tri(c, t->p0, t->p1, t->p2);
        Vec3 v = v3_sub(c, q);
        float d2 = v3_dot(v, v);
        if(d2 >= r2) continue;

        float d = sqrtf(fmaxf(d2, 1e-20f));
        Vec3 n;
        if(d < 1e-6f){
            n = tn;
            if(v3_dot(n,n) < 1e-12f) continue;
            d = 0.0f;
        }else{
            n = v3_mul(v, 1.0f/d);
        }

        if(is_wall2 && inside_wall2[si]){
            n = v3_mul(n, -1.0f);
        }

        float push = (radius - d);
        if(push > *io_best_push){
            *io_best_push = push;
            *io_best_dp   = v3_mul(n, push);
        }
    }
}

static bool capsule_vs_world_tris(const World* w, Vec3* pos, float radius,
                                  float bottom_y, float top_y) __attribute__((unused));
static bool capsule_vs_world_tris(const World* w, Vec3* pos, float radius,
                                  float bottom_y, float top_y){
    if(!w || !pos) return false;
    if(w->tri_count == 0) return false;

    // Sample 3 spheres along the capsule axis.
    // bottom_y/top_y are absolute capsule bounds in world space.
    if(top_y < bottom_y){ float tmp = top_y; top_y = bottom_y; bottom_y = tmp; }

    const float r2 = radius * radius;
    const Vec3 start_pos = *pos;
    const float start_bottom_y = bottom_y;
    const float start_top_y    = top_y;

    (void)start_bottom_y;
    (void)start_top_y;

    bool corrected = false;

    // Iterative projection.
    // NOTE: We intentionally apply at most ONE correction vector per iteration
    // (the deepest penetration). This is much more stable on curved geometry
    // (e.g., cylinders) than applying many small pushes sequentially, which can
    // "walk" the capsule into the interior due to numeric noise and triangle order.
    for(int iter=0; iter<2; ++iter){
        float best_push = 0.0f;
        Vec3  best_dp   = v3(0,0,0);

        // We'll compute centers from current pos each time using current capsule bounds.
        float cb = bottom_y;
        float ct = top_y;
        float cy0 = cb + radius;
        float cy2 = ct - radius;
        float cy1 = (cy0 + cy2) * 0.5f;
        if(cy2 < cy0) cy2 = cy0;

        Vec3 centers[3] = {
            v3(pos->x, cy0, pos->z),
            v3(pos->x, cy1, pos->z),
            v3(pos->x, cy2, pos->z)
        };

        // If we have a "solid" wall2 pillar mesh, detect whether each sample
        // sphere is currently inside it. This lets us reliably push the player
        // OUT of pillars even if triangle winding is inconsistent.
        bool inside_wall2[3] = {false,false,false};
        if(w->tex_wall2){
            for(int si=0; si<3; ++si){
                inside_wall2[si] = point_inside_wall2_parity(w, centers[si]);
            }
        }

        const bool use_grid = (w->cell_offsets && w->cell_tris && w->tri_stamp && w->grid_w > 0 && w->grid_h > 0);
        if(use_grid){
            World* mw = (World*)w;
            world__grid_query_begin(mw);

            const fx16 pad_fx = fx16_from_float(0.05f);
            const fx16 px_fx = fx16_from_float(pos->x);
            const fx16 pz_fx = fx16_from_float(pos->z);
            const fx16 r_fx  = fx16_from_float(radius);
            float qminx = fx16_to_float(px_fx - r_fx - pad_fx);
            float qmaxx = fx16_to_float(px_fx + r_fx + pad_fx);
            float qminz = fx16_to_float(pz_fx - r_fx - pad_fx);
            float qmaxz = fx16_to_float(pz_fx + r_fx + pad_fx);

            int cx0 = world__grid_cell_x(w, qminx);
            int cx1 = world__grid_cell_x(w, qmaxx);
            int cz0 = world__grid_cell_z(w, qminz);
            int cz1 = world__grid_cell_z(w, qmaxz);
            cx0 = clamp_i(cx0, 0, w->grid_w-1);
            cx1 = clamp_i(cx1, 0, w->grid_w-1);
            cz0 = clamp_i(cz0, 0, w->grid_h-1);
            cz1 = clamp_i(cz1, 0, w->grid_h-1);

            for(int gz=cz0; gz<=cz1; ++gz){
                for(int gx=cx0; gx<=cx1; ++gx){
                    const uint32_t ci = world__grid_cell_index(w, gx, gz);
                    const uint32_t a = w->cell_offsets[ci];
                    const uint32_t b = w->cell_offsets[ci+1];
                    for(uint32_t k=a; k<b; ++k){
                        const uint32_t ti = w->cell_tris[k];
                        if(!world__grid_mark(mw, ti)) continue;
                        capsule__process_tri(w, &w->tris[ti], centers, inside_wall2,
                                             pos->x, pos->z, radius, r2, cb, ct,
                                             &best_push, &best_dp);
                    }
                }
            }
        }else{
            for(size_t ti=0; ti<w->tri_count; ++ti){
                capsule__process_tri(w, &w->tris[ti], centers, inside_wall2,
                                     pos->x, pos->z, radius, r2, cb, ct,
                                     &best_push, &best_dp);
            }
        }

        if(best_push <= 0.0f) break;

        // Clamp correction to prevent "teleport" style responses on dense/curved geometry.
        // (We will converge over multiple iterations.)
        {
            const float max_push = radius * 0.28f;
            float len2 = v3_dot(best_dp, best_dp);
            if(len2 > max_push*max_push){
                float len = sqrtf(len2);
                if(len > 1e-12f) best_dp = v3_mul(best_dp, max_push / len);
            }
        }

        pos->x += best_dp.x;
        pos->y += best_dp.y;
        pos->z += best_dp.z;
        bottom_y += best_dp.y;
        top_y    += best_dp.y;
        corrected = true;

        // Safety: if we got shoved too far horizontally in a single collide call,
        // snap back toward the starting point. This prevents getting "walked" into
        // curved interiors (cylinders) by triangle ordering.
        {
            float dx = pos->x - start_pos.x;
            float dz = pos->z - start_pos.z;
            float dist2 = dx*dx + dz*dz;
            const float max_h = radius * 1.25f;
            if(dist2 > max_h*max_h){
                float dist = sqrtf(dist2);
                float s = (dist > 1e-12f) ? (max_h / dist) : 0.0f;
                pos->x = start_pos.x + dx * s;
                pos->z = start_pos.z + dz * s;
                // do not adjust y here
            }
        }
    }
    return corrected;
}

static bool collide_seg(Vec2 a, Vec2 b, Vec2* pos, float r){

    float vx = b.x - a.x;
    float vz = b.y - a.y;
    float wx = pos->x - a.x;
    float wz = pos->y - a.y;
    float vv = vx*vx + vz*vz;
    float t = (vv > 1e-8f) ? (wx*vx + wz*vz) / vv : 0.0f;
    t = clamp01(t);
    float cx = a.x + vx * t;
    float cz = a.y + vz * t;
    float dx = pos->x - cx;
    float dz = pos->y - cz;
    float d2 = dx*dx + dz*dz;
    float r2 = r*r;
    if(d2 >= r2 || d2 < 1e-12f) return false;

    float d = sqrtf(d2);
    float push = (r - d);
    dx /= d; dz /= d;
    pos->x += dx * push;
    pos->y += dz * push;
    return true;
}

static bool world_collide_capsule_internal(const World* w, Vec3* pos, float radius,
                                           float bottom_y, float top_y, float step_plane){
    if(!w || !pos) return false;
    const Vec3 entry_pos = *pos;
    (void)entry_pos;

    (void)entry_pos;

    // 1) Replace expensive capsule-vs-triangle tests with a simplified fixed-point swept
    // wall hull. Floors/ceilings are handled by dedicated collision meshes below.
    bool corrected = false;
    const Vec2 from2 = v2(entry_pos.x, entry_pos.z);
    Vec2 p2 = v2(pos->x, pos->z);
    if(collide_hull_swept_fixed(w, from2, p2, bottom_y, top_y, radius, &p2)) corrected = true;
    pos->x = p2.x;
    pos->z = p2.y;
    const Vec3 pos_after_mesh = *pos;

    // 2) Step-up attempt (stairs / small ledges).
    // If 2D collision pushed us away horizontally, try lifting the capsule by up to
    // (step_plane - bottom_y) and re-running collision. If this yields a position
    // closer to the intended XZ, accept it.
    if(step_plane > bottom_y + 1e-4f){
        const float step_h = (step_plane - bottom_y);

        // How far did 2D collision push us away from the intended position?
        const float base_dx = p2.x - pos_after_mesh.x;
        const float base_dz = p2.y - pos_after_mesh.z;
        const float base_err2 = base_dx*base_dx + base_dz*base_dz;

        // Only attempt step if we were actually pushed away in XZ.
        if(base_err2 > 1e-10f){
            Vec3 test_pos = pos_after_mesh;
            // Use the full allowed step height for the clearance test so we can actually
            // get onto ledges up to PLAYER_STEP_HEIGHT. Visual smoothness is handled by
            // camera Y smoothing in main.c.
            test_pos.y += step_h;

            float tb = bottom_y + step_h;
            float tt = top_y + step_h;

            bool step_corrected = false;
            Vec2 tp2 = v2(test_pos.x, test_pos.z);
            if(collide_hull_swept_fixed(w, v2(pos_after_mesh.x, pos_after_mesh.z), tp2, tb, tt, radius, &tp2)) step_corrected = true;

            const float step_dx = tp2.x - pos_after_mesh.x;
            const float step_dz = tp2.y - pos_after_mesh.z;
            const float step_err2 = step_dx*step_dx + step_dz*step_dz;

            // Accept stepping if it preserves the intended horizontal position better.
            if(step_err2 + 1e-6f < base_err2){
                p2 = tp2;
                pos->y = test_pos.y;
                corrected = true;
                (void)step_corrected;
            }
        }
    }

    pos->x = p2.x;
    pos->z = p2.y;

    // 3) Dedicated floor / ceiling collision meshes.
    {
        float fy = 0.0f;
        if(world_floor_height_at(w, pos->x, pos->z, top_y + 0.35f, bottom_y - 0.40f, &fy)){
            if(bottom_y < fy){
                const float dy = fy - bottom_y;
                pos->y += dy;
                bottom_y += dy;
                top_y += dy;
                corrected = true;
            }
        }
        float cy = 0.0f;
        if(world_ceil_height_at(w, pos->x, pos->z, bottom_y - 0.10f, top_y + 0.80f, &cy)){
            if(top_y > cy){
                const float dy = top_y - cy;
                pos->y -= dy;
                corrected = true;
            }
        }
    }
    return corrected;
}

// Clamp a vertical capsule against floor/ceiling surfaces.
//
// The engine primarily uses 2.5D-style horizontal clipping (walls/doors). However,
// our authored maps contain real floor/ceiling triangles, and gameplay depends on
// not being able to sink below floors or push through ceilings.
//
// This function is intentionally conservative: it raycasts straight down/up at the
// capsule center and clamps the capsule so its bottom rests on the floor and its
// top stays below the ceiling.
bool world_collide(const World* w, Vec3* pos, float radius){
    if(!w || !pos) return false;

    const float player_bottom = pos->y - CAMERA_EYE_HEIGHT;
    const float player_top    = player_bottom + PLAYER_HEIGHT;
    const float step_plane    = player_bottom + PLAYER_STEP_HEIGHT;

    // Player vertical motion (gravity, floor/ceiling snapping) is handled in main.c.
    // Applying an additional vertical clamp here can fight with the controller and
    // produce edge-case teleports on ramps/platform transitions.
    bool any = false;
    if(world_collide_capsule_internal(w, pos, radius, player_bottom, player_top, step_plane)) any = true;
    return any;
}

bool world_collide_entity(const World* w, Vec3* pos, float radius,
                          float entity_height, float step_height)
{
    if(!w || !pos) return false;
    const float bottom = pos->y;
    const float top    = bottom + entity_height;
    const float step   = bottom + step_height;
    // Full 3D capsule-vs-triangle collision already handles floors and ceilings.
    // Avoid any additional raycast-based vertical snapping here.
    bool any = false;
    if(world_collide_capsule_internal(w, pos, radius, bottom, top, step)) any = true;
    return any;
}

static Vec3 tri_normal(const Tri3D* t){
    Vec3 e1 = v3_sub(t->p1, t->p0);
    Vec3 e2 = v3_sub(t->p2, t->p0);
    return v3_norm(v3_cross(e1, e2));
}

void world__rebuild_walls_from_tris(World* w){
    if(!w) return;

    free(w->walls);
    w->walls = NULL;
    w->wall_count = 0;
    w->wall_cap = 0;

    const float eps_min = 0.20f;

    // Stability rules:
    //  - Never turn clearly-walkable ramps into wall segments (prevents slope jitter).
    //  - Prefer texture tagging when available.
    const bool have_floor_tag = (w->tex_floor != NULL) || (w->tex_stair != NULL);
    const float WALKABLE_MIN_NY = 0.25f; // slightly looser than floor ray (prevents ramps becoming walls)

    for(size_t i=0; i<w->tri_count; ++i){
        const Tri3D* t = &w->tris[i];
        if(!t->collidable) continue;
        Vec3 nrm = tri_normal(t);

        // If tagged as floor/stair/ceiling, never use as a wall.
        if(have_floor_tag){
            if(w->tex_floor && t->tex == w->tex_floor) continue;
            if(w->tex_stair && t->tex == w->tex_stair) continue;
        }
        if(w->tex_ceil && t->tex == w->tex_ceil) continue;

        // Reject walkable-ish upward surfaces (ramps/catwalks).
        if(nrm.y > WALKABLE_MIN_NY) continue;

        // Keep only mostly-vertical triangles as walls.
        if(fabsf(nrm.y) > 0.35f) continue;

        float min_y = t->p0.y;
        float max_y = t->p0.y;
        if(t->p1.y < min_y) min_y = t->p1.y;
        if(t->p2.y < min_y) min_y = t->p2.y;
        if(t->p1.y > max_y) max_y = t->p1.y;
        if(t->p2.y > max_y) max_y = t->p2.y;

        if(fabsf(max_y - min_y) < 0.02f) continue;

        float eps = eps_min;
        float span = max_y - min_y;
        if(span > 0.0f){
            float e2 = 0.04f * span;
            if(e2 > eps) eps = e2;
        }

        Vec3 p[3] = { t->p0, t->p1, t->p2 };
        int pushed = 0;
        for(int e=0; e<3; ++e){
            Vec3 a = p[e];
            Vec3 b = p[(e+1)%3];
            if(fabsf(a.y - min_y) < eps && fabsf(b.y - min_y) < eps){
                world__push_wall(w, v2(a.x, a.z), v2(b.x, b.z), min_y, max_y);
                pushed++;
            }
        }

        // If we couldn't find a clear bottom edge, take the lowest-average edge.
        if(pushed == 0){
            float best_avg = 1e30f;
            int be = -1;
            for(int e=0; e<3; ++e){
                Vec3 a = p[e];
                Vec3 b = p[(e+1)%3];
                float avg = 0.5f*(a.y + b.y);
                if(avg < best_avg){ best_avg = avg; be = e; }
            }
            if(be >= 0){
                Vec3 a = p[be];
                Vec3 b = p[(be+1)%3];
                world__push_wall(w, v2(a.x, a.z), v2(b.x, b.z), min_y, max_y);
            }
        }
    }

    // Fallback: if we failed to infer any wall segments, build segments from all
    // "mostly-vertical" triangles. This favors "always collide" for maps with odd geometry.
    if(w->wall_count == 0 && w->tri_count > 0){
        for(size_t i=0; i<w->tri_count; ++i){
            const Tri3D* t = &w->tris[i];
            if(!t->collidable) continue;
            Vec3 nrm = tri_normal(t);

            if(have_floor_tag){
                if(w->tex_floor && t->tex == w->tex_floor) continue;
                if(w->tex_stair && t->tex == w->tex_stair) continue;
            }
            if(w->tex_ceil && t->tex == w->tex_ceil) continue;

            if(nrm.y > WALKABLE_MIN_NY) continue;

            // Skip floor/ceiling-ish triangles (keep mostly vertical).
            if(fabsf(nrm.y) > 0.80f) continue;

            float min_y = t->p0.y;
            float max_y = t->p0.y;
            if(t->p1.y < min_y) min_y = t->p1.y;
            if(t->p2.y < min_y) min_y = t->p2.y;
            if(t->p1.y > max_y) max_y = t->p1.y;
            if(t->p2.y > max_y) max_y = t->p2.y;
            if(fabsf(max_y - min_y) < 0.02f) continue;

            Vec3 p[3] = { t->p0, t->p1, t->p2 };
            for(int e=0; e<3; ++e){
                Vec3 a = p[e];
                Vec3 b = p[(e+1)%3];
                world__push_wall(w, v2(a.x, a.z), v2(b.x, b.z), min_y, max_y);
            }
        }
    }
}


bool world_floor_height_at(const World* w, float x, float z, float y_from, float y_min, float* out_y){
    if(!w) return false;
    float best_y = 0.0f;
    bool found = false;
    if(w->bsp_nodes && w->bsp_tri_indices && w->tri_stamp && w->bsp_node_count > 0 && w->bsp_root < w->bsp_node_count){
        World* mw = (World*)w;
        world__grid_query_begin(mw);
        uint32_t cnt = 0;
        world__bsp_query_tris_aabb(w, w->bsp_root, x - 0.05f, x + 0.05f, z - 0.05f, z + 0.05f, &cnt);
        (void)cnt;
        for(uint32_t ti=0; ti<(uint32_t)w->tri_count; ++ti){
            if(mw->tri_stamp[ti] != mw->stamp) continue;
            const Tri3D* t = &w->tris[ti];
            if(!tri_is_walkable_floor(w, t)) continue;
            bool ok = false;
            float y = tri_y_at_xz(t, x, z, &ok);
            if(!ok || y > y_from + 1e-4f || y < y_min - 1e-4f) continue;
            if(!found || y > best_y){ best_y = y; found = true; }
        }
    }else{
        const uint32_t count = w->floor_tri_count ? w->floor_tri_count : (uint32_t)w->tri_count;
        for(uint32_t ii=0; ii<count; ++ii){
            const uint32_t ti = w->floor_tri_count ? w->floor_tri_indices[ii] : ii;
            const Tri3D* t = &w->tris[ti];
            if(w->floor_tri_count == 0 && !tri_is_walkable_floor(w, t)) continue;
            bool ok = false;
            float y = tri_y_at_xz(t, x, z, &ok);
            if(!ok || y > y_from + 1e-4f || y < y_min - 1e-4f) continue;
            if(!found || y > best_y){ best_y = y; found = true; }
        }
    }
    if(found && out_y) *out_y = best_y;
    return found;
}

bool world_ceil_height_at(const World* w, float x, float z, float y_from, float y_max, float* out_y){
    if(!w) return false;
    Vec3 ro = v3(x, y_from, z);
    Vec3 rd = v3(0, +1, 0);
    float best = 1e30f;
    float best_y = 0.0f;
    bool found = false;
    const bool use_tex_filter = (w->tex_ceil != NULL);

    if(w->bsp_nodes && w->bsp_tri_indices && w->tri_stamp && w->bsp_node_count > 0 && w->bsp_root < w->bsp_node_count){
        World* mw = (World*)w;
        world__grid_query_begin(mw);
        uint32_t cnt = 0;
        world__bsp_query_tris_aabb(w, w->bsp_root, x - 0.05f, x + 0.05f, z - 0.05f, z + 0.05f, &cnt);
        (void)cnt;
        for(uint32_t ti=0; ti<(uint32_t)w->tri_count; ++ti){
            if(mw->tri_stamp[ti] != mw->stamp) continue;
            const Tri3D* t = &w->tris[ti];
            if(w->tex_stair && t->tex == w->tex_stair) continue;
            if(use_tex_filter){ if(t->tex != w->tex_ceil) continue; }
            Vec3 n = tri_normal(t);
            if(use_tex_filter){ if(fabsf(n.y) < 0.35f) continue; } else { if(n.y > -0.35f) continue; }
            float tt;
            if(!ray_tri_intersect(ro, rd, t, &tt, NULL, NULL)) continue;
            if(tt < 0.0f || tt >= best) continue;
            float hity = ro.y + tt;
            if(hity <= y_max + 1e-3f){ best = tt; best_y = hity; found = true; }
        }
    }else{
        for(size_t i=0;i<w->tri_count;i++){
            const Tri3D* t = &w->tris[i];
            if(w->tex_stair && t->tex == w->tex_stair) continue;
            if(use_tex_filter && t->tex != w->tex_ceil) continue;
            Vec3 n = tri_normal(t);
            if(use_tex_filter){ if(fabsf(n.y) < 0.35f) continue; } else { if(n.y > -0.35f) continue; }
            float tt;
            if(!ray_tri_intersect(ro, rd, t, &tt, NULL, NULL)) continue;
            if(tt < 0.0f || tt >= best) continue;
            float hity = ro.y + tt;
            if(hity <= y_max + 1e-3f){ best = tt; best_y = hity; found = true; }
        }
    }
    if(found && out_y) *out_y = best_y;
    return found;
}
