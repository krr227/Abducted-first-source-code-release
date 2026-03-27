/*
  world_fbx.cpp
  FBX utilities kept for other assets; FBX map loading is disabled/stubbed.
*/

#include "obj.h"

typedef struct {
    int coord_axis; int coord_sign;
    int up_axis;    int up_sign;
    int front_axis; int front_sign;
    bool valid;
} AxisConv;

static AxisConv g_axis = {0, +1, 1, +1, 2, +1, false};

static float g_unit_scale = 1.0f;

static inline float pick_axis_component(Vec3 p, int axis){
    switch(axis){
        case 0: return p.x;
        case 1: return p.y;
        case 2: return p.z;
        default: return 0.0f;
    }
}

static inline Vec3 fbx_to_engine(Vec3 p){
    if(!g_axis.valid) return p;
    float ex = pick_axis_component(p, g_axis.coord_axis) * (float)g_axis.coord_sign;
    float ey = pick_axis_component(p, g_axis.up_axis)    * (float)g_axis.up_sign;
    float ez = pick_axis_component(p, g_axis.front_axis) * (float)g_axis.front_sign;
    return v3(ex, ey, ez);
}

#include "config.h"
#include "bmp.h"
#include "fbx_anim.h"
#include "math3d.h"
#include "fbx_mesh.h"

#include <stdint.h>
#include <stdio.h>          //lots of include here, cuz idk.
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#ifndef KR_PI_F
#define KR_PI_F 3.14159265358979323846f
#endif

#include <zlib.h>

#include <vector>
#include <string>
#if defined(__GNUC__) || defined(__clang__)
#define UNUSED_STATIC_FN __attribute__((unused))
#else
#define UNUSED_STATIC_FN
#endif

// Forward declaration: used before its definition further below.
static bool str_icontains(const std::string& hay, const char* needle);

static bool read_file_all(const char* path, std::vector<uint8_t>& out){
    out.clear();
    FILE* f = fopen(path, "rb");
    if(!f) return false;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if(sz <= 0){ fclose(f); return false; }
    out.resize((size_t)sz);
    if(fread(out.data(), 1, (size_t)sz, f) != (size_t)sz){ fclose(f); return false; }
    fclose(f);
    return true;
}

[[maybe_unused]] static void path_dirname(const char* in, char* out, size_t cap){
    if(!in || !out || cap==0) return;
    size_t n = strlen(in);
    size_t i = n;
    while(i>0){
        char c = in[i-1];
        if(c=='/' || c=='\\') break;
        i--;
    }
    if(i==0){
        out[0]=0;
        return;
    }
    size_t len = (i < cap-1) ? i : (cap-1);
    memcpy(out, in, len);
    out[len] = 0;
}

[[maybe_unused]] static void path_join(char* out, size_t cap, const char* a, const char* b){
    if(!out || cap==0) return;
    out[0] = 0;
    if(!a) a = "";
    if(!b) b = "";
    size_t alen = strlen(a);
    bool need_sep = (alen>0 && a[alen-1] != '/' && a[alen-1] != '\\');
    if(need_sep){
        snprintf(out, cap, "%s\\%s", a, b);
    }else{
        snprintf(out, cap, "%s%s", a, b);
    }
}

static void ensure_fallback_texture(World* w){
    if(!w) return;
    const int fallback_id = 999;
    if(w->room_tex_loaded[fallback_id] && w->room_textures[fallback_id].pixels) return;
    Texture* t = &w->room_textures[fallback_id];
    tex_free(t);
    t->w = 2; t->h = 2;
    t->pixels = (uint32_t*)malloc(4 * sizeof(uint32_t));
    if(!t->pixels){ t->w=0; t->h=0; return; }

    t->pixels[0] = 0x00FF00FF;
    t->pixels[1] = 0x0000FF00;
    t->pixels[2] = 0x0000FF00;
    t->pixels[3] = 0x00FF00FF;
    w->room_tex_loaded[fallback_id] = 1;
}

typedef enum {
    SURF_WALL = 0,
    SURF_CEILING = 1,
    SURF_FLOOR = 2,
    SURF_OTHER = 3
} SurfTag;

static inline void gen_tiled_uv_for_tri_fbx(const Vec3& p0, const Vec3& p1, const Vec3& p2, SurfTag tag, Vec2& uv0, Vec2& uv1, Vec2& uv2){
    const float inv = 1.0f / WORLD_TEX_TILE_SIZE;
    Vec3 e1 = v3_sub(p1, p0);
    Vec3 e2 = v3_sub(p2, p0);
    Vec3 n  = v3_norm(v3_cross(e1, e2));

    if(tag == SURF_FLOOR || tag == SURF_CEILING){
        uv0 = v2(p0.x * inv, p0.z * inv);
        uv1 = v2(p1.x * inv, p1.z * inv);
        uv2 = v2(p2.x * inv, p2.z * inv);
        return;
    }

    if(fabsf(n.z) >= fabsf(n.x)){
        uv0 = v2(p0.x * inv, p0.y * inv);
        uv1 = v2(p1.x * inv, p1.y * inv);
        uv2 = v2(p2.x * inv, p2.y * inv);
    }else{
        uv0 = v2(p0.z * inv, p0.y * inv);
        uv1 = v2(p1.z * inv, p1.y * inv);
        uv2 = v2(p2.z * inv, p2.y * inv);
    }
}


static bool path_data_root_prefix(const char* fbx_path, char* out_prefix, size_t cap){
    if(!fbx_path || !out_prefix || cap == 0) return false;
    const char* p = fbx_path;
    size_t last = (size_t)-1;
    for(size_t i=0; p[i] && p[i+1] && p[i+2] && p[i+3] && p[i+4] && p[i+5]; ++i){
        char c0 = p[i+0];
        char c1 = p[i+1];
        char c2 = p[i+2];
        char c3 = p[i+3];
        char c4 = p[i+4];
        char c5 = p[i+5];
        if(c0 >= 'A' && c0 <= 'Z') c0 = (char)(c0 - 'A' + 'a');
        if(c1 >= 'A' && c1 <= 'Z') c1 = (char)(c1 - 'A' + 'a');
        if(c2 >= 'A' && c2 <= 'Z') c2 = (char)(c2 - 'A' + 'a');
        if(c3 >= 'A' && c3 <= 'Z') c3 = (char)(c3 - 'A' + 'a');
        if(c4 >= 'A' && c4 <= 'Z') c4 = (char)(c4 - 'A' + 'a');
        if(c5 >= 'A' && c5 <= 'Z') c5 = (char)(c5 - 'A' + 'a');
        if((c0=='\\' || c0=='/') && c1=='d' && c2=='a' && c3=='t' && c4=='a' && (c5=='\\' || c5=='/')){
            last = i;
        }
    }
    if(last == (size_t)-1){
        out_prefix[0] = 0;
        return false;
    }
    if(last >= cap) last = cap - 1;
    memcpy(out_prefix, fbx_path, last);
    out_prefix[last] = 0;
    return true;
}

[[maybe_unused]] static UNUSED_STATIC_FN SurfTag surf_tag_from_name(const std::string& name){
    if(str_icontains(name, "wall")) return SURF_WALL;
    if(str_icontains(name, "ceiling")) return SURF_CEILING;
    if(str_icontains(name, "floor")) return SURF_FLOOR;
    return SURF_OTHER;
}

[[maybe_unused]] static UNUSED_STATIC_FN const Texture* get_surface_texture(World* w, const char* fbx_path, SurfTag tag){
    if(!w) return NULL;

    int id = 0;
    const char* leaf = "wall.bmp";
    switch(tag){
        default:
        case SURF_WALL:    id = 0; leaf = "wall.bmp"; break;
        case SURF_CEILING: id = 1; leaf = "ceiling.bmp"; break;
        case SURF_FLOOR:   id = 2; leaf = "floor.bmp"; break;
    }

    auto set_ptr = [&](const Texture* t){
        if(!t) return;
        switch(tag){
            default:
            case SURF_WALL:    w->tex_wall  = t; break;
            case SURF_CEILING: w->tex_ceil  = t; break;
            case SURF_FLOOR:   w->tex_floor = t; break;
        }
    };

    if(w->room_tex_loaded[id] && w->room_textures[id].pixels){
        const Texture* t = &w->room_textures[id];
        set_ptr(t);
        return t;
    }

    char prefix[1024];
    if(path_data_root_prefix(fbx_path, prefix, sizeof(prefix))){
        // IMPORTANT: escape backslashes. A single "\\" inside a C string literal is an escape
        // introducer; using unescaped sequences here breaks the path (and will make all textures
        // fall back to the debug checkerboard).
        std::string fullpath = std::string(prefix) + "\\DATA\\assets\\gen_tex\\" + leaf;
        if(tex_load_bmp(&w->room_textures[id], fullpath.c_str())){
            w->room_tex_loaded[id] = 1;
            const Texture* t = &w->room_textures[id];
            set_ptr(t);
            return t;
        }
    }

    if(tex_load_bmp(&w->room_textures[id], leaf)){
        w->room_tex_loaded[id] = 1;
        const Texture* t = &w->room_textures[id];
        set_ptr(t);
        return t;
    }

    ensure_fallback_texture(w);
    return &w->room_textures[999];
}

struct FbxGeom {
    int64_t id = 0;
    std::vector<double> vertices;
    std::vector<int32_t> poly_vtx;
    std::vector<double> uvs;
    std::vector<int32_t> uv_index;
    std::string uv_mapping;
    std::string uv_ref;
};

struct FbxModel {
    int64_t id = 0;
    std::string name;
    std::string type;
    int64_t geom_id = 0;
    Vec3 t = v3(0,0,0);
    Vec3 r = v3(0,0,0);
    Vec3 s = v3(1,1,1);
};

struct Reader {
    const uint8_t* d = NULL;
    size_t n = 0;
    bool is64 = false;
    uint32_t ver = 0;
};

static inline uint8_t rd_u8(const Reader& r, size_t off){ return (off<r.n) ? r.d[off] : 0; }
static inline uint32_t rd_u32(const Reader& r, size_t off){
    if(off + 4 > r.n) return 0;
    return (uint32_t)r.d[off] | ((uint32_t)r.d[off+1]<<8) | ((uint32_t)r.d[off+2]<<16) | ((uint32_t)r.d[off+3]<<24);
}
static inline int32_t rd_i32(const Reader& r, size_t off){ return (int32_t)rd_u32(r, off); }
static inline uint64_t rd_u64(const Reader& r, size_t off){
    if(off + 8 > r.n) return 0;
    uint64_t v = 0;
    for(int i=0;i<8;i++) v |= (uint64_t)r.d[off+i] << (8*i);
    return v;
}
static inline int64_t rd_i64(const Reader& r, size_t off){ return (int64_t)rd_u64(r, off); }
static inline double rd_f64(const Reader& r, size_t off){
    uint64_t bits = rd_u64(r, off);
    double d;
    memcpy(&d, &bits, sizeof(d));
    return d;
}

static bool rd_string_prop(const Reader& r, size_t& off, std::string& out){

    uint32_t len = rd_u32(r, off);
    off += 4;
    if(off + len > r.n) return false;
    out.assign((const char*)r.d + off, (size_t)len);
    off += len;
    return true;
}

[[maybe_unused]] static bool rd_scalar_prop_skip(const Reader& r, char type, size_t& off){
    (void)r;
    switch(type){
        case 'Y': off += 2; return true;
        case 'C': off += 1; return true;
        case 'I': off += 4; return true;
        case 'F': off += 4; return true;
        case 'D': off += 8; return true;
        case 'L': off += 8; return true;
        default: return false;
    }
}

static bool rd_array_prop(const Reader& r, char type, size_t& off, std::vector<uint8_t>& out_raw, size_t elem_size){
    (void)type;
    uint32_t length = rd_u32(r, off); off += 4;
    uint32_t encoding = rd_u32(r, off); off += 4;
    uint32_t comp_len = rd_u32(r, off); off += 4;
    size_t out_bytes = (size_t)length * elem_size;
    out_raw.clear();
    out_raw.resize(out_bytes);

    if(encoding == 0){
        if(off + out_bytes > r.n) return false;
        memcpy(out_raw.data(), r.d + off, out_bytes);
        off += out_bytes;
        return true;
    }

    if(encoding == 1){
        if(off + comp_len > r.n) return false;
        uLongf dst_len = (uLongf)out_bytes;
        int zr = uncompress((Bytef*)out_raw.data(), &dst_len, (const Bytef*)r.d + off, (uLong)comp_len);
        off += comp_len;
        if(zr != Z_OK || (size_t)dst_len != out_bytes) return false;
        return true;
    }

    return false;
}

struct NodeHeader {
    uint64_t end_off;
    uint64_t num_props;
    uint64_t prop_list_len;
    std::string name;
    size_t content_off;
};

static bool read_node_header(const Reader& r, size_t off, NodeHeader& h){
    uint64_t end_off=0, num_props=0, prop_list_len=0;
    if(r.is64){
        end_off = rd_u64(r, off); off += 8;
        num_props = rd_u64(r, off); off += 8;
        prop_list_len = rd_u64(r, off); off += 8;
    }else{
        end_off = (uint64_t)rd_u32(r, off); off += 4;
        num_props = (uint64_t)rd_u32(r, off); off += 4;
        prop_list_len = (uint64_t)rd_u32(r, off); off += 4;
    }
    uint8_t name_len = rd_u8(r, off); off += 1;
    if(end_off == 0) return false;
    if(off + name_len > r.n) return false;
    h.end_off = end_off;
    h.num_props = num_props;
    h.prop_list_len = prop_list_len;
    h.name.assign((const char*)r.d + off, (size_t)name_len);
    off += name_len;
    h.content_off = off + (size_t)prop_list_len;
    return true;
}

static std::string strip_prefix(const std::string& s){
    std::string t = s;

    size_t nul = t.find('\0');
    if(nul != std::string::npos) t = t.substr(0, nul);

    size_t p = t.find("::");
    if(p != std::string::npos) t = t.substr(p+2);

    while(!t.empty()){
        char c = t.back();
        if(c==' ' || c=='\t' || c=='\r' || c=='\n') t.pop_back();
        else break;
    }
    return t;
}

static bool str_icontains(const std::string& hay, const char* needle){
    if(!needle || !needle[0]) return false;
    std::string h = hay;
    for(char& c : h) c = (char)tolower((unsigned char)c);
    std::string n = needle;
    for(char& c : n) c = (char)tolower((unsigned char)c);
    return h.find(n) != std::string::npos;
}

[[maybe_unused]] static UNUSED_STATIC_FN void world_push_marker(World* w, const std::string& name, const Vec3& pos,
                              const Vec3& scale, const Vec3& forward){
    if(!w) return;
    if(w->marker_count + 1 > w->marker_cap){
        size_t nc = w->marker_cap ? (w->marker_cap * 2) : 16;
        WorldMarker* nm = (WorldMarker*)realloc(w->markers, nc * sizeof(WorldMarker));
        if(!nm) return;
        w->markers = nm;
        w->marker_cap = nc;
    }
    WorldMarker* m = &w->markers[w->marker_count++];
    memset(m, 0, sizeof(*m));

    strncpy(m->name, name.c_str(), sizeof(m->name)-1);
    m->pos = pos;
    m->scale = scale;
    m->forward = forward;
}

[[maybe_unused]] static bool parse_room_id(const std::string& name, int& out_id){

    if(name.size() < 7) return false;
    if(!(name[0]=='r' || name[0]=='R')) return false;
    if(!(name[1]=='o' || name[1]=='O')) return false;
    if(!(name[2]=='o' || name[2]=='O')) return false;
    if(!(name[3]=='m' || name[3]=='M')) return false;
    char c4 = name[4], c5 = name[5], c6 = name[6];
    if(c4<'0' || c4>'9' || c5<'0' || c5>'9' || c6<'0' || c6>'9') return false;
    int id = (c4-'0')*100 + (c5-'0')*10 + (c6-'0');
    if(id < 1 || id > 999) return false;
    out_id = id;
    return true;
}

static void parse_globalsettings(const Reader& r, size_t node_start, const NodeHeader& h){
    (void)node_start;

    AxisConv ax;
    ax.coord_axis = 0; ax.coord_sign = +1;
    ax.up_axis    = 1; ax.up_sign    = +1;
    ax.front_axis = 2; ax.front_sign = +1;
    ax.valid = false;

    size_t off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, off, ch)) break;
        if(ch.end_off <= off || ch.end_off > r.n) break;

        if(ch.name == "Properties70"){
            size_t poff = ch.content_off;
            while(true){
                NodeHeader p;
                if(!read_node_header(r, poff, p)) break;
                if(p.end_off <= poff || p.end_off > r.n) break;

                if(p.name == "P"){
                    size_t pcur = poff;
                    if(r.is64){ pcur += 8+8+8+1 + p.name.size(); }
                    else { pcur += 4+4+4+1 + p.name.size(); }

                    std::string pname;
                    if(rd_u8(r, pcur) == 'S'){
                        pcur += 1;
                        rd_string_prop(r, pcur, pname);
                    }

                    for(int i=0;i<3;i++){
                        if(rd_u8(r, pcur) == 'S'){
                            pcur += 1;
                            std::string tmp;
                            rd_string_prop(r, pcur, tmp);
                        }
                    }

int ival = 0;
double dval = 0.0;
bool has_dval = false;
char vt = (char)rd_u8(r, pcur);
if(vt == 'I'){
    pcur += 1;
    ival = rd_i32(r, pcur);
}else if(vt == 'L'){
    pcur += 1;
    ival = (int)rd_i64(r, pcur);
}else if(vt == 'D'){

    pcur += 1;
    dval = rd_f64(r, pcur);
    has_dval = true;
    ival = (int)dval;
}

if(pname == "UnitScaleFactor" && has_dval){
    if(dval > 0.000001 && dval < 1000000.0){
        g_unit_scale = (float)(dval / 100.0);
    }
}

                    if(pname == "CoordAxis") ax.coord_axis = ival, ax.valid = true;
                    else if(pname == "CoordAxisSign") ax.coord_sign = (ival<0)?-1:+1, ax.valid = true;
                    else if(pname == "UpAxis") ax.up_axis = ival, ax.valid = true;
                    else if(pname == "UpAxisSign") ax.up_sign = (ival<0)?-1:+1, ax.valid = true;
                    else if(pname == "FrontAxis") ax.front_axis = ival, ax.valid = true;
                    else if(pname == "FrontAxisSign") ax.front_sign = (ival<0)?-1:+1, ax.valid = true;
                }

                poff = (size_t)p.end_off;
            }
        }

        off = (size_t)ch.end_off;
    }

    if(ax.valid){
        const bool axes_ok =
            (ax.coord_axis >= 0 && ax.coord_axis <= 2) &&
            (ax.up_axis    >= 0 && ax.up_axis    <= 2) &&
            (ax.front_axis >= 0 && ax.front_axis <= 2) &&
            (ax.coord_axis != ax.up_axis) && (ax.coord_axis != ax.front_axis) && (ax.up_axis != ax.front_axis);
        if(axes_ok){
            g_axis = ax;
            g_axis.valid = true;
        }else{

            g_axis.coord_axis = 0; g_axis.coord_sign = +1;
            g_axis.up_axis    = 1; g_axis.up_sign    = +1;
            g_axis.front_axis = 2; g_axis.front_sign = +1;
            g_axis.valid = true;
        }
    }else{

        g_axis.coord_axis = 0; g_axis.coord_sign = +1;
        g_axis.up_axis    = 1; g_axis.up_sign    = +1;
        g_axis.front_axis = 2; g_axis.front_sign = +1;
        g_axis.valid = false;
    }
}

static Vec3 apply_xform(const Vec3& p, const FbxModel& m){
    Vec3 q = v3(p.x * m.s.x, p.y * m.s.y, p.z * m.s.z);

    float rx = m.r.x * (float)KR_PI_F / 180.0f;
    float ry = m.r.y * (float)KR_PI_F / 180.0f;
    float rz = m.r.z * (float)KR_PI_F / 180.0f;

    {
        float cy = cosf(rx), sy = sinf(rx);
        float y = q.y*cy - q.z*sy;
        float z = q.y*sy + q.z*cy;
        q.y = y; q.z = z;
    }

    {
        float cx = cosf(ry), sx = sinf(ry);
        float x = q.x*cx + q.z*sx;
        float z = -q.x*sx + q.z*cx;
        q.x = x; q.z = z;
    }

    {
        float cz = cosf(rz), sz = sinf(rz);
        float x = q.x*cz - q.y*sz;
        float y = q.x*sz + q.y*cz;
        q.x = x; q.y = y;
    }

    Vec3 out = v3_add(q, m.t);
    out = v3(out.x * g_unit_scale, out.y * g_unit_scale, out.z * g_unit_scale);
    return fbx_to_engine(out);
}

[[maybe_unused]] static UNUSED_STATIC_FN Vec3 apply_local_scaled(const Vec3& p, const FbxModel& m){
    // Apply only non-uniform scale, unit conversion, and axis conversion.
    // Rotation is handled as yaw at runtime so doors can move as entities.
    Vec3 q = v3(p.x * m.s.x, p.y * m.s.y, p.z * m.s.z);
    q = v3(q.x * g_unit_scale, q.y * g_unit_scale, q.z * g_unit_scale);
    return fbx_to_engine(q);
}

static void parse_geometry_node(const Reader& r, size_t node_start, const NodeHeader& h, FbxGeom& g){

    size_t off = node_start;

    if(r.is64){ off += 8+8+8+1 + h.name.size(); }
    else { off += 4+4+4+1 + h.name.size(); }

    if(rd_u8(r, off) == 'L'){ off += 1; g.id = rd_i64(r, off); off += 8; }
    else return;

    if(rd_u8(r, off) == 'S'){
        off += 1;
        std::string tmp;
        if(!rd_string_prop(r, off, tmp)) return;
    }

    if(rd_u8(r, off) == 'S'){
        off += 1;
        std::string tmp;
        if(!rd_string_prop(r, off, tmp)) return;
    }

    size_t child_off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, child_off, ch)) break;
        if(ch.end_off <= child_off || ch.end_off > r.n) break;

        size_t poff = child_off;
        if(r.is64){ poff += 8+8+8+1 + ch.name.size(); }
        else { poff += 4+4+4+1 + ch.name.size(); }

        if(ch.name == "Vertices"){
            if(rd_u8(r, poff) == 'd'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'd', poff, raw, 8)){
                    size_t count = raw.size()/8;
                    g.vertices.resize(count);
                    memcpy(g.vertices.data(), raw.data(), raw.size());
                }
            }
        }else if(ch.name == "PolygonVertexIndex"){
            if(rd_u8(r, poff) == 'i'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'i', poff, raw, 4)){
                    size_t count = raw.size()/4;
                    g.poly_vtx.resize(count);
                    memcpy(g.poly_vtx.data(), raw.data(), raw.size());
                }
            }
        }else if(ch.name == "LayerElementUV"){

            if(g.uvs.empty() && g.uv_index.empty()){
                size_t uv_child = ch.content_off;
                while(true){
                    NodeHeader uvn;
                    if(!read_node_header(r, uv_child, uvn)) break;
                    if(uvn.end_off <= uv_child || uvn.end_off > r.n) break;
                    size_t uoff = uv_child;
                    if(r.is64){ uoff += 8+8+8+1 + uvn.name.size(); }
                    else { uoff += 4+4+4+1 + uvn.name.size(); }

                    if(uvn.name == "UV"){
                        if(rd_u8(r, uoff) == 'd'){
                            uoff += 1;
                            std::vector<uint8_t> raw;
                            if(rd_array_prop(r, 'd', uoff, raw, 8)){
                                size_t count = raw.size()/8;
                                g.uvs.resize(count);
                                memcpy(g.uvs.data(), raw.data(), raw.size());
                            }
                        }
                    }else if(uvn.name == "UVIndex"){
                        if(rd_u8(r, uoff) == 'i'){
                            uoff += 1;
                            std::vector<uint8_t> raw;
                            if(rd_array_prop(r, 'i', uoff, raw, 4)){
                                size_t count = raw.size()/4;
                                g.uv_index.resize(count);
                                memcpy(g.uv_index.data(), raw.data(), raw.size());
                            }
                        }
                    }else if(uvn.name == "MappingInformationType"){
                        if(rd_u8(r, uoff) == 'S'){
                            uoff += 1;
                            rd_string_prop(r, uoff, g.uv_mapping);
                        }
                    }else if(uvn.name == "ReferenceInformationType"){
                        if(rd_u8(r, uoff) == 'S'){
                            uoff += 1;
                            rd_string_prop(r, uoff, g.uv_ref);
                        }
                    }

                    uv_child = (size_t)uvn.end_off;
                }
            }
        }

        child_off = (size_t)ch.end_off;
    }
}

static void parse_model_node(const Reader& r, size_t node_start, const NodeHeader& h, FbxModel& m){

    size_t off = node_start;
    if(r.is64){ off += 8+8+8+1 + h.name.size(); }
    else { off += 4+4+4+1 + h.name.size(); }

    if(rd_u8(r, off) == 'L'){ off += 1; m.id = rd_i64(r, off); off += 8; }
    else return;

    std::string raw_name;
    if(rd_u8(r, off) == 'S'){
        off += 1;
        if(!rd_string_prop(r, off, raw_name)) return;
        m.name = strip_prefix(raw_name);
    }

    if(rd_u8(r, off) == 'S'){
        off += 1;
        std::string tmp;
        rd_string_prop(r, off, tmp);
        m.type = tmp;
    }

    size_t child_off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, child_off, ch)) break;
        if(ch.end_off <= child_off || ch.end_off > r.n) break;

        if(ch.name == "Properties70"){
            size_t po = ch.content_off;
            while(true){
                NodeHeader pn;
                if(!read_node_header(r, po, pn)) break;
                if(pn.end_off <= po || pn.end_off > r.n) break;
                if(pn.name == "P"){
                    size_t pof = po;
                    if(r.is64){ pof += 8+8+8+1 + pn.name.size(); }
                    else { pof += 4+4+4+1 + pn.name.size(); }

                    std::string pname;
                    if(rd_u8(r, pof) == 'S'){
                        pof += 1;
                        rd_string_prop(r, pof, pname);
                    }

                    for(int k=0;k<3;k++){
                        char t = (char)rd_u8(r, pof);
                        if(t == 'S'){
                            pof += 1;
                            std::string tmp;
                            rd_string_prop(r, pof, tmp);
                        }else{
                            break;
                        }
                    }

                    double v0=0,v1=0,v2=0;
                    int got = 0;
                    for(int k=0;k<3;k++){
                        char t = (char)rd_u8(r, pof);
                        if(t == 'D'){
                            pof += 1;
                            if(pof + 8 > r.n) break;
                            uint64_t bits = rd_u64(r, pof);
                            double dv;
                            memcpy(&dv, &bits, 8);
                            if(k==0) v0 = dv;
                            if(k==1) v1 = dv;
                            if(k==2) v2 = dv;
                            pof += 8;
                            got++;
                        }else{
                            break;
                        }
                    }

                    if(got >= 3){
                        if(pname == "Lcl Translation") m.t = v3((float)v0, (float)v1, (float)v2);
                        else if(pname == "Lcl Rotation") m.r = v3((float)v0, (float)v1, (float)v2);
                        else if(pname == "Lcl Scaling") m.s = v3((float)v0, (float)v1, (float)v2);
                    }
                }
                po = (size_t)pn.end_off;
            }
        }

        child_off = (size_t)ch.end_off;
    }
}

static void parse_objects(const Reader& r, size_t start, const NodeHeader& h,
                          std::vector<FbxGeom>& geoms,
                          std::vector<FbxModel>& models){
    (void)start;
    size_t off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, off, ch)) break;
        if(ch.end_off <= off || ch.end_off > r.n) break;

        if(ch.name == "Geometry"){
            FbxGeom g;
            parse_geometry_node(r, off, ch, g);
            if(g.id != 0 && !g.vertices.empty() && !g.poly_vtx.empty()){
                geoms.push_back(std::move(g));
            }
        }else if(ch.name == "Model"){
            FbxModel m;
            parse_model_node(r, off, ch, m);
            if(m.id != 0 && !m.name.empty()){
                models.push_back(std::move(m));
            }
        }

        off = (size_t)ch.end_off;
    }
}

static void parse_connections(const Reader& r, size_t start, const NodeHeader& h,
                              const std::vector<FbxGeom>& geoms,
                              std::vector<FbxModel>& models){
    (void)start;
    auto is_geom = [&](int64_t id)->bool{
        for(const auto& g : geoms) if(g.id == id) return true;
        return false;
    };

    auto is_model = [&](int64_t id)->int{
        for(size_t i=0;i<models.size();++i) if(models[i].id == id) return (int)i;
        return -1;
    };

    size_t off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, off, ch)) break;
        if(ch.end_off <= off || ch.end_off > r.n) break;

        if(ch.name == "C"){
            size_t po = off;
            if(r.is64){ po += 8+8+8+1 + ch.name.size(); }
            else { po += 4+4+4+1 + ch.name.size(); }

            std::string ctype;
            if(rd_u8(r, po) == 'S'){
                po += 1;
                rd_string_prop(r, po, ctype);
            }

            if(ctype == "OO"){
                int64_t a=0,b=0;
                if(rd_u8(r, po) == 'L'){ po += 1; a = rd_i64(r, po); po += 8; }
                if(rd_u8(r, po) == 'L'){ po += 1; b = rd_i64(r, po); po += 8; }

                int mi = is_model(a);
                if(mi >= 0 && is_geom(b)) models[(size_t)mi].geom_id = b;
                mi = is_model(b);
                if(mi >= 0 && is_geom(a)) models[(size_t)mi].geom_id = a;
            }
        }

        off = (size_t)ch.end_off;
    }
}

extern "C" bool world_load_fbx_map(World* w, const char* fbx_path){
    (void)w; (void)fbx_path;
    // FBX map loading has been removed. Use OBJ/MTL maps via world_load_obj_map().
    return false;
}


static bool name_looks_like_helper(const std::string& n){

    return str_icontains(n, "armature") || str_icontains(n, "skeleton") || str_icontains(n, "bone");
}

extern "C" bool fbx_load_static_mesh_single(Mesh* out_mesh,
                                            const char* fbx_path,
                                            const char* bmp_texture_path,
                                            float* out_model_height)
{
    if(out_model_height) *out_model_height = 0.0f;
    if(!out_mesh || !fbx_path || !bmp_texture_path) return false;
    mesh_free(out_mesh);

    std::vector<uint8_t> bytes;
    if(!read_file_all(fbx_path, bytes)) return false;

    const char sig[] = "Kaydara FBX Binary";
    if(bytes.size() < 32) return false;
    if(memcmp(bytes.data(), sig, strlen(sig)) != 0) return false;

    Reader r;
    r.d = bytes.data();
    r.n = bytes.size();
    r.ver = rd_u32(r, 23);
    r.is64 = (r.ver >= 7500);

    size_t off = 27;
    std::vector<FbxGeom> geoms;
    std::vector<FbxModel> models;

    while(true){
        NodeHeader nh;
        if(!read_node_header(r, off, nh)) break;
        if(nh.end_off <= off || nh.end_off > r.n) break;

        if(nh.name == "GlobalSettings"){
            parse_globalsettings(r, off, nh);
        }else if(nh.name == "Objects"){
            parse_objects(r, off, nh, geoms, models);
        }
        off = (size_t)nh.end_off;
    }

    off = 27;
    while(true){
        NodeHeader nh;
        if(!read_node_header(r, off, nh)) break;
        if(nh.end_off <= off || nh.end_off > r.n) break;
        if(nh.name == "Connections"){
            parse_connections(r, off, nh, geoms, models);
        }
        off = (size_t)nh.end_off;
    }

    int pick = -1;
    for(size_t i=0;i<models.size();++i){
        if(models[i].geom_id == 0) continue;
        if(name_looks_like_helper(models[i].name)) continue;
        pick = (int)i;
        break;
    }
    if(pick < 0){
        for(size_t i=0;i<models.size();++i){
            if(models[i].geom_id != 0){ pick = (int)i; break; }
        }
    }
    if(pick < 0) return false;

    const FbxModel& m = models[(size_t)pick];
    const FbxGeom* g = NULL;
    for(const auto& gg : geoms){
        if(gg.id == m.geom_id){ g = &gg; break; }
    }
    if(!g) return false;

    out_mesh->textures = (Texture*)calloc(1, sizeof(Texture));
    if(!out_mesh->textures) return false;
    out_mesh->texture_count = 1;
    if(!tex_load_bmp(&out_mesh->textures[0], bmp_texture_path)){
        mesh_free(out_mesh);
        return false;
    }

    size_t vcount = g->vertices.size() / 3;
    if(vcount == 0 || g->poly_vtx.empty()){
        mesh_free(out_mesh);
        return false;
    }

    const bool have_uvs = (!g->uvs.empty());
    const bool by_pv = (g->uv_mapping.empty() || g->uv_mapping == "ByPolygonVertex");
    const bool by_vert = (g->uv_mapping == "ByVertice" || g->uv_mapping == "ByVertex");
    const bool ref_direct = (g->uv_ref == "Direct");
    const bool ref_i2d = (g->uv_ref.empty() || g->uv_ref == "IndexToDirect");

    auto fetch_uv = [&](int32_t vi, int32_t uvid, size_t pv_index)->Vec2 {
        if(!have_uvs) return v2(0,0);
        size_t uvcount = g->uvs.size()/2;
        size_t use = 0;
        if(by_pv){
            if(ref_direct){
                use = pv_index;
            }else if(ref_i2d){
                if(uvid < 0) return v2(0,0);
                use = (size_t)uvid;
            }else{
                use = pv_index;
            }
        }else if(by_vert){
            if(vi < 0) return v2(0,0);
            use = (size_t)vi;
        }else{
            if(ref_i2d && uvid >= 0) use = (size_t)uvid;
            else if(vi >= 0) use = (size_t)vi;
            else use = pv_index;
        }
        if(use >= uvcount) return v2(0,0);
        return v2((float)g->uvs[use*2+0], (float)g->uvs[use*2+1]);
    };

    std::vector<int32_t> face_vi;
    std::vector<int32_t> face_uvi;
    face_vi.reserve(8);
    face_uvi.reserve(8);

    std::vector<Tri3D> tris;
    tris.reserve(g->poly_vtx.size() / 3);

    Vec3 bb_min = v3(+1e30f,+1e30f,+1e30f);
    Vec3 bb_max = v3(-1e30f,-1e30f,-1e30f);

    for(size_t i=0; i<g->poly_vtx.size(); ++i){
        int32_t idx = g->poly_vtx[i];
        bool end = (idx < 0);
        int32_t vi = end ? (-idx - 1) : idx;
        face_vi.push_back(vi);

        // FBX UVs: UVIndex is usually aligned with the polygon-vertex stream.
        // Keep a parallel stream so triangulation can fetch correct UVs.
        int32_t uvi = -1;
        if(!g->uv_index.empty() && i < g->uv_index.size()){
            uvi = g->uv_index[i];
        }
        face_uvi.push_back(uvi);

        if(end){
            if(face_vi.size() >= 3){
                for(size_t k=1; k+1<face_vi.size(); ++k){
                    int32_t i0 = face_vi[0];
                    int32_t i1 = face_vi[k];
                    int32_t i2 = face_vi[k+1];
                    if(i0 < 0 || i1 < 0 || i2 < 0) continue;
                    if((size_t)i0 >= vcount || (size_t)i1 >= vcount || (size_t)i2 >= vcount) continue;

                    Vec3 p0 = v3((float)g->vertices[(size_t)i0*3+0], (float)g->vertices[(size_t)i0*3+1], (float)g->vertices[(size_t)i0*3+2]);
                    Vec3 p1 = v3((float)g->vertices[(size_t)i1*3+0], (float)g->vertices[(size_t)i1*3+1], (float)g->vertices[(size_t)i1*3+2]);
                    Vec3 p2 = v3((float)g->vertices[(size_t)i2*3+0], (float)g->vertices[(size_t)i2*3+1], (float)g->vertices[(size_t)i2*3+2]);

                    p0 = apply_xform(p0, m);
                    p1 = apply_xform(p1, m);
                    p2 = apply_xform(p2, m);

                    Vec2 uv0 = fetch_uv(i0, face_uvi[0], i - (face_vi.size()-1));
                    Vec2 uv1 = fetch_uv(i1, face_uvi[k], i - (face_vi.size()-1) + k);
                    Vec2 uv2 = fetch_uv(i2, face_uvi[k+1], i - (face_vi.size()-1) + (k+1));

                    Tri3D t;
                    t.p0 = p0; t.p1 = p1; t.p2 = p2;
                    t.uv0 = uv0; t.uv1 = uv1; t.uv2 = uv2;
                    t.tex = &out_mesh->textures[0];
                    t.wrap = true;
                    t.ztest = true;
                    tris.push_back(t);

                    bb_min.x = fminf(bb_min.x, fminf(p0.x, fminf(p1.x, p2.x)));
                    bb_min.y = fminf(bb_min.y, fminf(p0.y, fminf(p1.y, p2.y)));
                    bb_min.z = fminf(bb_min.z, fminf(p0.z, fminf(p1.z, p2.z)));
                    bb_max.x = fmaxf(bb_max.x, fmaxf(p0.x, fmaxf(p1.x, p2.x)));
                    bb_max.y = fmaxf(bb_max.y, fmaxf(p0.y, fmaxf(p1.y, p2.y)));
                    bb_max.z = fmaxf(bb_max.z, fmaxf(p0.z, fmaxf(p1.z, p2.z)));
                }
            }
            face_vi.clear();
            face_uvi.clear();
        }
    }

    if(tris.empty()){
        mesh_free(out_mesh);
        return false;
    }

    Vec3 center_xz = v3((bb_min.x + bb_max.x)*0.5f, bb_min.y, (bb_min.z + bb_max.z)*0.5f);
    for(Tri3D& t : tris){
        t.p0 = v3_sub(t.p0, center_xz);
        t.p1 = v3_sub(t.p1, center_xz);
        t.p2 = v3_sub(t.p2, center_xz);
    }

    const float height = (bb_max.y - bb_min.y);
    if(out_model_height) *out_model_height = height;

    out_mesh->tris = (Tri3D*)malloc(sizeof(Tri3D) * tris.size());
    if(!out_mesh->tris){
        mesh_free(out_mesh);
        return false;
    }
    memcpy(out_mesh->tris, tris.data(), sizeof(Tri3D) * tris.size());
    out_mesh->tri_count = tris.size();

    out_mesh->bbox_min = v3(bb_min.x - center_xz.x, 0.0f, bb_min.z - center_xz.z);
    out_mesh->bbox_max = v3(bb_max.x - center_xz.x, height, bb_max.z - center_xz.z);
    out_mesh->muzzle_model = v3(0, height*0.75f, 0);
    return true;
}

static bool name_ieq(const std::string& a, const char* b){
    if(!b) return false;
    const size_t na = a.size();
    const size_t nb = strlen(b);
    if(na != nb) return false;
    for(size_t i=0;i<na;i++){
        const char ca = (char)tolower((unsigned char)a[i]);
        const char cb = (char)tolower((unsigned char)b[i]);
        if(ca != cb) return false;
    }
    return true;
}

extern "C" bool fbx_load_static_mesh_named_sharedtex_raw(Mesh* out_mesh,
                                                         const char* fbx_path,
                                                         const Texture* shared_tex,
                                                         const char* model_name,
                                                         Vec3* out_bb_min,
                                                         Vec3* out_bb_max)
{
    if(out_bb_min) *out_bb_min = v3(0,0,0);
    if(out_bb_max) *out_bb_max = v3(0,0,0);
    if(!out_mesh || !fbx_path || !shared_tex) return false;
    mesh_free(out_mesh);

    std::vector<uint8_t> bytes;
    if(!read_file_all(fbx_path, bytes)) return false;

    const char sig[] = "Kaydara FBX Binary";
    if(bytes.size() < 32) return false;
    if(memcmp(bytes.data(), sig, strlen(sig)) != 0) return false;

    Reader r;
    r.d = bytes.data();
    r.n = bytes.size();
    r.ver = rd_u32(r, 23);
    r.is64 = (r.ver >= 7500);

    size_t off = 27;
    std::vector<FbxGeom> geoms;
    std::vector<FbxModel> models;

    while(true){
        NodeHeader nh;
        if(!read_node_header(r, off, nh)) break;
        if(nh.end_off <= off || nh.end_off > r.n) break;

        if(nh.name == "GlobalSettings"){
            parse_globalsettings(r, off, nh);
        }else if(nh.name == "Objects"){
            parse_objects(r, off, nh, geoms, models);
        }
        off = (size_t)nh.end_off;
    }

    off = 27;
    while(true){
        NodeHeader nh;
        if(!read_node_header(r, off, nh)) break;
        if(nh.end_off <= off || nh.end_off > r.n) break;
        if(nh.name == "Connections"){
            parse_connections(r, off, nh, geoms, models);
        }
        off = (size_t)nh.end_off;
    }

    int pick = -1;
    if(model_name && model_name[0]){
        for(size_t i=0;i<models.size();++i){
            if(models[i].geom_id == 0) continue;
            if(name_looks_like_helper(models[i].name)) continue;
            if(name_ieq(models[i].name, model_name)){
                pick = (int)i;
                break;
            }
        }

        if(pick < 0){
            for(size_t i=0;i<models.size();++i){
                if(models[i].geom_id == 0) continue;
                if(name_ieq(models[i].name, model_name)){
                    pick = (int)i;
                    break;
                }
            }
        }
    }
    if(pick < 0){
        for(size_t i=0;i<models.size();++i){
            if(models[i].geom_id == 0) continue;
            if(name_looks_like_helper(models[i].name)) continue;
            pick = (int)i;
            break;
        }
    }
    if(pick < 0){
        for(size_t i=0;i<models.size();++i){
            if(models[i].geom_id == 0) continue;
            pick = (int)i;
            break;
        }
    }
    if(pick < 0) return false;

    const FbxModel& m = models[(size_t)pick];
    const FbxGeom* g = NULL;
    for(const auto& gg : geoms){
        if(gg.id == m.geom_id){ g = &gg; break; }
    }
    if(!g) return false;

    size_t vcount = g->vertices.size() / 3;
    if(vcount == 0 || g->poly_vtx.empty()) return false;

    const bool have_uvs = (!g->uvs.empty());
    const bool by_pv = (g->uv_mapping.empty() || g->uv_mapping == "ByPolygonVertex");
    const bool by_vert = (g->uv_mapping == "ByVertice" || g->uv_mapping == "ByVertex");
    const bool ref_direct = (g->uv_ref == "Direct");
    const bool ref_i2d = (g->uv_ref.empty() || g->uv_ref == "IndexToDirect");

    auto fetch_uv = [&](int32_t vi, int32_t uvid, size_t pv_index)->Vec2 {
        if(!have_uvs) return v2(0,0);
        size_t uvcount = g->uvs.size()/2;
        size_t use = 0;
        if(by_pv){
            if(ref_direct){
                use = pv_index;
            }else if(ref_i2d){
                if(uvid < 0) return v2(0,0);
                use = (size_t)uvid;
            }else{
                use = pv_index;
            }
        }else if(by_vert){
            if(vi < 0) return v2(0,0);
            use = (size_t)vi;
        }else{
            if(ref_i2d && uvid >= 0) use = (size_t)uvid;
            else if(vi >= 0) use = (size_t)vi;
            else use = pv_index;
        }
        if(use >= uvcount) return v2(0,0);
        return v2((float)g->uvs[use*2+0], (float)g->uvs[use*2+1]);
    };

    std::vector<int32_t> face_vi;
    std::vector<int32_t> face_uvi;
    face_vi.reserve(8);
    face_uvi.reserve(8);

    std::vector<Tri3D> tris;
    tris.reserve(g->poly_vtx.size() / 3);

    Vec3 bb_min = v3(+1e30f,+1e30f,+1e30f);
    Vec3 bb_max = v3(-1e30f,-1e30f,-1e30f);

    for(size_t i=0; i<g->poly_vtx.size(); ++i){
        int32_t idx = g->poly_vtx[i];
        bool end = (idx < 0);
        int32_t vi = end ? (-idx - 1) : idx;
        face_vi.push_back(vi);

        // FBX UVIndex is commonly aligned with the polygon-vertex stream.
        // Keep a parallel stream so triangulation can fetch correct UVs.
        int32_t uvi = -1;
        if(!g->uv_index.empty() && i < g->uv_index.size()){
            uvi = g->uv_index[i];
        }
        face_uvi.push_back(uvi);

        if(end){
            if(face_vi.size() >= 3){
                for(size_t k=1; k+1<face_vi.size(); ++k){
                    int32_t i0 = face_vi[0];
                    int32_t i1 = face_vi[k];
                    int32_t i2 = face_vi[k+1];
                    if(i0 < 0 || i1 < 0 || i2 < 0) continue;
                    if((size_t)i0 >= vcount || (size_t)i1 >= vcount || (size_t)i2 >= vcount) continue;

                    Vec3 p0 = v3((float)g->vertices[(size_t)i0*3+0], (float)g->vertices[(size_t)i0*3+1], (float)g->vertices[(size_t)i0*3+2]);
                    Vec3 p1 = v3((float)g->vertices[(size_t)i1*3+0], (float)g->vertices[(size_t)i1*3+1], (float)g->vertices[(size_t)i1*3+2]);
                    Vec3 p2 = v3((float)g->vertices[(size_t)i2*3+0], (float)g->vertices[(size_t)i2*3+1], (float)g->vertices[(size_t)i2*3+2]);

                    p0 = apply_xform(p0, m);
                    p1 = apply_xform(p1, m);
                    p2 = apply_xform(p2, m);

                    Vec2 uv0 = fetch_uv(i0, face_uvi[0], i - (face_vi.size()-1));
                    Vec2 uv1 = fetch_uv(i1, face_uvi[k], i - (face_vi.size()-1) + k);
                    Vec2 uv2 = fetch_uv(i2, face_uvi[k+1], i - (face_vi.size()-1) + (k+1));

                    Tri3D t;
                    t.p0 = p0; t.p1 = p1; t.p2 = p2;
                    t.uv0 = uv0; t.uv1 = uv1; t.uv2 = uv2;
                    t.tex = shared_tex;
                    t.wrap = true;
                    t.ztest = true;
                    tris.push_back(t);

                    bb_min.x = fminf(bb_min.x, fminf(p0.x, fminf(p1.x, p2.x)));
                    bb_min.y = fminf(bb_min.y, fminf(p0.y, fminf(p1.y, p2.y)));
                    bb_min.z = fminf(bb_min.z, fminf(p0.z, fminf(p1.z, p2.z)));
                    bb_max.x = fmaxf(bb_max.x, fmaxf(p0.x, fmaxf(p1.x, p2.x)));
                    bb_max.y = fmaxf(bb_max.y, fmaxf(p0.y, fmaxf(p1.y, p2.y)));
                    bb_max.z = fmaxf(bb_max.z, fmaxf(p0.z, fmaxf(p1.z, p2.z)));
                }
            }
            face_vi.clear();
            face_uvi.clear();
        }
    }

    if(tris.empty()) return false;

    out_mesh->tris = (Tri3D*)malloc(sizeof(Tri3D) * tris.size());
    if(!out_mesh->tris){
        mesh_free(out_mesh);
        return false;
    }
    memcpy(out_mesh->tris, tris.data(), sizeof(Tri3D) * tris.size());
    out_mesh->tri_count = tris.size();

    out_mesh->textures = NULL;
    out_mesh->texture_count = 0;

    out_mesh->bbox_min = bb_min;
    out_mesh->bbox_max = bb_max;
    out_mesh->muzzle_model = v3(0, (bb_max.y - bb_min.y)*0.75f, 0);

    if(out_bb_min) *out_bb_min = bb_min;
    if(out_bb_max) *out_bb_max = bb_max;
    return true;
}

struct FbxDeformer {
    int64_t id = 0;
    std::string name;
    std::string type;
    std::vector<int32_t> indices;
    std::vector<double> weights;
    double transform[16] = {0};
    double transformLink[16] = {0};
    int64_t link_model_id = 0;
    int64_t skin_id = 0;
    int64_t geom_id = 0;
};

struct FbxAnimCurve {
    int64_t id = 0;
    std::vector<int64_t> key_time;
    std::vector<float>   key_value;
};

struct FbxAnimCurveNode {
    int64_t id = 0;
    std::string name;
    int64_t model_id = 0;
    int64_t curve_x = 0, curve_y = 0, curve_z = 0;
};

static bool parse_deformer_node(const Reader& r, size_t node_start, const NodeHeader& h, FbxDeformer& d){
    size_t off = node_start;
    if(r.is64){ off += 8+8+8+1 + h.name.size(); }
    else { off += 4+4+4+1 + h.name.size(); }

    if(rd_u8(r, off) != 'L') return false;
    off += 1;
    d.id = rd_i64(r, off); off += 8;

    if(rd_u8(r, off) == 'S'){
        off += 1;
        std::string raw;
        if(!rd_string_prop(r, off, raw)) return false;
        d.name = strip_prefix(raw);
    }
    if(rd_u8(r, off) == 'S'){
        off += 1;
        std::string raw;
        rd_string_prop(r, off, raw);
        d.type = raw;
    }

    size_t child_off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, child_off, ch)) break;
        if(ch.end_off <= child_off || ch.end_off > r.n) break;

        size_t poff = child_off;
        if(r.is64){ poff += 8+8+8+1 + ch.name.size(); }
        else { poff += 4+4+4+1 + ch.name.size(); }

        if(ch.name == "Indexes"){
            if(rd_u8(r, poff) == 'i'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'i', poff, raw, 4)){
                    d.indices.resize(raw.size()/4);
                    memcpy(d.indices.data(), raw.data(), raw.size());
                }
            }
        }else if(ch.name == "Weights"){
            if(rd_u8(r, poff) == 'd'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'd', poff, raw, 8)){
                    d.weights.resize(raw.size()/8);
                    memcpy(d.weights.data(), raw.data(), raw.size());
                }
            }
        }else if(ch.name == "Transform"){
            if(rd_u8(r, poff) == 'd'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'd', poff, raw, 8) && raw.size() >= 16*8){
                    memcpy(d.transform, raw.data(), 16*8);
                }
            }
        }else if(ch.name == "TransformLink"){
            if(rd_u8(r, poff) == 'd'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'd', poff, raw, 8) && raw.size() >= 16*8){
                    memcpy(d.transformLink, raw.data(), 16*8);
                }
            }
        }

        child_off = (size_t)ch.end_off;
    }

    return true;
}

static bool parse_animcurve_node(const Reader& r, size_t node_start, const NodeHeader& h, FbxAnimCurve& c){
    size_t off = node_start;
    if(r.is64){ off += 8+8+8+1 + h.name.size(); }
    else { off += 4+4+4+1 + h.name.size(); }

    if(rd_u8(r, off) != 'L') return false;
    off += 1;
    c.id = rd_i64(r, off); off += 8;

    size_t child_off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, child_off, ch)) break;
        if(ch.end_off <= child_off || ch.end_off > r.n) break;

        size_t poff = child_off;
        if(r.is64){ poff += 8+8+8+1 + ch.name.size(); }
        else { poff += 4+4+4+1 + ch.name.size(); }

        if(ch.name == "KeyTime"){
            if(rd_u8(r, poff) == 'l'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'l', poff, raw, 8)){
                    c.key_time.resize(raw.size()/8);
                    memcpy(c.key_time.data(), raw.data(), raw.size());
                }
            }
        }else if(ch.name == "KeyValueFloat"){
            if(rd_u8(r, poff) == 'f'){
                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'f', poff, raw, 4)){
                    c.key_value.resize(raw.size()/4);
                    memcpy(c.key_value.data(), raw.data(), raw.size());
                }
            }else if(rd_u8(r, poff) == 'd'){

                poff += 1;
                std::vector<uint8_t> raw;
                if(rd_array_prop(r, 'd', poff, raw, 8)){
                    size_t n = raw.size()/8;
                    c.key_value.resize(n);
                    const double* dv = (const double*)raw.data();
                    for(size_t i=0;i<n;i++) c.key_value[i] = (float)dv[i];
                }
            }
        }

        child_off = (size_t)ch.end_off;
    }
    return true;
}

static bool parse_animcurvenode_node(const Reader& r, size_t node_start, const NodeHeader& h, FbxAnimCurveNode& n){
    size_t off = node_start;
    if(r.is64){ off += 8+8+8+1 + h.name.size(); }
    else { off += 4+4+4+1 + h.name.size(); }

    if(rd_u8(r, off) != 'L') return false;
    off += 1;
    n.id = rd_i64(r, off); off += 8;

    std::string raw_name;
    if(rd_u8(r, off) == 'S'){
        off += 1;
        if(!rd_string_prop(r, off, raw_name)) return false;

        std::string stripped = strip_prefix(raw_name);
        n.name = stripped;
    }

    if(rd_u8(r, off) == 'S'){
        off += 1;
        std::string tmp;
        rd_string_prop(r, off, tmp);
    }
    return true;
}

struct Conn { std::string kind; int64_t a=0,b=0; std::string prop; };

static void parse_objects_anim(const Reader& r, size_t start, const NodeHeader& h,
                               std::vector<FbxGeom>& geoms,
                               std::vector<FbxModel>& models,
                               std::vector<FbxDeformer>& deformers,
                               std::vector<FbxAnimCurve>& curves,
                               std::vector<FbxAnimCurveNode>& curveNodes)
{
    (void)start;
    size_t child_off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, child_off, ch)) break;
        if(ch.end_off <= child_off || ch.end_off > r.n) break;

        if(ch.name == "Geometry"){
            FbxGeom g;
            parse_geometry_node(r, child_off, ch, g);
            if(g.id) geoms.push_back(std::move(g));
        }else if(ch.name == "Model"){
            FbxModel m;
            parse_model_node(r, child_off, ch, m);
            if(m.id) models.push_back(std::move(m));
        }else if(ch.name == "Deformer"){
            FbxDeformer d;
            if(parse_deformer_node(r, child_off, ch, d) && d.id) deformers.push_back(std::move(d));
        }else if(ch.name == "AnimationCurve"){
            FbxAnimCurve c;
            if(parse_animcurve_node(r, child_off, ch, c) && c.id) curves.push_back(std::move(c));
        }else if(ch.name == "AnimationCurveNode"){
            FbxAnimCurveNode n;
            if(parse_animcurvenode_node(r, child_off, ch, n) && n.id) curveNodes.push_back(std::move(n));
        }

        child_off = (size_t)ch.end_off;
    }
}

static void parse_connections_anim(const Reader& r, size_t node_start, const NodeHeader& h, std::vector<Conn>& out)
{
    size_t off = node_start;
    if(r.is64){ off += 8+8+8+1 + h.name.size(); }
    else { off += 4+4+4+1 + h.name.size(); }

    size_t child_off = h.content_off;
    while(true){
        NodeHeader ch;
        if(!read_node_header(r, child_off, ch)) break;
        if(ch.end_off <= child_off || ch.end_off > r.n) break;

        if(ch.name == "C"){
            size_t pof = child_off;
            if(r.is64){ pof += 8+8+8+1 + ch.name.size(); }
            else { pof += 4+4+4+1 + ch.name.size(); }

            if(rd_u8(r, pof) == 'S'){
                pof += 1;
                std::string kind;
                rd_string_prop(r, pof, kind);

                int64_t a=0,b=0;
                if(rd_u8(r, pof) == 'L'){ pof += 1; a = rd_i64(r, pof); pof += 8; }
                if(rd_u8(r, pof) == 'L'){ pof += 1; b = rd_i64(r, pof); pof += 8; }

                std::string prop;

                if(rd_u8(r, pof) == 'S'){
                    pof += 1;
                    rd_string_prop(r, pof, prop);
                }

                if(a && b){
                    Conn c;
                    c.kind = kind;
                    c.a = a;
                    c.b = b;
                    c.prop = prop;
                    out.push_back(std::move(c));
                }
            }
        }

        child_off = (size_t)ch.end_off;
    }
}

static int find_model_by_id(const std::vector<FbxModel>& ms, int64_t id){
    for(size_t i=0;i<ms.size();++i) if(ms[i].id == id) return (int)i;
    return -1;
}
static int find_geom_by_id(const std::vector<FbxGeom>& gs, int64_t id){
    for(size_t i=0;i<gs.size();++i) if(gs[i].id == id) return (int)i;
    return -1;
}
static int find_deformer_by_id(const std::vector<FbxDeformer>& ds, int64_t id){
    for(size_t i=0;i<ds.size();++i) if(ds[i].id == id) return (int)i;
    return -1;
}
static int find_curve_by_id(const std::vector<FbxAnimCurve>& cs, int64_t id){
    for(size_t i=0;i<cs.size();++i) if(cs[i].id == id) return (int)i;
    return -1;
}
static int find_curvenode_by_id(const std::vector<FbxAnimCurveNode>& ns, int64_t id){
    for(size_t i=0;i<ns.size();++i) if(ns[i].id == id) return (int)i;
    return -1;
}

struct M4 {
    float m[16];
};
static M4 m4_id(){
    M4 a{};
    a.m[0]=a.m[5]=a.m[10]=a.m[15]=1.0f;
    return a;
}
static M4 m4_mul(const M4& A, const M4& B){
    M4 R{};
    for(int r=0;r<4;r++){
        for(int c=0;c<4;c++){
            R.m[r*4+c] =
                A.m[r*4+0]*B.m[0*4+c] +
                A.m[r*4+1]*B.m[1*4+c] +
                A.m[r*4+2]*B.m[2*4+c] +
                A.m[r*4+3]*B.m[3*4+c];
        }
    }
    return R;
}
static Vec3 m4_p(const M4& A, Vec3 v){
    Vec3 r;
    r.x = A.m[0]*v.x + A.m[1]*v.y + A.m[2]*v.z + A.m[3];
    r.y = A.m[4]*v.x + A.m[5]*v.y + A.m[6]*v.z + A.m[7];
    r.z = A.m[8]*v.x + A.m[9]*v.y + A.m[10]*v.z + A.m[11];
    return r;
}
static M4 m4_inv(const M4& a){

    float inv[16];
    const float* m = a.m;
    inv[0] = m[5]  * m[10] * m[15] -
             m[5]  * m[11] * m[14] -
             m[9]  * m[6]  * m[15] +
             m[9]  * m[7]  * m[14] +
             m[13] * m[6]  * m[11] -
             m[13] * m[7]  * m[10];

    inv[4] = -m[4]  * m[10] * m[15] +
              m[4]  * m[11] * m[14] +
              m[8]  * m[6]  * m[15] -
              m[8]  * m[7]  * m[14] -
              m[12] * m[6]  * m[11] +
              m[12] * m[7]  * m[10];

    inv[8] = m[4]  * m[9] * m[15] -
             m[4]  * m[11] * m[13] -
             m[8]  * m[5] * m[15] +
             m[8]  * m[7] * m[13] +
             m[12] * m[5] * m[11] -
             m[12] * m[7] * m[9];

    inv[12] = -m[4]  * m[9] * m[14] +
               m[4]  * m[10] * m[13] +
               m[8]  * m[5] * m[14] -
               m[8]  * m[6] * m[13] -
               m[12] * m[5] * m[10] +
               m[12] * m[6] * m[9];

    inv[1] = -m[1]  * m[10] * m[15] +
              m[1]  * m[11] * m[14] +
              m[9]  * m[2] * m[15] -
              m[9]  * m[3] * m[14] -
              m[13] * m[2] * m[11] +
              m[13] * m[3] * m[10];

    inv[5] = m[0]  * m[10] * m[15] -
             m[0]  * m[11] * m[14] -
             m[8]  * m[2] * m[15] +
             m[8]  * m[3] * m[14] +
             m[12] * m[2] * m[11] -
             m[12] * m[3] * m[10];

    inv[9] = -m[0]  * m[9] * m[15] +
              m[0]  * m[11] * m[13] +
              m[8]  * m[1] * m[15] -
              m[8]  * m[3] * m[13] -
              m[12] * m[1] * m[11] +
              m[12] * m[3] * m[9];

    inv[13] = m[0]  * m[9] * m[14] -
              m[0]  * m[10] * m[13] -
              m[8]  * m[1] * m[14] +
              m[8]  * m[2] * m[13] +
              m[12] * m[1] * m[10] -
              m[12] * m[2] * m[9];

    inv[2] = m[1]  * m[6] * m[15] -
             m[1]  * m[7] * m[14] -
             m[5]  * m[2] * m[15] +
             m[5]  * m[3] * m[14] +
             m[13] * m[2] * m[7] -
             m[13] * m[3] * m[6];

    inv[6] = -m[0]  * m[6] * m[15] +
              m[0]  * m[7] * m[14] +
              m[4]  * m[2] * m[15] -
              m[4]  * m[3] * m[14] -
              m[12] * m[2] * m[7] +
              m[12] * m[3] * m[6];

    inv[10] = m[0]  * m[5] * m[15] -
              m[0]  * m[7] * m[13] -
              m[4]  * m[1] * m[15] +
              m[4]  * m[3] * m[13] +
              m[12] * m[1] * m[7] -
              m[12] * m[3] * m[5];

    inv[14] = -m[0]  * m[5] * m[14] +
               m[0]  * m[6] * m[13] +
               m[4]  * m[1] * m[14] -
               m[4]  * m[2] * m[13] -
               m[12] * m[1] * m[6] +
               m[12] * m[2] * m[5];

    inv[3] = -m[1] * m[6] * m[11] +
              m[1] * m[7] * m[10] +
              m[5] * m[2] * m[11] -
              m[5] * m[3] * m[10] -
              m[9] * m[2] * m[7] +
              m[9] * m[3] * m[6];

    inv[7] = m[0] * m[6] * m[11] -
             m[0] * m[7] * m[10] -
             m[4] * m[2] * m[11] +
             m[4] * m[3] * m[10] +
             m[8] * m[2] * m[7] -
             m[8] * m[3] * m[6];

    inv[11] = -m[0] * m[5] * m[11] +
               m[0] * m[7] * m[9] +
               m[4] * m[1] * m[11] -
               m[4] * m[3] * m[9] -
               m[8] * m[1] * m[7] +
               m[8] * m[3] * m[5];

    inv[15] = m[0] * m[5] * m[10] -
              m[0] * m[6] * m[9] -
              m[4] * m[1] * m[10] +
              m[4] * m[2] * m[9] +
              m[8] * m[1] * m[6] -
              m[8] * m[2] * m[5];

    float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if(fabsf(det) < 1e-9f){
        return m4_id();
    }
    det = 1.0f / det;

    M4 out{};
    for(int i=0;i<16;i++) out.m[i] = inv[i] * det;
    return out;
}

static M4 m4_trs(Vec3 t, Vec3 r_deg, Vec3 s){
    float rx = (float)(r_deg.x * (KR_PI_F/180.0));
    float ry = (float)(r_deg.y * (KR_PI_F/180.0));
    float rz = (float)(r_deg.z * (KR_PI_F/180.0));

    float cx=cosf(rx), sx=sinf(rx);
    float cy=cosf(ry), sy=sinf(ry);
    float cz=cosf(rz), sz=sinf(rz);

    M4 Rx = m4_id(); Rx.m[5]=cx; Rx.m[6]=-sx; Rx.m[9]=sx; Rx.m[10]=cx;
    M4 Ry = m4_id(); Ry.m[0]=cy; Ry.m[2]=sy; Ry.m[8]=-sy; Ry.m[10]=cy;
    M4 Rz = m4_id(); Rz.m[0]=cz; Rz.m[1]=-sz; Rz.m[4]=sz; Rz.m[5]=cz;
    M4 R = m4_mul(m4_mul(Rz,Ry),Rx);

    M4 S = m4_id(); S.m[0]=s.x; S.m[5]=s.y; S.m[10]=s.z;
    M4 T = m4_id(); T.m[3]=t.x; T.m[7]=t.y; T.m[11]=t.z;

    return m4_mul(T, m4_mul(R, S));
}

static float fbx_time_to_sec(int64_t t){

    return (float)((double)t / 46186158000.0);
}

static float sample_curve_axis(const FbxAnimCurve* c, float sec, float fallback){
    if(!c || c->key_time.empty() || c->key_value.empty()) return fallback;
    size_t n = c->key_time.size();
    if(n == 1) return c->key_value[0];
    float t0 = fbx_time_to_sec(c->key_time[0]);
    float tN = fbx_time_to_sec(c->key_time[n-1]);
    if(sec <= t0) return c->key_value[0];
    if(sec >= tN) return c->key_value[n-1];

    size_t k = 1;
    for(; k<n; ++k){
        if(sec < fbx_time_to_sec(c->key_time[k])) break;
    }
    if(k==0) return c->key_value[0];
    float ta = fbx_time_to_sec(c->key_time[k-1]);
    float tb = fbx_time_to_sec(c->key_time[k]);
    float va = c->key_value[k-1];
    float vb = c->key_value[k];
    float u = (sec - ta) / (tb - ta);
    if(u < 0) u = 0;
    if(u > 1) u = 1;
    return va + (vb - va)*u;
}

extern "C" bool fbx_load_skinned_anim_baked(FbxAnimBaked* out,
                                            const char* fbx_path,
                                            const char* bmp_texture_path,
                                            int bake_fps)
{
    if(!out || !fbx_path || !bmp_texture_path) return false;
    memset(out, 0, sizeof(*out));
    if(bake_fps <= 0) bake_fps = 20;

    FILE* f = fopen(fbx_path, "rb");
    if(!f) return false;
    fseek(f, 0, SEEK_END);
    long flen = ftell(f);
    fseek(f, 0, SEEK_SET);
    if(flen <= 0){ fclose(f); return false; }
    std::vector<uint8_t> buf((size_t)flen);
    if(fread(buf.data(), 1, (size_t)flen, f) != (size_t)flen){ fclose(f); return false; }
    fclose(f);

    const char sig[] = "Kaydara FBX Binary";
    if(buf.size() < 32) return false;
    if(memcmp(buf.data(), sig, strlen(sig)) != 0) return false;

    Reader r;
    r.d = buf.data();
    r.n = buf.size();
    r.ver = rd_u32(r, 23);
    r.is64 = (r.ver >= 7500);

    g_unit_scale = 1.0f;
    g_axis.valid = false;

    std::vector<FbxGeom> geoms;
    std::vector<FbxModel> models;
    std::vector<FbxDeformer> deformers;
    std::vector<FbxAnimCurve> curves;
    std::vector<FbxAnimCurveNode> curveNodes;
    std::vector<Conn> conns;

    size_t off = 27;
    while(true){
        NodeHeader h;
        if(!read_node_header(r, off, h)) break;
        if(h.end_off <= off || h.end_off > r.n) break;
        if(h.name.empty()) break;

        if(h.name == "GlobalSettings"){
            parse_globalsettings(r, off, h);
        }else if(h.name == "Objects"){
            parse_objects_anim(r, off, h, geoms, models, deformers, curves, curveNodes);
        }else if(h.name == "Connections"){
            parse_connections_anim(r, off, h, conns);
        }

        off = (size_t)h.end_off;
    }

    if(geoms.empty() || models.empty()){
        return false;
    }

    for(const Conn& c : conns){
        int mi = find_model_by_id(models, c.a);
        int gi = find_geom_by_id(geoms, c.b);
        if(mi >= 0 && gi >= 0){
            models[(size_t)mi].geom_id = geoms[(size_t)gi].id;
            continue;
        }
        mi = find_model_by_id(models, c.b);
        gi = find_geom_by_id(geoms, c.a);
        if(mi >= 0 && gi >= 0){
            models[(size_t)mi].geom_id = geoms[(size_t)gi].id;
            continue;
        }

        int diA = find_deformer_by_id(deformers, c.a);
        int diB = find_deformer_by_id(deformers, c.b);
        gi = find_geom_by_id(geoms, c.a);
        if(diB >= 0 && gi >= 0 && deformers[(size_t)diB].type == "Skin"){
            deformers[(size_t)diB].geom_id = geoms[(size_t)gi].id;
            continue;
        }
        gi = find_geom_by_id(geoms, c.b);
        if(diA >= 0 && gi >= 0 && deformers[(size_t)diA].type == "Skin"){
            deformers[(size_t)diA].geom_id = geoms[(size_t)gi].id;
            continue;
        }

        if(diA >= 0 && diB >= 0){
            if(deformers[(size_t)diA].type == "Cluster" && deformers[(size_t)diB].type == "Skin"){
                deformers[(size_t)diA].skin_id = deformers[(size_t)diB].id;
            }else if(deformers[(size_t)diB].type == "Cluster" && deformers[(size_t)diA].type == "Skin"){
                deformers[(size_t)diB].skin_id = deformers[(size_t)diA].id;
            }
            continue;
        }

        diA = find_deformer_by_id(deformers, c.a);
        mi = find_model_by_id(models, c.b);
        if(diA >= 0 && mi >= 0 && deformers[(size_t)diA].type == "Cluster"){
            deformers[(size_t)diA].link_model_id = models[(size_t)mi].id;
            continue;
        }
        diB = find_deformer_by_id(deformers, c.b);
        mi = find_model_by_id(models, c.a);
        if(diB >= 0 && mi >= 0 && deformers[(size_t)diB].type == "Cluster"){
            deformers[(size_t)diB].link_model_id = models[(size_t)mi].id;
            continue;
        }

        auto assign_curve_axis = [&](FbxAnimCurveNode& n, int64_t curve_id, const std::string& prop){
            if(prop.find("d|X") != std::string::npos || prop.find("|X") != std::string::npos){
                n.curve_x = curve_id;
                return true;
            }
            if(prop.find("d|Y") != std::string::npos || prop.find("|Y") != std::string::npos){
                n.curve_y = curve_id;
                return true;
            }
            if(prop.find("d|Z") != std::string::npos || prop.find("|Z") != std::string::npos){
                n.curve_z = curve_id;
                return true;
            }
            return false;
        };

        int ci = find_curve_by_id(curves, c.a);
        int cni = find_curvenode_by_id(curveNodes, c.b);
        if(ci >= 0 && cni >= 0){
            auto& n = curveNodes[(size_t)cni];
            const int64_t cid = curves[(size_t)ci].id;
            if(!assign_curve_axis(n, cid, c.prop)){

                if(n.curve_x==0) n.curve_x = cid;
                else if(n.curve_y==0) n.curve_y = cid;
                else if(n.curve_z==0) n.curve_z = cid;
            }
            continue;
        }
        ci = find_curve_by_id(curves, c.b);
        cni = find_curvenode_by_id(curveNodes, c.a);
        if(ci >= 0 && cni >= 0){
            auto& n = curveNodes[(size_t)cni];
            const int64_t cid = curves[(size_t)ci].id;
            if(!assign_curve_axis(n, cid, c.prop)){
                if(n.curve_x==0) n.curve_x = cid;
                else if(n.curve_y==0) n.curve_y = cid;
                else if(n.curve_z==0) n.curve_z = cid;
            }
            continue;
        }

        cni = find_curvenode_by_id(curveNodes, c.a);
        mi  = find_model_by_id(models, c.b);
        if(cni >= 0 && mi >= 0){
            curveNodes[(size_t)cni].model_id = models[(size_t)mi].id;
            if(!c.prop.empty()) curveNodes[(size_t)cni].name = c.prop;
            continue;
        }
        cni = find_curvenode_by_id(curveNodes, c.b);
        mi  = find_model_by_id(models, c.a);
        if(cni >= 0 && mi >= 0){
            curveNodes[(size_t)cni].model_id = models[(size_t)mi].id;
            if(!c.prop.empty()) curveNodes[(size_t)cni].name = c.prop;
            continue;
        }
    }

    int mesh_model_i = -1;
    int geom_i = -1;
    for(size_t i=0;i<models.size();++i){
        if(models[i].geom_id){
            mesh_model_i = (int)i;
            geom_i = find_geom_by_id(geoms, models[i].geom_id);
            if(geom_i >= 0) break;
        }
    }
    if(mesh_model_i < 0 || geom_i < 0) return false;
    const FbxModel& mesh_model = models[(size_t)mesh_model_i];
    const FbxGeom& g = geoms[(size_t)geom_i];
    if(g.vertices.empty() || g.poly_vtx.empty()) return false;

    std::vector<int> cluster_is;
    for(size_t i=0;i<deformers.size();++i){
        if(deformers[i].type != "Cluster") continue;
        if(deformers[i].skin_id == 0) continue;
        int skin_i = find_deformer_by_id(deformers, deformers[i].skin_id);
        if(skin_i < 0) continue;
        if(deformers[(size_t)skin_i].geom_id != g.id) continue;
        if(deformers[i].indices.size() != deformers[i].weights.size()) continue;
        if(deformers[i].link_model_id == 0) continue;
        cluster_is.push_back((int)i);
    }

    std::vector<int64_t> bone_model_ids;
    for(int di : cluster_is){
        int64_t mid = deformers[(size_t)di].link_model_id;
        bool exists=false;
        for(int64_t e : bone_model_ids) if(e==mid){ exists=true; break; }
        if(!exists) bone_model_ids.push_back(mid);
    }
    if(bone_model_ids.empty()){

        float h=0;
        Mesh m{};
        if(!fbx_load_static_mesh_single(&m, fbx_path, bmp_texture_path, &h)) return false;
        out->mesh = m;
        out->tri_vert_count = out->mesh.tri_count * 3;
        out->frames = (Vec3*)malloc(out->tri_vert_count * sizeof(Vec3));
        if(!out->frames){ mesh_free(&out->mesh); memset(out,0,sizeof(*out)); return false; }
        for(size_t i=0;i<out->mesh.tri_count;i++){
            out->frames[i*3+0] = out->mesh.tris[i].p0;
            out->frames[i*3+1] = out->mesh.tris[i].p1;
            out->frames[i*3+2] = out->mesh.tris[i].p2;
        }
        out->frame_count = 1;
        out->fps = bake_fps;
        out->duration = 0.0f;
        out->model_height = h;
        return true;
    }

    std::vector<int> bone_parent((size_t)bone_model_ids.size(), -1);

    auto bone_index = [&](int64_t model_id)->int{
        for(size_t i=0;i<bone_model_ids.size();++i){
            if(bone_model_ids[i] == model_id) return (int)i;
        }
        return -1;
    };

    for(const Conn& c : conns){
        int child = bone_index(c.a);
        int parent = bone_index(c.b);
        if(child >= 0 && parent >= 0 && child != parent){
            bone_parent[(size_t)child] = parent;
        }
    }

    auto conv_t = [](Vec3 t)->Vec3{
        t = fbx_to_engine(t);
        t = v3_mul(t, g_unit_scale);
        return t;
    };

    auto conv_r = [](Vec3 rdeg)->Vec3{ return rdeg; };
    auto conv_s = [](Vec3 s)->Vec3{ return s; };

    const size_t bone_count = bone_model_ids.size();
    std::vector<M4> rest_local(bone_count);
    std::vector<M4> rest_global(bone_count);
    std::vector<M4> inv_rest_global(bone_count);
    std::vector<uint8_t> rest_done(bone_count, 0);

    for(size_t bi=0; bi<bone_count; ++bi){
        int mi = find_model_by_id(models, bone_model_ids[bi]);
        Vec3 lt=v3(0,0,0), lr=v3(0,0,0), ls=v3(1,1,1);
        if(mi >= 0){ lt=models[(size_t)mi].t; lr=models[(size_t)mi].r; ls=models[(size_t)mi].s; }
        rest_local[bi] = m4_trs(conv_t(lt), conv_r(lr), conv_s(ls));
        rest_global[bi] = m4_id();
        inv_rest_global[bi] = m4_id();
    }

    auto compute_rest_global = [&](auto&& self, size_t bi)->M4{
        if(rest_done[bi]) return rest_global[bi];
        int p = bone_parent[bi];
        if(p >= 0){
            rest_global[bi] = m4_mul(self(self, (size_t)p), rest_local[bi]);
        }else{
            rest_global[bi] = rest_local[bi];
        }
        rest_done[bi] = 1;
        return rest_global[bi];
    };

    for(size_t bi=0; bi<bone_count; ++bi){
        (void)compute_rest_global(compute_rest_global, bi);
        inv_rest_global[bi] = m4_inv(rest_global[bi]);
    }

    const size_t cp_count = g.vertices.size()/3;
    struct Inf { int b=-1; float w=0; };
    std::vector<Inf> infs(cp_count*4);
    std::vector<int> infCount(cp_count, 0);

    for(int di : cluster_is){
        const FbxDeformer& cl = deformers[(size_t)di];
        int bone_i = -1;
        for(size_t bi=0; bi<bone_model_ids.size(); ++bi){
            if(bone_model_ids[bi] == cl.link_model_id){ bone_i = (int)bi; break; }
        }
        if(bone_i < 0) continue;

        for(size_t k=0;k<cl.indices.size();++k){
            int32_t cp = cl.indices[k];
            if(cp < 0 || (size_t)cp >= cp_count) continue;
            float w = (float)cl.weights[k];
            if(w <= 0.0f) continue;

            int& cnt = infCount[(size_t)cp];
            if(cnt < 4){
                infs[(size_t)cp*4 + (size_t)cnt] = {bone_i, w};
                cnt++;
            }else{

                int minj=0;
                float minw=infs[(size_t)cp*4].w;
                for(int j=1;j<4;j++){
                    float jw=infs[(size_t)cp*4+(size_t)j].w;
                    if(jw < minw){ minw=jw; minj=j; }
                }
                if(w > minw){
                    infs[(size_t)cp*4 + (size_t)minj] = {bone_i, w};
                }
            }
        }
    }

    for(size_t cp=0; cp<cp_count; ++cp){
        float sum=0;
        for(int j=0;j<infCount[cp];++j) sum += infs[cp*4+(size_t)j].w;
        if(sum > 1e-6f){
            for(int j=0;j<infCount[cp];++j) infs[cp*4+(size_t)j].w /= sum;
        }else{
            infCount[cp]=0;
        }
    }

    std::vector<int32_t> tri_cp; tri_cp.reserve(g.poly_vtx.size());
    std::vector<Vec2> tri_uv; tri_uv.reserve(g.poly_vtx.size());

    auto fetch_uv = [&](int32_t cp_idx, int32_t uv_index, size_t polyv)->Vec2{
        (void)uv_index;
        (void)cp_idx;
        if(g.uvs.empty()) return v2(0,0);
        if(g.uv_ref == "Direct"){
            size_t uvi = (size_t)polyv;
            if(uvi*2+1 < g.uvs.size()){
                return v2((float)g.uvs[uvi*2+0], 1.0f - (float)g.uvs[uvi*2+1]);
            }
        }else{
            if(!g.uv_index.empty()){
                size_t idxi = (size_t)polyv;
                if(idxi < g.uv_index.size()){
                    int32_t uvi = g.uv_index[idxi];
                    if(uvi >= 0 && (size_t)uvi*2+1 < g.uvs.size()){
                        return v2((float)g.uvs[(size_t)uvi*2+0], 1.0f - (float)g.uvs[(size_t)uvi*2+1]);
                    }
                }
            }
        }
        return v2(0,0);
    };

    std::vector<int32_t> face_vi;
    size_t polyv = 0;
    for(size_t i=0;i<g.poly_vtx.size();++i){
        int32_t idx = g.poly_vtx[i];
        bool end = idx < 0;
        int32_t cp = end ? (~idx) : idx;
        face_vi.push_back(cp);
        if(end){
            if(face_vi.size() >= 3){

                for(size_t k=1; k+1<face_vi.size(); ++k){
                    int32_t i0 = face_vi[0];
                    int32_t i1 = face_vi[k];
                    int32_t i2 = face_vi[k+1];
                    tri_cp.push_back(i0);
                    tri_cp.push_back(i1);
                    tri_cp.push_back(i2);

                    Vec2 uv0 = fetch_uv(i0, 0, polyv - face_vi.size() + 0);
                    Vec2 uv1 = fetch_uv(i1, 0, polyv - face_vi.size() + k);
                    Vec2 uv2 = fetch_uv(i2, 0, polyv - face_vi.size() + (k+1));
                    tri_uv.push_back(uv0);
                    tri_uv.push_back(uv1);
                    tri_uv.push_back(uv2);
                }
            }
            face_vi.clear();
        }
        polyv++;
    }

    const size_t tri_count = tri_cp.size()/3;
    if(tri_count == 0) return false;

    Mesh out_mesh{};
    out_mesh.textures = (Texture*)malloc(sizeof(Texture));
    if(!out_mesh.textures) return false;
    out_mesh.texture_count = 1;
    if(!tex_load_bmp(&out_mesh.textures[0], bmp_texture_path)){
        free(out_mesh.textures);
        return false;
    }
    out_mesh.tris = (Tri3D*)malloc(sizeof(Tri3D) * tri_count);
    if(!out_mesh.tris){
        mesh_free(&out_mesh);
        return false;
    }
    out_mesh.tri_count = tri_count;

    for(size_t ti=0; ti<tri_count; ++ti){
        Tri3D t{};

        t.uv0 = tri_uv[ti*3+0];
        t.uv1 = tri_uv[ti*3+1];
        t.uv2 = tri_uv[ti*3+2];
        t.tex = &out_mesh.textures[0];
        t.wrap = true;
        t.ztest = true;
        out_mesh.tris[ti] = t;
    }

    float tmin=1e30f, tmax=-1e30f;
    for(const FbxAnimCurve& c : curves){
        if(c.key_time.empty()) continue;
        float a = fbx_time_to_sec(c.key_time.front());
        float b = fbx_time_to_sec(c.key_time.back());
        if(a < tmin) tmin = a;
        if(b > tmax) tmax = b;
    }
    float clip_dur = 0.0f;
    if(tmax > tmin && tmin < 1e29f) clip_dur = (tmax - tmin);
    if(clip_dur < 1e-4f) clip_dur = 0.0f;

    int frame_count = 1;
    if(clip_dur > 0.0f){
        frame_count = (int)ceilf(clip_dur * (float)bake_fps) + 1;
        if(frame_count < 2) frame_count = 2;
        if(frame_count > 2048) frame_count = 2048;
    }

    out->mesh = out_mesh;
    out->tri_vert_count = tri_count * 3;
    out->frames = (Vec3*)malloc(sizeof(Vec3) * out->tri_vert_count * (size_t)frame_count);
    if(!out->frames){
        mesh_free(&out->mesh);
        memset(out,0,sizeof(*out));
        return false;
    }
    out->frame_count = frame_count;
    out->fps = bake_fps;
    out->duration = (frame_count <= 1) ? 0.0f : (float)(frame_count - 1) / (float)bake_fps;

    struct BoneCurves { const FbxAnimCurve* tx=nullptr,*ty=nullptr,*tz=nullptr,*rx=nullptr,*ry=nullptr,*rz=nullptr,*sx=nullptr,*sy=nullptr,*sz=nullptr; };
    std::vector<BoneCurves> boneCurves(bone_model_ids.size());

    for(const FbxAnimCurveNode& cn : curveNodes){
        if(cn.model_id == 0) continue;
        int bi = -1;
        for(size_t i=0;i<bone_model_ids.size();++i) if(bone_model_ids[i]==cn.model_id){ bi=(int)i; break; }
        if(bi < 0) continue;

        auto get_curve_ptr = [&](int64_t id)->const FbxAnimCurve*{
            if(!id) return nullptr;
            int ci = find_curve_by_id(curves, id);
            if(ci < 0) return nullptr;
            return &curves[(size_t)ci];
        };
        const FbxAnimCurve* bx = get_curve_ptr(cn.curve_x);
        const FbxAnimCurve* by = get_curve_ptr(cn.curve_y);
        const FbxAnimCurve* bz = get_curve_ptr(cn.curve_z);

        if(cn.name.find("Lcl Translation") != std::string::npos){
            boneCurves[(size_t)bi].tx = bx; boneCurves[(size_t)bi].ty = by; boneCurves[(size_t)bi].tz = bz;
        }else if(cn.name.find("Lcl Rotation") != std::string::npos){
            boneCurves[(size_t)bi].rx = bx; boneCurves[(size_t)bi].ry = by; boneCurves[(size_t)bi].rz = bz;
        }else if(cn.name.find("Lcl Scaling") != std::string::npos){
            boneCurves[(size_t)bi].sx = bx; boneCurves[(size_t)bi].sy = by; boneCurves[(size_t)bi].sz = bz;
        }
    }

    std::vector<Vec3> rest_cp(cp_count);
    for(size_t i=0;i<cp_count;i++){
        Vec3 p = v3((float)g.vertices[i*3+0], (float)g.vertices[i*3+1], (float)g.vertices[i*3+2]);

        p = apply_xform(p, mesh_model);
        rest_cp[i] = p;
    }

    Vec3 bb_min = v3( 1e30f, 1e30f, 1e30f);
    Vec3 bb_max = v3(-1e30f,-1e30f,-1e30f);

    std::vector<M4> anim_global(bone_model_ids.size());
    std::vector<Vec3> sk_cp(cp_count);

    for(int fi=0; fi<frame_count; ++fi){
        float sec = (clip_dur > 0.0f) ? (tmin + (float)fi / (float)bake_fps) : 0.0f;

        for(size_t bi=0; bi<bone_model_ids.size(); ++bi){
            int mi = find_model_by_id(models, bone_model_ids[bi]);
            Vec3 base_t=v3(0,0,0), base_r=v3(0,0,0), base_s=v3(1,1,1);
            if(mi >= 0){ base_t=models[(size_t)mi].t; base_r=models[(size_t)mi].r; base_s=models[(size_t)mi].s; }

            BoneCurves bc = boneCurves[bi];
            Vec3 lt = base_t;
            Vec3 lr = base_r;
            Vec3 ls = base_s;

            if(bc.tx) lt.x = sample_curve_axis(bc.tx, sec, lt.x);
            if(bc.ty) lt.y = sample_curve_axis(bc.ty, sec, lt.y);
            if(bc.tz) lt.z = sample_curve_axis(bc.tz, sec, lt.z);

            if(bc.rx) lr.x = sample_curve_axis(bc.rx, sec, lr.x);
            if(bc.ry) lr.y = sample_curve_axis(bc.ry, sec, lr.y);
            if(bc.rz) lr.z = sample_curve_axis(bc.rz, sec, lr.z);

            if(bc.sx) ls.x = sample_curve_axis(bc.sx, sec, ls.x);
            if(bc.sy) ls.y = sample_curve_axis(bc.sy, sec, ls.y);
            if(bc.sz) ls.z = sample_curve_axis(bc.sz, sec, ls.z);

            M4 local = m4_trs(conv_t(lt), conv_r(lr), conv_s(ls));
            int p = bone_parent[bi];
            if(p >= 0) anim_global[bi] = m4_mul(anim_global[(size_t)p], local);
            else anim_global[bi] = local;
        }

        for(size_t cp=0; cp<cp_count; ++cp){
            if(infCount[cp] == 0){
                sk_cp[cp] = rest_cp[cp];
                continue;
            }
            Vec3 acc = v3(0,0,0);
            for(int j=0; j<infCount[cp]; ++j){
                const Inf inf = infs[cp*4 + (size_t)j];
                const M4 skin = m4_mul(anim_global[(size_t)inf.b], inv_rest_global[(size_t)inf.b]);
                Vec3 v = m4_p(skin, rest_cp[cp]);
                acc = v3_add(acc, v3_mul(v, inf.w));
            }
            sk_cp[cp] = acc;
        }

        size_t base = (size_t)fi * out->tri_vert_count;
        for(size_t ti=0; ti<tri_count; ++ti){
            int32_t i0 = tri_cp[ti*3+0];
            int32_t i1 = tri_cp[ti*3+1];
            int32_t i2 = tri_cp[ti*3+2];
            Vec3 p0 = (i0>=0 && (size_t)i0<cp_count) ? sk_cp[(size_t)i0] : v3(0,0,0);
            Vec3 p1 = (i1>=0 && (size_t)i1<cp_count) ? sk_cp[(size_t)i1] : v3(0,0,0);
            Vec3 p2 = (i2>=0 && (size_t)i2<cp_count) ? sk_cp[(size_t)i2] : v3(0,0,0);

            out->frames[base + ti*3 + 0] = p0;
            out->frames[base + ti*3 + 1] = p1;
            out->frames[base + ti*3 + 2] = p2;

            if(fi == 0){
                bb_min.x = fminf(bb_min.x, fminf(p0.x, fminf(p1.x, p2.x)));
                bb_min.y = fminf(bb_min.y, fminf(p0.y, fminf(p1.y, p2.y)));
                bb_min.z = fminf(bb_min.z, fminf(p0.z, fminf(p1.z, p2.z)));
                bb_max.x = fmaxf(bb_max.x, fmaxf(p0.x, fmaxf(p1.x, p2.x)));
                bb_max.y = fmaxf(bb_max.y, fmaxf(p0.y, fmaxf(p1.y, p2.y)));
                bb_max.z = fmaxf(bb_max.z, fmaxf(p0.z, fmaxf(p1.z, p2.z)));
            }
        }
    }

    Vec3 center_xz = v3((bb_min.x+bb_max.x)*0.5f, bb_min.y, (bb_min.z+bb_max.z)*0.5f);
    for(int fi=0; fi<frame_count; ++fi){
        size_t base = (size_t)fi * out->tri_vert_count;
        for(size_t v=0; v<out->tri_vert_count; ++v){
            out->frames[base + v] = v3_sub(out->frames[base + v], center_xz);
        }
    }

    float height = (bb_max.y - bb_min.y);
    if(height < 1e-6f) height = 1.0f;
    out->model_height = height;

    out->mesh.bbox_min = v3(bb_min.x - center_xz.x, 0.0f, bb_min.z - center_xz.z);
    out->mesh.bbox_max = v3(bb_max.x - center_xz.x, height, bb_max.z - center_xz.z);
    out->mesh.muzzle_model = v3(0, height*0.75f, 0);

    return true;
}
