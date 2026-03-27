/*
  q1bsp.c
  Tiny Quake1 BSP helper used for legacy/testing (not the main map path).
*/

#include "q1bsp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

static void safe_strncpy16(char dst[16], const char* src);

static bool read_text_file(const char* path, char** out_text, size_t* out_len){
    *out_text = NULL; *out_len = 0;
    FILE* f = fopen(path, "rb");
    if(!f) return false;
    if(fseek(f, 0, SEEK_END)!=0){ fclose(f); return false; }
    long sz = ftell(f);
    if(sz <= 0){ fclose(f); return false; }
    if(fseek(f, 0, SEEK_SET)!=0){ fclose(f); return false; }
    char* buf = (char*)malloc((size_t)sz + 1);
    if(!buf){ fclose(f); return false; }
    size_t got = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    if(got != (size_t)sz){ free(buf); return false; }
    buf[sz] = 0;
    *out_text = buf;
    *out_len = (size_t)sz;
    return true;
}

static int is_ws(char c){
    return (c==' ' || c=='\n' || c=='\r' || c=='\t');
}

static const char* skip_ws(const char* p){
    while(p && *p && is_ws(*p)) ++p;
    return p;
}

static int hex_val(char c){
    if(c>='0' && c<='9') return (int)(c-'0');
    if(c>='a' && c<='f') return 10 + (int)(c-'a');
    if(c>='A' && c<='F') return 10 + (int)(c-'A');
    return -1;
}

static const char* parse_json_string(const char* p, char* out, size_t out_cap){

    if(!p || *p!='"' || !out || out_cap==0) return NULL;
    ++p;
    size_t oi = 0;
    while(*p && *p!='"'){
        unsigned char c = (unsigned char)*p++;
        if(c=='\\'){
            unsigned char e = (unsigned char)*p++;
            if(!e) return NULL;
            switch(e){
                case '"': c='"'; break;
                case '\\': c='\\'; break;
                case '/': c='/'; break;
                case 'b': c='\b'; break;
                case 'f': c='\f'; break;
                case 'n': c='\n'; break;
                case 'r': c='\r'; break;
                case 't': c='\t'; break;
                case 'u': {

                    int h1=hex_val(p[0]), h2=hex_val(p[1]), h3=hex_val(p[2]), h4=hex_val(p[3]);
                    if(h1<0||h2<0||h3<0||h4<0) return NULL;
                    int code = (h1<<12)|(h2<<8)|(h3<<4)|h4;
                    p += 4;
                    c = (code >= 0 && code <= 0x7F) ? (unsigned char)code : (unsigned char)'?';
                } break;
                default: c = e; break;
            }
        }
        if(oi + 1 < out_cap) out[oi++] = (char)c;
    }
    if(*p!='"') return NULL;
    ++p;
    out[oi] = 0;
    return p;
}

static bool extract_textures_array(const char* json, char*** out_list, size_t* out_count){
    *out_list = NULL;
    *out_count = 0;
    if(!json) return false;

    const char* k = strstr(json, "\"textures\"");
    if(!k) return false;
    k += strlen("\"textures\"");
    k = skip_ws(k);
    if(*k != ':') return false;
    ++k;
    k = skip_ws(k);
    if(*k != '[') return false;
    ++k;

    size_t cap = 16;
    size_t n = 0;
    char** list = (char**)calloc(cap, sizeof(char*));
    if(!list) return false;

    while(1){
        k = skip_ws(k);
        if(*k == ']') { ++k; break; }
        if(*k == ',') { ++k; continue; }
        if(*k != '"') { break; }

        char tmp[512];
        const char* after = parse_json_string(k, tmp, sizeof(tmp));
        if(!after) break;

        size_t sl = strlen(tmp);
        char* s = (char*)malloc(sl + 1);
        if(!s) break;
        memcpy(s, tmp, sl + 1);

        if(n == cap){
            cap *= 2;
            char** nl = (char**)realloc(list, cap * sizeof(char*));
            if(!nl){ free(s); break; }

            for(size_t i=n;i<cap;i++) nl[i] = NULL;
            list = nl;
        }
        list[n++] = s;
        k = after;
    }

    if(n == 0){
        free(list);
        return false;
    }
    *out_list = list;
    *out_count = n;
    return true;
}

static void free_string_list(char** list, size_t count){
    if(!list) return;
    for(size_t i=0;i<count;i++) free(list[i]);
    free(list);
}

static bool q1bsp_try_fill_miptex_names_from_sidecar(Q1Bsp* out, const char* bsp_path){
    if(!out || !bsp_path || !out->miptex || out->miptex_count == 0) return false;

    size_t missing = 0;
    for(size_t i=0;i<out->miptex_count;i++) if(!out->miptex[i].name[0]) missing++;
    if(missing == 0) return true;

    char cand1[1024];
    char cand2[1024];
    char cand3[1024];

    cand1[0] = 0;
    {
        const char* suf = ".content.json";
        size_t bl = strlen(bsp_path);
        size_t sl = strlen(suf);
        if(bl + sl + 1 <= sizeof(cand1)){
            memcpy(cand1, bsp_path, bl);
            memcpy(cand1 + bl, suf, sl + 1);
        }
    }

    char base[1024];
    strncpy(base, bsp_path, sizeof(base)-1);
    base[sizeof(base)-1] = 0;
    size_t bl = strlen(base);
    if(bl >= 4 && strcmp(base + (bl - 4), ".bsp") == 0) base[bl - 4] = 0;

    cand2[0] = 0;
    cand3[0] = 0;
    {
        const char* suf2 = ".content.json";
        const char* suf3 = ".map.content.json";
        size_t bl2 = strlen(base);
        size_t sl2 = strlen(suf2);
        size_t sl3 = strlen(suf3);
        if(bl2 + sl2 + 1 <= sizeof(cand2)){
            memcpy(cand2, base, bl2);
            memcpy(cand2 + bl2, suf2, sl2 + 1);
        }
        if(bl2 + sl3 + 1 <= sizeof(cand3)){
            memcpy(cand3, base, bl2);
            memcpy(cand3 + bl2, suf3, sl3 + 1);
        }
    }

    const char* paths[3] = { cand1, cand2, cand3 };
    char* text = NULL;
    size_t tlen = 0;
    bool ok = false;

    for(int i=0;i<3 && !ok;i++){
        if(read_text_file(paths[i], &text, &tlen)){
            char** list = NULL;
            size_t count = 0;
            if(extract_textures_array(text, &list, &count)){

                size_t fill = (count < out->miptex_count) ? count : out->miptex_count;
                for(size_t mi=0; mi<fill; mi++){
                    if(!out->miptex[mi].name[0] && list[mi] && list[mi][0]){
                        safe_strncpy16(out->miptex[mi].name, list[mi]);
                    }
                }
                free_string_list(list, count);
                ok = true;
            }
            free(text);
            text = NULL; tlen = 0;
        }
    }

    return ok;
}

enum { Q1BSP_VERSION = 29 };
enum { Q1_LUMP_ENTITIES = 0, Q1_LUMP_PLANES = 1, Q1_LUMP_TEXTURES = 2,
       Q1_LUMP_VERTICES = 3, Q1_LUMP_VISIBILITY = 4, Q1_LUMP_NODES = 5,
       Q1_LUMP_TEXINFO = 6, Q1_LUMP_FACES = 7, Q1_LUMP_LIGHTING = 8,
       Q1_LUMP_CLIPNODES = 9, Q1_LUMP_LEAVES = 10, Q1_LUMP_MARKSURFACES = 11,
       Q1_LUMP_EDGES = 12, Q1_LUMP_SURFEDGES = 13, Q1_LUMP_MODELS = 14,
       Q1_LUMP_COUNT = 15 };

#pragma pack(push,1)
typedef struct { int32_t fileofs; int32_t filelen; } lump_t;
typedef struct { int32_t version; lump_t lumps[Q1_LUMP_COUNT]; } dheader_t;
typedef struct { float point[3]; } dvertex_t;
typedef struct { uint16_t v[2]; } dedge_t;
typedef struct { uint16_t planenum; uint16_t side; int32_t firstedge; uint16_t numedges; uint16_t texinfo;
                 uint8_t styles[4]; int32_t lightofs; } dface_t;
typedef struct { float vecs[2][4]; int32_t miptex; int32_t flags; } texinfo_t;
#pragma pack(pop)

static bool read_all(const char* path, uint8_t** out_data, size_t* out_len){
    *out_data = NULL; *out_len = 0;
    FILE* f = fopen(path, "rb");
    if(!f) return false;
    if(fseek(f, 0, SEEK_END)!=0){ fclose(f); return false; }
    long sz = ftell(f);
    if(sz <= 0){ fclose(f); return false; }
    if(fseek(f, 0, SEEK_SET)!=0){ fclose(f); return false; }
    uint8_t* data = (uint8_t*)malloc((size_t)sz);
    if(!data){ fclose(f); return false; }
    size_t got = fread(data, 1, (size_t)sz, f);
    fclose(f);
    if(got != (size_t)sz){ free(data); return false; }
    *out_data = data;
    *out_len = (size_t)sz;
    return true;
}

static bool lump_ok(const dheader_t* h, int lump, size_t file_len){
    if(lump < 0 || lump >= Q1_LUMP_COUNT) return false;
    int32_t ofs = h->lumps[lump].fileofs;
    int32_t len = h->lumps[lump].filelen;
    if(ofs < 0 || len < 0) return false;
    if((size_t)ofs + (size_t)len > file_len) return false;
    return true;
}

static void zero_bsp(Q1Bsp* b){
    memset(b, 0, sizeof(*b));
}

void q1bsp_free(Q1Bsp* b){
    if(!b) return;
    free(b->verts);
    free(b->edges);
    free(b->surfedges);
    free(b->faces);
    free(b->texinfo);
    free(b->miptex);
    free(b->entities);
    zero_bsp(b);
}

static void safe_strncpy16(char dst[16], const char* src){
    for(int i=0;i<16;i++) dst[i] = 0;
    if(!src) return;
    for(int i=0;i<15 && src[i]; ++i) dst[i] = src[i];
    dst[15] = 0;
}

static int clamp_tex_dim(int v){
    if(v <= 0) return 64;
    if(v > 4096) return 4096;
    return v;
}

static bool load_vertices(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_VERTICES, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_VERTICES].fileofs;
    int32_t len = h->lumps[Q1_LUMP_VERTICES].filelen;
    if(len % (int32_t)sizeof(dvertex_t) != 0) return false;
    size_t n = (size_t)len / sizeof(dvertex_t);
    Q1Vec3* v = (Q1Vec3*)malloc(n*sizeof(Q1Vec3));
    if(!v) return false;
    const dvertex_t* dv = (const dvertex_t*)(data + ofs);
    for(size_t i=0;i<n;i++){
        v[i].x = dv[i].point[0];
        v[i].y = dv[i].point[1];
        v[i].z = dv[i].point[2];
    }
    out->verts = v;
    out->vert_count = n;
    return true;
}

static bool load_edges(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_EDGES, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_EDGES].fileofs;
    int32_t len = h->lumps[Q1_LUMP_EDGES].filelen;
    if(len % (int32_t)sizeof(dedge_t) != 0) return false;
    size_t n = (size_t)len / sizeof(dedge_t);
    unsigned short* e = (unsigned short*)malloc(n*2*sizeof(unsigned short));
    if(!e) return false;
    const dedge_t* de = (const dedge_t*)(data + ofs);
    for(size_t i=0;i<n;i++){
        e[i*2+0] = de[i].v[0];
        e[i*2+1] = de[i].v[1];
    }
    out->edges = e;
    out->edge_count = n;
    return true;
}

static bool load_surfedges(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_SURFEDGES, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_SURFEDGES].fileofs;
    int32_t len = h->lumps[Q1_LUMP_SURFEDGES].filelen;
    if(len % (int32_t)sizeof(int32_t) != 0) return false;
    size_t n = (size_t)len / sizeof(int32_t);
    int* se = (int*)malloc(n*sizeof(int));
    if(!se) return false;
    const int32_t* src = (const int32_t*)(data + ofs);
    for(size_t i=0;i<n;i++) se[i] = (int)src[i];
    out->surfedges = se;
    out->surfedge_count = n;
    return true;
}

static bool load_texinfo(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_TEXINFO, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_TEXINFO].fileofs;
    int32_t len = h->lumps[Q1_LUMP_TEXINFO].filelen;
    if(len % (int32_t)sizeof(texinfo_t) != 0) return false;
    size_t n = (size_t)len / sizeof(texinfo_t);
    Q1Texinfo* ti = (Q1Texinfo*)malloc(n*sizeof(Q1Texinfo));
    if(!ti) return false;
    const texinfo_t* src = (const texinfo_t*)(data + ofs);
    for(size_t i=0;i<n;i++){
        for(int k=0;k<4;k++){
            ti[i].s[k] = src[i].vecs[0][k];
            ti[i].t[k] = src[i].vecs[1][k];
        }
        ti[i].miptex = (int)src[i].miptex;
        ti[i].flags = (int)src[i].flags;
    }
    out->texinfo = ti;
    out->texinfo_count = n;
    return true;
}

static bool load_faces(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_FACES, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_FACES].fileofs;
    int32_t len = h->lumps[Q1_LUMP_FACES].filelen;
    if(len % (int32_t)sizeof(dface_t) != 0) return false;
    size_t n = (size_t)len / sizeof(dface_t);
    Q1Face* f = (Q1Face*)malloc(n*sizeof(Q1Face));
    if(!f) return false;
    const dface_t* src = (const dface_t*)(data + ofs);
    for(size_t i=0;i<n;i++){
        f[i].firstedge = (int)src[i].firstedge;
        f[i].numedges = (int)src[i].numedges;
        f[i].texinfo = (int)src[i].texinfo;
    }
    out->faces = f;
    out->face_count = n;
    return true;
}

static bool load_entities(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_ENTITIES, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_ENTITIES].fileofs;
    int32_t len = h->lumps[Q1_LUMP_ENTITIES].filelen;
    char* s = (char*)malloc((size_t)len + 1);
    if(!s) return false;
    memcpy(s, data + ofs, (size_t)len);
    s[len] = 0;
    out->entities = s;
    out->entities_len = (size_t)len;
    return true;
}

static bool load_miptex(Q1Bsp* out, const uint8_t* data, const dheader_t* h, size_t file_len){
    if(!lump_ok(h, Q1_LUMP_TEXTURES, file_len)) return false;
    int32_t ofs = h->lumps[Q1_LUMP_TEXTURES].fileofs;
    int32_t len = h->lumps[Q1_LUMP_TEXTURES].filelen;
    if(len < 4) return false;
    const uint8_t* base = data + ofs;
    int32_t nummip = *(const int32_t*)base;
    if(nummip < 0 || nummip > 65535) return false;
    if(4 + nummip*4 > len) return false;
    Q1Miptex* mt = (Q1Miptex*)malloc((size_t)nummip * sizeof(Q1Miptex));
    if(!mt) return false;
    const int32_t* offsets = (const int32_t*)(base + 4);
    for(int i=0;i<nummip;i++){
        char name[16] = {0};
        int w = 64, hgt = 64;
        int32_t off = offsets[i];
        if(off > 0 && off + 40 <= len){
            const uint8_t* tex = base + off;
            memcpy(name, tex, 16);
            w = *(const int32_t*)(tex + 16);
            hgt = *(const int32_t*)(tex + 20);
            w = clamp_tex_dim(w);
            hgt = clamp_tex_dim(hgt);
        }else{

            w = 64; hgt = 64;
        }
        safe_strncpy16(mt[i].name, name[0] ? name : "");
        mt[i].width = w;
        mt[i].height = hgt;
    }
    out->miptex = mt;
    out->miptex_count = (size_t)nummip;
    return true;
}

bool q1bsp_load(Q1Bsp* out, const char* path){
    if(!out || !path) return false;
    zero_bsp(out);

    uint8_t* data = NULL;
    size_t len = 0;
    if(!read_all(path, &data, &len)) return false;
    if(len < sizeof(dheader_t)){
        free(data);
        return false;
    }

    const dheader_t* h = (const dheader_t*)data;
    if(h->version != Q1BSP_VERSION){
        free(data);
        return false;
    }
    
    //lots of okay haha
    bool ok = true;
    ok = ok && load_vertices(out, data, h, len);
    ok = ok && load_edges(out, data, h, len);
    ok = ok && load_surfedges(out, data, h, len);
    ok = ok && load_texinfo(out, data, h, len);
    ok = ok && load_faces(out, data, h, len);
    ok = ok && load_miptex(out, data, h, len);
    if(ok){

        (void)q1bsp_try_fill_miptex_names_from_sidecar(out, path);
    }
    ok = ok && load_entities(out, data, h, len);

    free(data);
    if(!ok){
        q1bsp_free(out);
        return false;
    }

    (void)q1bsp_try_fill_miptex_names_from_sidecar(out, path);

    return true;
}
