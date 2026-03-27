/*
  obj.c
  OBJ/MTL mesh loading utilities and multi-object extraction.
*/

#include "obj.h"
#include "bmp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

typedef struct {
    char name[64];
    int tex_index;
} Material;

static int str_ieq(const char* a, const char* b){
    while(*a && *b){
        char ca = (char)tolower((unsigned char)*a++);
        char cb = (char)tolower((unsigned char)*b++);
        if(ca != cb) return 0;
    }
    return *a==0 && *b==0;
}

static int str_icontains(const char* hay, const char* needle){
    if(!hay || !needle || !*needle) return 0;
    const size_t nh = strlen(hay);
    const size_t nn = strlen(needle);
    if(nn > nh) return 0;
    for(size_t i=0;i+nn<=nh;i++){
        size_t k=0;
        for(;k<nn;k++){
            char a = (char)tolower((unsigned char)hay[i+k]);
            char b = (char)tolower((unsigned char)needle[k]);
            if(a != b) break;
        }
        if(k == nn) return 1;
    }
    return 0;
}

static const char* path_basename_c(const char* p){
    const char* s1 = strrchr(p, '/');
    const char* s2 = strrchr(p, '\\');
    const char* s = s1;
    if(s2 && (!s1 || s2 > s1)) s = s2;
    return s ? (s+1) : p;
}

static void tex_fallback(Texture* t){
    t->w = t->h = 1;
    t->pixels = (uint32_t*)malloc(sizeof(uint32_t));
    if(t->pixels) t->pixels[0] = 0x00FF00FFu;
}

static void str_trim(char* s){
    size_t n = strlen(s);
    while(n && (s[n-1]=='\n' || s[n-1]=='\r' || isspace((unsigned char)s[n-1]))) s[--n]=0;
    size_t i=0; while(s[i] && isspace((unsigned char)s[i])) i++;
    if(i) memmove(s, s+i, strlen(s+i)+1);
}

static void path_dirname(const char* in, char* out, size_t cap){
    size_t n = strlen(in);
    size_t cut = n;
    for(size_t i=n; i>0; --i){
        char c = in[i-1];
        if(c=='/' || c=='\\'){ cut = i; break; }
    }
    if(cut >= cap) cut = cap-1;
    memcpy(out, in, cut);
    out[cut] = 0;
}

static void path_join(char* out, size_t cap, const char* a, const char* b){

    size_t na = strlen(a);
    while(na && (a[na-1]=='/' || a[na-1]=='\\')) na--;
    size_t nb = strlen(b);

    size_t ib = 0;
    while(ib<nb && (b[ib]=='/' || b[ib]=='\\')) ib++;
    int need = (int)(na + 1 + (nb-ib) + 1);
    if((size_t)need > cap){
        if(cap) out[0]=0;
        return;
    }
    memcpy(out, a, na);
    out[na] = '\\';
    memcpy(out+na+1, b+ib, nb-ib);
    out[na+1+(nb-ib)] = 0;
}

static FILE* fopen_try(const char* path){
    FILE* f = fopen(path, "rb");
    return f;
}

static bool file_exists(const char* path){
    if(!path || !*path) return false;
    FILE* f = fopen_try(path);
    if(!f) return false;
    fclose(f);
    return true;
}

static void path_normalize_slashes(char* s){
    if(!s) return;
    for(; *s; ++s){
        if(*s == '/') *s = '\\';
    }
}

static void strip_quotes(char* s){
    if(!s) return;
    str_trim(s);
    size_t n = strlen(s);
    if(n >= 2){
        if((s[0] == '"' && s[n-1] == '"') || (s[0] == '\'' && s[n-1] == '\'')){
            memmove(s, s+1, n-2);
            s[n-2] = 0;
        }
    }
    str_trim(s);
}

static bool tex_load_bmp_best_effort(Texture* out_tex, const char* base_dir, const char* tex_ref){
    if(!out_tex || !base_dir || !tex_ref || !*tex_ref) return false;

    // Copy, trim, and normalize.
    char ref[512];
    strncpy(ref, tex_ref, sizeof(ref)-1);
    ref[sizeof(ref)-1] = 0;
    strip_quotes(ref);
    path_normalize_slashes(ref);

    // If the MTL authored an absolute path, try it first.
    bool abs = false;
    if(((ref[0]>='A'&&ref[0]<='Z')||(ref[0]>='a'&&ref[0]<='z')) && ref[1]==':' ) abs = true;
    if(ref[0]=='\\' && ref[1]=='\\') abs = true;
    if(abs && file_exists(ref)){
        return tex_load_bmp(out_tex, ref);
    }

    // 1) Treat ref as relative to base_dir.
    char full[1024];
    path_join(full, sizeof(full), base_dir, ref);
    if(file_exists(full)){
        return tex_load_bmp(out_tex, full);
    }

    // 2) Many exporters embed project-relative folders (often with spaces).
    //    If that doesn't exist, fall back to the basename in base_dir.
    const char* base = path_basename_c(ref);
    path_join(full, sizeof(full), base_dir, base);
    if(file_exists(full)){
        return tex_load_bmp(out_tex, full);
    }

    // 3) If ref contains a "DATA\\" segment, try trimming everything before it.
    //    This helps with paths like "something/DATA/.../tex.bmp".
    const char* data1 = strstr(ref, "DATA\\");
    const char* data2 = strstr(ref, "data\\");
    const char* data = data1 ? data1 : data2;
    if(data){
        path_join(full, sizeof(full), base_dir, data);
        if(file_exists(full)){
            return tex_load_bmp(out_tex, full);
        }
        // basename fallback again
        base = path_basename_c(data);
        path_join(full, sizeof(full), base_dir, base);
        if(file_exists(full)){
            return tex_load_bmp(out_tex, full);
        }
    }

    return false;
}

static bool load_mtl(Material** mats, size_t* mat_count, Texture** textures, size_t* tex_count, const char* mtl_path, const char* base_dir){
    FILE* f = fopen_try(mtl_path);
    if(!f) return false;

    char line[512];
    Material cur = {{0}, -1};
    bool has_cur = false;

    while(fgets(line, sizeof(line), f)){
        str_trim(line);
        if(line[0]==0 || line[0]=='#') continue;

        if(strncmp(line, "newmtl", 6)==0 && isspace((unsigned char)line[6])){
            if(has_cur){
                *mats = (Material*)realloc(*mats, (*mat_count+1)*sizeof(Material));
                (*mats)[*mat_count] = cur;
                (*mat_count)++;
            }
            memset(&cur, 0, sizeof(cur));
            cur.tex_index = -1;
            has_cur = true;

            char name[64]={0};
            sscanf(line+6, "%63s", name);
            strncpy(cur.name, name, sizeof(cur.name)-1);
        }else if(strncmp(line, "map_Kd", 6)==0 && isspace((unsigned char)line[6])){
            if(!has_cur) continue;
            char texfile[256]={0};

            const char* p = line+6;
            while(*p && isspace((unsigned char)*p)) p++;
            strncpy(texfile, p, sizeof(texfile)-1);

            const char* base = path_basename_c(texfile);
            if(str_ieq(base, "hole.bmp") || str_ieq(cur.name, "firehole")){
                cur.tex_index = -1;
                continue;
            }

            Texture t={0};
            // Be forgiving: exporters often write absolute/project-relative paths,
            // and paths may contain spaces.
            if(!tex_load_bmp_best_effort(&t, base_dir, texfile)){
                tex_fallback(&t);
            }
            *textures = (Texture*)realloc(*textures, (*tex_count+1)*sizeof(Texture));
            (*textures)[*tex_count] = t;
            cur.tex_index = (int)(*tex_count);
            (*tex_count)++;
        }
    }

    if(has_cur){
        *mats = (Material*)realloc(*mats, (*mat_count+1)*sizeof(Material));
        (*mats)[*mat_count] = cur;
        (*mat_count)++;
    }

    fclose(f);
    return true;
}

static int mat_find(const Material* mats, size_t mat_count, const char* name){
    for(size_t i=0; i<mat_count; ++i){
        if(strcmp(mats[i].name, name)==0) return (int)i;
    }
    return -1;
}

static int parse_face_index(const char* s, int* out_v, int* out_vt){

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

static void mesh_push_tri(Mesh* m, Tri3D t){
    m->tris = (Tri3D*)realloc(m->tris, (m->tri_count+1)*sizeof(Tri3D));
    m->tris[m->tri_count++] = t;
}

bool mesh_load_obj(Mesh* out, const char* obj_rel_or_abs, const char* exe_dir){
    if(!out) return false;
    memset(out, 0, sizeof(*out));

    char obj_path[1024];

    bool abs = false;
    if(obj_rel_or_abs && obj_rel_or_abs[0]){
        if(((obj_rel_or_abs[0]>='A'&&obj_rel_or_abs[0]<='Z')||(obj_rel_or_abs[0]>='a'&&obj_rel_or_abs[0]<='z')) && obj_rel_or_abs[1]==':' ) abs = true;
        if(obj_rel_or_abs[0]=='\\' && obj_rel_or_abs[1]=='\\') abs = true;
    }
    if(abs){
        strncpy(obj_path, obj_rel_or_abs, sizeof(obj_path)-1);
    }else{
        path_join(obj_path, sizeof(obj_path), exe_dir, obj_rel_or_abs);
    }

    FILE* f = fopen_try(obj_path);
    if(!f) return false;

    char base_dir[1024];
    path_dirname(obj_path, base_dir, sizeof(base_dir));

    Vec3* pos = NULL; size_t pos_count=0;
    Vec2* uv = NULL; size_t uv_count=0;

    Material* mats=NULL; size_t mat_count=0;

    int cur_tex_index = -1;

    out->bbox_min = v3( 1e30f, 1e30f, 1e30f);
    out->bbox_max = v3(-1e30f,-1e30f,-1e30f);

    char line[1024];
    while(fgets(line, sizeof(line), f)){
        str_trim(line);
        if(line[0]==0 || line[0]=='#') continue;

        if(strncmp(line,"v ",2)==0){
            Vec3 p3 = {0};
            if(sscanf(line+2, "%f %f %f", &p3.x,&p3.y,&p3.z)==3){
                pos = (Vec3*)realloc(pos, (pos_count+1)*sizeof(Vec3));
                pos[pos_count++] = p3;
                if(p3.x < out->bbox_min.x) out->bbox_min.x = p3.x;
                if(p3.y < out->bbox_min.y) out->bbox_min.y = p3.y;
                if(p3.z < out->bbox_min.z) out->bbox_min.z = p3.z;
                if(p3.x > out->bbox_max.x) out->bbox_max.x = p3.x;
                if(p3.y > out->bbox_max.y) out->bbox_max.y = p3.y;
                if(p3.z > out->bbox_max.z) out->bbox_max.z = p3.z;
            }
        }else if(strncmp(line,"vt ",3)==0){
            Vec2 t2 = {0};
            if(sscanf(line+3, "%f %f", &t2.x,&t2.y)>=2){
                uv = (Vec2*)realloc(uv, (uv_count+1)*sizeof(Vec2));
                uv[uv_count++] = t2;
            }
        }else if(strncmp(line,"mtllib",6)==0 && isspace((unsigned char)line[6])){
            char mtlfile[256]={0};
            sscanf(line+6, "%255s", mtlfile);
            char mtl_path[1024];
            path_join(mtl_path, sizeof(mtl_path), base_dir, mtlfile);
            load_mtl(&mats,&mat_count,&out->textures,&out->texture_count, mtl_path, base_dir);
        }else if(strncmp(line,"usemtl",6)==0 && isspace((unsigned char)line[6])){
            char name[64]={0};
            sscanf(line+6, "%63s", name);
            int mi = mat_find(mats, mat_count, name);
            cur_tex_index = (mi>=0) ? mats[mi].tex_index : -1;
        }else if(strncmp(line,"f ",2)==0){

            char* ptr = line+2;
            char* tok[16];
            int tokc = 0;
            while(*ptr && tokc < 16){
                while(*ptr && isspace((unsigned char)*ptr)) ptr++;
                if(!*ptr) break;
                tok[tokc++] = ptr;
                while(*ptr && !isspace((unsigned char)*ptr)) ptr++;
                if(*ptr){ *ptr=0; ptr++; }
            }
            if(tokc < 3) continue;

            int vi[16]={0};
            int vti[16]={0};
            for(int i=0;i<tokc;i++){
                parse_face_index(tok[i], &vi[i], &vti[i]);

                if(vi[i] < 0) vi[i] = (int)pos_count + vi[i] + 1;
                if(vti[i] < 0) vti[i] = (int)uv_count + vti[i] + 1;
                vi[i]--; vti[i]--;
                if(vi[i] < 0 || (size_t)vi[i] >= pos_count) vi[i] = -1;
                if(vti[i] < 0 || (size_t)vti[i] >= uv_count) vti[i] = -1;
            }

            const Texture* tri_tex = NULL;
            if(cur_tex_index >= 0 && (size_t)cur_tex_index < out->texture_count) tri_tex = &out->textures[cur_tex_index];

            for(int i=1;i<tokc-1;i++){
                int i0=0, i1=i, i2=i+1;
                if(vi[i0]<0 || vi[i1]<0 || vi[i2]<0) continue;
                Vec3 p0 = pos[vi[i0]];
                Vec3 p1 = pos[vi[i1]];
                Vec3 p2 = pos[vi[i2]];
                Vec2 t0 = (vti[i0]>=0)? uv[vti[i0]] : v2(0,0);
                Vec2 t1 = (vti[i1]>=0)? uv[vti[i1]] : v2(0,0);
                Vec2 t2 = (vti[i2]>=0)? uv[vti[i2]] : v2(0,0);

                Tri3D tri;
                tri.p0 = p0; tri.p1 = p1; tri.p2 = p2;
                tri.uv0 = t0; tri.uv1 = t1; tri.uv2 = t2;
                tri.tex = tri_tex;
                tri.wrap = true;
                tri.ztest = false;
                mesh_push_tri(out, tri);
            }
        }
    }

    fclose(f);
    free(pos);
    free(uv);
    free(mats);

    float maxz = out->bbox_max.z;
    float minz = out->bbox_min.z;
    float eps = (maxz - minz) * 0.02f;
    if(eps < 1e-4f) eps = 1e-4f;
    Vec3 acc = v3(0,0,0);
    int cnt = 0;
    for(size_t i=0; i<out->tri_count; ++i){
        Vec3 v[3] = { out->tris[i].p0, out->tris[i].p1, out->tris[i].p2 };
        for(int k=0;k<3;k++){
            if(v[k].z >= maxz - eps){ acc = v3_add(acc, v[k]); cnt++; }
        }
    }
    if(cnt > 0) out->muzzle_model = v3_mul(acc, 1.0f/(float)cnt);
    else out->muzzle_model = v3(0,0,maxz);

    return true;
}

static int resolve_path(char* out, size_t cap, const char* rel_or_abs, const char* exe_dir){
    if(!out || cap==0) return 0;
    out[0] = 0;
    if(!rel_or_abs || !*rel_or_abs) return 0;
    bool abs = false;
    if(((rel_or_abs[0]>='A'&&rel_or_abs[0]<='Z')||(rel_or_abs[0]>='a'&&rel_or_abs[0]<='z')) && rel_or_abs[1]==':' ) abs = true;
    if(rel_or_abs[0]=='\\' && rel_or_abs[1]=='\\') abs = true;
    if(abs){
        strncpy(out, rel_or_abs, cap-1);
        out[cap-1] = 0;
    }else{
        path_join(out, cap, exe_dir, rel_or_abs);
    }
    return out[0] != 0;
}

bool mesh_load_obj_object_multi_tex(
    Mesh* out,
    const char* obj_rel_or_abs,
    const char* exe_dir,
    const char* object_name,
    const char* tex_dir_rel_or_abs,
    const char** tex_files,
    int tex_file_count,
    const ObjMtlKeyMap* mtl_map,
    int mtl_map_count,
    int default_tex_slot)
{
    if(!out || !obj_rel_or_abs || !exe_dir) return false;
    memset(out, 0, sizeof(*out));

    char obj_path[1024];
    if(!resolve_path(obj_path, sizeof(obj_path), obj_rel_or_abs, exe_dir)) return false;

    FILE* f = fopen_try(obj_path);
    if(!f) return false;

    // Optional texture pack
    char tex_dir_abs[1024] = {0};
    if(tex_files && tex_file_count > 0 && tex_dir_rel_or_abs && *tex_dir_rel_or_abs){
        resolve_path(tex_dir_abs, sizeof(tex_dir_abs), tex_dir_rel_or_abs, exe_dir);
        out->textures = (Texture*)calloc((size_t)tex_file_count, sizeof(Texture));
        if(!out->textures){ fclose(f); return false; }
        out->texture_count = (size_t)tex_file_count;
        for(int i=0;i<tex_file_count;i++){
            char full[1024];
            path_join(full, sizeof(full), tex_dir_abs, tex_files[i]);
            if(!tex_load_bmp(&out->textures[i], full)) tex_fallback(&out->textures[i]);
        }
        if(default_tex_slot < 0) default_tex_slot = 0;
        if(default_tex_slot >= tex_file_count) default_tex_slot = tex_file_count - 1;
    }else{
        out->textures = NULL;
        out->texture_count = 0;
        default_tex_slot = -1;
    }

    Vec3* pos = NULL; size_t pos_count=0;
    Vec2* uv = NULL; size_t uv_count=0;

    out->bbox_min = v3( 1e30f, 1e30f, 1e30f);
    out->bbox_max = v3(-1e30f,-1e30f,-1e30f);

    char cur_obj[128] = {0};
    char cur_mtl[128] = {0};

    bool has_sections = false;
    bool capture = (object_name == NULL || object_name[0] == 0);
    if(object_name && *object_name) capture = false;

    char line[1024];
    while(fgets(line, sizeof(line), f)){
        str_trim(line);
        if(line[0]==0 || line[0]=='#') continue;

        if((line[0]=='o' || line[0]=='g') && isspace((unsigned char)line[1])){
            has_sections = true;
            char name[128] = {0};
            sscanf(line+1, "%127s", name);
            strncpy(cur_obj, name, sizeof(cur_obj)-1);
            if(object_name && *object_name) capture = str_ieq(cur_obj, object_name);
            else capture = true;
            continue;
        }

        if(strncmp(line,"v ",2)==0){
            Vec3 p3 = {0};
            if(sscanf(line+2, "%f %f %f", &p3.x,&p3.y,&p3.z)==3){
                pos = (Vec3*)realloc(pos, (pos_count+1)*sizeof(Vec3));
                pos[pos_count++] = p3;
            }
            continue;
        }
        if(strncmp(line,"vt ",3)==0){
            Vec2 t2 = {0};
            if(sscanf(line+3, "%f %f", &t2.x,&t2.y)>=2){
                uv = (Vec2*)realloc(uv, (uv_count+1)*sizeof(Vec2));
                uv[uv_count++] = t2;
            }
            continue;
        }

        if(strncmp(line,"usemtl",6)==0 && isspace((unsigned char)line[6])){
            char name[128] = {0};
            sscanf(line+6, "%127s", name);
            strncpy(cur_mtl, name, sizeof(cur_mtl)-1);
            continue;
        }

        if(strncmp(line,"f ",2)==0){
            if(!capture) continue;

            char* ptr = line+2;
            char* tok[32];
            int tokc = 0;
            while(*ptr && tokc < 32){
                while(*ptr && isspace((unsigned char)*ptr)) ptr++;
                if(!*ptr) break;
                tok[tokc++] = ptr;
                while(*ptr && !isspace((unsigned char)*ptr)) ptr++;
                if(*ptr){ *ptr=0; ptr++; }
            }
            if(tokc < 3) continue;

            int vi[32]={0};
            int vti[32]={0};
            for(int i=0;i<tokc;i++){
                parse_face_index(tok[i], &vi[i], &vti[i]);

                if(vi[i] < 0) vi[i] = (int)pos_count + vi[i] + 1;
                if(vti[i] < 0) vti[i] = (int)uv_count + vti[i] + 1;
                vi[i]--; vti[i]--;
                if(vi[i] < 0 || (size_t)vi[i] >= pos_count) vi[i] = -1;
                if(vti[i] < 0 || (size_t)vti[i] >= uv_count) vti[i] = -1;
            }

            int tex_slot = default_tex_slot;
            if(out->textures && out->texture_count > 0 && mtl_map && mtl_map_count > 0){
                for(int i=0;i<mtl_map_count;i++){
                    const char* key = mtl_map[i].key;
                    if(!key || !*key) continue;
                    if(str_ieq(cur_mtl, key) || str_icontains(cur_mtl, key)){
                        tex_slot = mtl_map[i].tex_slot;
                        break;
                    }
                }
                if(tex_slot < 0) tex_slot = 0;
                if((size_t)tex_slot >= out->texture_count) tex_slot = (int)out->texture_count - 1;
            }
            const Texture* tri_tex = NULL;
            if(out->textures && out->texture_count > 0 && tex_slot >= 0) tri_tex = &out->textures[tex_slot];

            for(int i=1;i<tokc-1;i++){
                int i0=0, i1=i, i2=i+1;
                if(vi[i0]<0 || vi[i1]<0 || vi[i2]<0) continue;
                Vec3 p0 = pos[vi[i0]];
                Vec3 p1 = pos[vi[i1]];
                Vec3 p2 = pos[vi[i2]];
                Vec2 t0 = (vti[i0]>=0)? uv[vti[i0]] : v2(0,0);
                Vec2 t1 = (vti[i1]>=0)? uv[vti[i1]] : v2(0,0);
                Vec2 t2 = (vti[i2]>=0)? uv[vti[i2]] : v2(0,0);

                Tri3D tri;
                tri.p0 = p0; tri.p1 = p1; tri.p2 = p2;
                tri.uv0 = t0; tri.uv1 = t1; tri.uv2 = t2;
                tri.tex = tri_tex;
                tri.wrap = true;
                tri.ztest = false;
                mesh_push_tri(out, tri);

                // bbox update on used geometry only
                const Vec3 vv[3] = {p0,p1,p2};
                for(int k=0;k<3;k++){
                    if(vv[k].x < out->bbox_min.x) out->bbox_min.x = vv[k].x;
                    if(vv[k].y < out->bbox_min.y) out->bbox_min.y = vv[k].y;
                    if(vv[k].z < out->bbox_min.z) out->bbox_min.z = vv[k].z;
                    if(vv[k].x > out->bbox_max.x) out->bbox_max.x = vv[k].x;
                    if(vv[k].y > out->bbox_max.y) out->bbox_max.y = vv[k].y;
                    if(vv[k].z > out->bbox_max.z) out->bbox_max.z = vv[k].z;
                }
            }
            continue;
        }
    }

    fclose(f);
    free(pos);
    free(uv);

    // If the file had no named sections, or the requested object name wasn't present,
    // allow loading the whole file as a fallback (useful for single-object OBJs).
    if(out->tri_count == 0 && object_name && *object_name && !has_sections){
        mesh_free(out);
        return mesh_load_obj_object_multi_tex(out, obj_rel_or_abs, exe_dir, NULL,
                                             tex_dir_rel_or_abs, tex_files, tex_file_count,
                                             mtl_map, mtl_map_count, default_tex_slot);
    }

    if(out->tri_count == 0){
        mesh_free(out);
        return false;
    }

    float maxz = out->bbox_max.z;
    float minz = out->bbox_min.z;
    float eps = (maxz - minz) * 0.02f;
    if(eps < 1e-4f) eps = 1e-4f;
    Vec3 acc = v3(0,0,0);
    int cnt = 0;
    for(size_t i=0; i<out->tri_count; ++i){
        Vec3 v[3] = { out->tris[i].p0, out->tris[i].p1, out->tris[i].p2 };
        for(int k=0;k<3;k++){
            if(v[k].z >= maxz - eps){ acc = v3_add(acc, v[k]); cnt++; }
        }
    }
    if(cnt > 0) out->muzzle_model = v3_mul(acc, 1.0f/(float)cnt);
    else out->muzzle_model = v3(0,0,maxz);

    return true;
}

void mesh_free(Mesh* m){
    if(!m) return;
    for(size_t i=0;i<m->texture_count;i++) tex_free(&m->textures[i]);
    free(m->textures);
    free(m->tris);
    memset(m,0,sizeof(*m));
}
