#include "client_profile.h"
#include <stdio.h>
#include <string.h>
#include <direct.h>

static void build_path(char* out, int out_sz, const char* exe_dir, const char* rel){
    _snprintf(out, out_sz, "%s\\%s", exe_dir ? exe_dir : ".", rel ? rel : "");
    out[out_sz - 1] = 0;
}

bool client_profile_load_name(const char* exe_dir, char* out_name, int out_name_sz){
    char path[1024];
    FILE* f;
    char buf[256];
    char* p;
    if(!out_name || out_name_sz <= 1) return false;
    out_name[0] = 0;
    build_path(path, (int)sizeof(path), exe_dir, "saves\\name.json");
    f = fopen(path, "rb");
    if(!f) return false;
    buf[fread(buf, 1, sizeof(buf) - 1, f)] = 0;
    fclose(f);
    p = strstr(buf, "\"name\"");
    if(!p) return false;
    p = strchr(p, ':');
    if(!p) return false;
    p = strchr(p, '"');
    if(!p) return false;
    ++p;
    {
        char* e = strchr(p, '"');
        int n;
        if(!e) return false;
        n = (int)(e - p);
        if(n <= 0) return false;
        if(n >= out_name_sz) n = out_name_sz - 1;
        memcpy(out_name, p, (size_t)n);
        out_name[n] = 0;
    }
    return out_name[0] != 0;
}

bool client_profile_save_name(const char* exe_dir, const char* name){
    char dir[1024];
    char path[1024];
    FILE* f;
    if(!name || !name[0]) return false;
    build_path(dir, (int)sizeof(dir), exe_dir, "saves");
    _mkdir(dir);
    build_path(path, (int)sizeof(path), exe_dir, "saves\\name.json");
    f = fopen(path, "wb");
    if(!f) return false;
    fprintf(f, "{\n    \"name\": \"%s\"\n}\n", name);
    fclose(f);
    return true;
}
