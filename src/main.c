/*
  main.c
  Program entry, game loop, input, rendering, and weapon firing.
*/

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmsystem.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdarg.h>
#include <ctype.h>
#include <stdint.h>

#include "config.h"
#include "platform_win32.h"
#include "fps_controller.h"
#include "renderer.h"
#include "world.h"
#include "obj.h"
#include "math3d.h"
#include "bmp.h"
#include "viewmodel_anim.h"
#include "enemy_ai.h"
#include "enemy_load.h"
#include "pathutil.h"
#include "fixed16.h"
#include "client_net.h"
#include "client_profile.h"
#include "client_dialogs.h"
#include "client_player_visual.h"
#include "client_nametag.h"

typedef enum {
    WEAPON_SHOTGUN = 0,
    WEAPON_PLASMAGUN = 1,
} WeaponType;

static uint32_t g_rng = 0x12345678u;

static float g_player_eye_height = CAMERA_EYE_HEIGHT;
static float g_player_height = PLAYER_HEIGHT;
static float g_player_step_height = PLAYER_STEP_HEIGHT;

static bool player_world_collide_dims(const World* world, Vec3* pos, float radius,
                                      float eye_height, float player_height, float step_height);
static void player_world_resolve_vertical_only_dims(const World* world, Vec3* pos, float radius,
                                                    float eye_height, float player_height, float step_height);
static bool player_can_use_dims(const World* world, Vec3 pos, float radius,
                                float eye_height, float player_height, float step_height);
static void player_world_resolve_vertical_only(const World* world, Vec3* pos, float radius);

static float rng_f01(void){
    g_rng = g_rng * 1664525u + 1013904223u;
    return (float)((g_rng >> 8) & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}


static uint32_t blend_rgb_u32(uint32_t dst, uint32_t src, float alpha){
    if(alpha <= 0.0f) return dst;
    if(alpha >= 1.0f) return src & 0x00FFFFFFu;
    unsigned dr = (dst >> 16) & 255u, dg = (dst >> 8) & 255u, db = dst & 255u;
    unsigned sr = (src >> 16) & 255u, sg = (src >> 8) & 255u, sb = src & 255u;
    unsigned rr = (unsigned)(dr + (sr - dr) * alpha + 0.5f);
    unsigned rg = (unsigned)(dg + (sg - dg) * alpha + 0.5f);
    unsigned rb = (unsigned)(db + (sb - db) * alpha + 0.5f);
    return ((rr & 255u) << 16) | ((rg & 255u) << 8) | (rb & 255u);
}

static void fb_fill_rect_blend(Framebuffer* fb, int x, int y, int w, int h, uint32_t rgb, float alpha){
    if(!fb || !fb->color || w <= 0 || h <= 0 || alpha <= 0.0f) return;
    int x0 = x, y0 = y, x1 = x + w, y1 = y + h;
    if(x0 < 0) x0 = 0;
    if(y0 < 0) y0 = 0;
    if(x1 > fb->w) x1 = fb->w;
    if(y1 > fb->h) y1 = fb->h;
    if(x0 >= x1 || y0 >= y1) return;
    for(int yy = y0; yy < y1; ++yy){
        uint32_t* row = fb->color + yy * fb->w;
        for(int xx = x0; xx < x1; ++xx){
            row[xx] = blend_rgb_u32(row[xx], rgb, alpha);
        }
    }
}





#if 0
static float clamp01f(float x){
    if(x < 0.0f) return 0.0f;
    if(x > 1.0f) return 1.0f;
    return x;
}
#endif

static Vec3 tri_normal_up(const Tri3D* t){
    Vec3 e1 = v3_sub(t->p1, t->p0);
    Vec3 e2 = v3_sub(t->p2, t->p0);
    Vec3 n = v3_norm(v3_cross(e1, e2));
    if(n.y < 0.0f) n = v3_mul(n, -1.0f);
    return n;
}

static bool point_in_tri_xz(float x, float z, const Tri3D* t){
    const float x0 = t->p0.x, z0 = t->p0.z;
    const float x1 = t->p1.x, z1 = t->p1.z;
    const float x2 = t->p2.x, z2 = t->p2.z;
    const float c0 = (x - x0) * (z1 - z0) - (z - z0) * (x1 - x0);
    const float c1 = (x - x1) * (z2 - z1) - (z - z1) * (x2 - x1);
    const float c2 = (x - x2) * (z0 - z2) - (z - z2) * (x0 - x2);
    const float eps = 0.0015f;
    const bool has_neg = (c0 < -eps) || (c1 < -eps) || (c2 < -eps);
    const bool has_pos = (c0 >  eps) || (c1 >  eps) || (c2 >  eps);
    return !(has_neg && has_pos);
}

static bool tri_y_at_xz(const Tri3D* t, float x, float z, float* out_y, Vec3* out_n){
    Vec3 n = tri_normal_up(t);
    if(n.y < 0.20f) return false;
    if(!point_in_tri_xz(x, z, t)) return false;
    if(fabsf(n.y) < 1e-6f) return false;
    const float d = -(n.x * t->p0.x + n.y * t->p0.y + n.z * t->p0.z);
    const float y = -(n.x * x + n.z * z + d) / n.y;
    if(out_y) *out_y = y;
    if(out_n) *out_n = n;
    return true;
}

static bool world_probe_floor_info(const World* w, float x, float z, float y_from, float y_min,
                                   float* out_y, Vec3* out_n)
{
    if(!w) return false;
    bool found = false;
    float best_y = -1.0e30f;
    Vec3 best_n = v3(0,1,0);

    if(w->cell_offsets && w->cell_tris && w->grid_w > 0 && w->grid_h > 0 && w->grid_cell_size > 1e-6f){
        int cx = (int)floorf((x - w->grid_origin.x) / w->grid_cell_size);
        int cz = (int)floorf((z - w->grid_origin.z) / w->grid_cell_size);
        if(cx < 0) cx = 0;
        if(cx >= w->grid_w) cx = w->grid_w - 1;
        if(cz < 0) cz = 0;
        if(cz >= w->grid_h) cz = w->grid_h - 1;
        int cx0 = (cx > 0) ? (cx - 1) : 0;
        int cx1 = (cx + 1 < w->grid_w) ? (cx + 1) : (w->grid_w - 1);
        int cz0 = (cz > 0) ? (cz - 1) : 0;
        int cz1 = (cz + 1 < w->grid_h) ? (cz + 1) : (w->grid_h - 1);

        for(int gz = cz0; gz <= cz1; ++gz){
            for(int gx = cx0; gx <= cx1; ++gx){
                uint32_t ci = (uint32_t)(gz * w->grid_w + gx);
                uint32_t a = w->cell_offsets[ci];
                uint32_t b = w->cell_offsets[ci + 1];
                for(uint32_t k = a; k < b; ++k){
                    const Tri3D* t = &w->tris[w->cell_tris[k]];
                    if(w->tex_ceil && t->tex == w->tex_ceil) continue;
                    float y;
                    Vec3 n;
                    if(!tri_y_at_xz(t, x, z, &y, &n)) continue;
                    if(y < y_min - 1e-3f) continue;
                    if(y > y_from + 0.30f) continue;
                    if(!found || y > best_y){
                        best_y = y;
                        best_n = n;
                        found = true;
                    }
                }
            }
        }
    }else{
        for(size_t i = 0; i < w->tri_count; ++i){
            const Tri3D* t = &w->tris[i];
            if(w->tex_ceil && t->tex == w->tex_ceil) continue;
            float y;
            Vec3 n;
            if(!tri_y_at_xz(t, x, z, &y, &n)) continue;
            if(y < y_min - 1e-3f) continue;
            if(y > y_from + 0.30f) continue;
            if(!found || y > best_y){
                best_y = y;
                best_n = n;
                found = true;
            }
        }
    }

    if(found){
        if(out_y) *out_y = best_y;
        if(out_n) *out_n = best_n;
    }
    return found;
}

#if 0
static float mesh_model_height(const Mesh* m){
    if(!m || !m->tris || m->tri_count == 0) return 0.0f;

    // Prefer bbox if it looks valid, otherwise compute from triangles.
    float h = (m->bbox_max.y - m->bbox_min.y);
    if(h > 1e-6f) return h;

    float miny =  1.0e30f;
    float maxy = -1.0e30f;
    for(size_t i=0;i<m->tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(t->p0.y < miny) miny = t->p0.y;
        if(t->p1.y < miny) miny = t->p1.y;
        if(t->p2.y < miny) miny = t->p2.y;
        if(t->p0.y > maxy) maxy = t->p0.y;
        if(t->p1.y > maxy) maxy = t->p1.y;
        if(t->p2.y > maxy) maxy = t->p2.y;
    }
    h = maxy - miny;
    return (h > 1e-6f) ? h : 0.0f;
}
#endif

#if 0
static float mesh_model_miny(const Mesh* m){
    if(!m || !m->tris || m->tri_count == 0) return 0.0f;

    // Prefer bbox if it looks valid, otherwise compute from triangles.
    float h = (m->bbox_max.y - m->bbox_min.y);
    if(h > 1e-6f) return m->bbox_min.y;

    float miny =  1.0e30f;
    for(size_t i=0;i<m->tri_count;i++){
        const Tri3D* t = &m->tris[i];
        if(t->p0.y < miny) miny = t->p0.y;
        if(t->p1.y < miny) miny = t->p1.y;
        if(t->p2.y < miny) miny = t->p2.y;
    }
    return (miny < 1.0e29f) ? miny : 0.0f;
}
#endif

static void build_decal(Decal* out, Vec3 pos, Vec3 n, float size, const Texture* tex){
    if(!out) return;
    *out = (Decal){0};
    if(!tex || !tex->pixels) return;
    if(size <= 0.0f) size = 0.10f;

    float ay = n.y;
    if(ay < 0.0f) ay = -ay;
    Vec3 up = (ay < 0.99f) ? v3(0,1,0) : v3(1,0,0);
    Vec3 t = v3_norm(v3_cross(up, n));
    Vec3 b = v3_norm(v3_cross(n, t));

    float hs = 0.5f * size;
    const float eps = 0.002f;
    Vec3 c = v3_add(pos, v3_mul(n, eps));

    Vec3 p0 = v3_add(v3_add(c, v3_mul(t, -hs)), v3_mul(b, -hs));
    Vec3 p1 = v3_add(v3_add(c, v3_mul(t, +hs)), v3_mul(b, -hs));
    Vec3 p2 = v3_add(v3_add(c, v3_mul(t, +hs)), v3_mul(b, +hs));
    Vec3 p3 = v3_add(v3_add(c, v3_mul(t, -hs)), v3_mul(b, +hs));

    out->t0 = (Tri3D){p0,p1,p2, v2(0,0),v2(1,0),v2(1,1), tex, false, true, false, false};
    out->t1 = (Tri3D){p0,p2,p3, v2(0,0),v2(1,1),v2(0,1), tex, false, true, false, false};
}



typedef struct {
    int x,y,w,h;
    int xoff,yoff,xadv;
    int valid;
} Glyph;

typedef struct {
    Texture atlas;
    Glyph glyphs[256];
    int line_h;
    int base;
} BitmapFont;

static void font_free(BitmapFont* f){
    if(!f) return;
    tex_free(&f->atlas);
    memset(f, 0, sizeof(*f));
}

static int parse_kv_int(const char* line, const char* key, int defv){
    const char* p = strstr(line, key);
    if(!p) return defv;
    p += (int)strlen(key);
    return (int)strtol(p, NULL, 10);
}

static bool font_load(BitmapFont* out, const char* bmp_path, const char* fnt_path){
    if(!out || !bmp_path || !fnt_path) return false;
    memset(out, 0, sizeof(*out));
    if(!tex_load_bmp(&out->atlas, bmp_path)) return false;
    FILE* f = fopen(fnt_path, "rb");
    if(!f){ font_free(out); return false; }
    char line[512];
    out->line_h = 8;
    out->base = 0;
    while(fgets(line, sizeof(line), f)){
        if(strncmp(line, "common ", 7) == 0){
            out->line_h = parse_kv_int(line, "lineHeight=", out->line_h);
            out->base = parse_kv_int(line, "base=", out->base);
        }else if(strncmp(line, "char ", 5) == 0){
            int id = parse_kv_int(line, "id=", -1);
            if(id < 0 || id > 255) continue;
            Glyph* g = &out->glyphs[id];
            g->x = parse_kv_int(line, "x=", 0);
            g->y = parse_kv_int(line, "y=", 0);
            g->w = parse_kv_int(line, "width=", 0);
            g->h = parse_kv_int(line, "height=", 0);
            g->xoff = parse_kv_int(line, "xoffset=", 0);
            g->yoff = parse_kv_int(line, "yoffset=", 0);
            g->xadv = parse_kv_int(line, "xadvance=", g->w);
            g->valid = 1;
        }
    }
    fclose(f);
    return out->atlas.pixels != NULL;
}

static void fb_blit_subsprite_black_transparent_scaled(Framebuffer* fb, const Texture* tex,
                                                        int sx, int sy, int sw, int sh,
                                                        int dx, int dy, int dw, int dh){
    if(!fb || !fb->color || !tex || !tex->pixels || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0) return;
    int x0 = dx, y0 = dy, x1 = dx + dw - 1, y1 = dy + dh - 1;
    if(x0 < fb->clip_x0) x0 = fb->clip_x0;
    if(y0 < fb->clip_y0) y0 = fb->clip_y0;
    if(x1 > fb->clip_x1) x1 = fb->clip_x1;
    if(y1 > fb->clip_y1) y1 = fb->clip_y1;
    if(x0 > x1 || y0 > y1) return;
    for(int py=y0; py<=y1; ++py){
        int ry = py - dy;
        int ty = sy + (int)((int64_t)ry * sh / dh);
        if(ty < sy) ty = sy;
        if(ty >= sy + sh) ty = sy + sh - 1;
        for(int px=x0; px<=x1; ++px){
            int rx = px - dx;
            int tx = sx + (int)((int64_t)rx * sw / dw);
            if(tx < sx) tx = sx;
            if(tx >= sx + sw) tx = sx + sw - 1;
            uint32_t c = tex->pixels[(size_t)ty * (size_t)tex->w + (size_t)tx];
            if((c & 0x00FFFFFFu) == 0) continue;
            fb->color[(size_t)py * (size_t)fb->w + (size_t)px] = c;
        }
    }
}

static int font_measure_text(const BitmapFont* f, const char* text, int scale){
    if(!f || !text) return 0;
    int x = 0, maxx = 0;
    for(const unsigned char* p=(const unsigned char*)text; *p; ++p){
        if(*p == '\n'){ if(x > maxx) maxx = x; x = 0; continue; }
        const Glyph* g = &f->glyphs[*p];
        int adv = (g->valid ? g->xadv : 8) * scale;
        x += adv;
    }
    if(x > maxx) maxx = x;
    return maxx;
}

static int font_measure_text_scaled(const BitmapFont* f, const char* text, int scale_num, int scale_den){
    if(!f || !text || scale_num <= 0 || scale_den <= 0) return 0;
    int x = 0, maxx = 0;
    for(const unsigned char* p=(const unsigned char*)text; *p; ++p){
        if(*p == '\n'){
            if(x > maxx) maxx = x;
            x = 0;
            continue;
        }
        const Glyph* g = &f->glyphs[*p];
        int adv_base = (g->valid ? g->xadv : 8);
        int adv = (adv_base * scale_num + scale_den - 1) / scale_den;
        if(adv < 1) adv = 1;
        x += adv;
    }
    if(x > maxx) maxx = x;
    return maxx;
}

typedef struct {
    int min_x, min_y, max_x, max_y;
    int width, height;
} TextBounds;

static TextBounds font_measure_bounds_scaled(const BitmapFont* f, const char* text, int scale_num, int scale_den){
    TextBounds b = {0,0,0,0,0,0};
    if(!f || !text || scale_num <= 0 || scale_den <= 0) return b;

    int cx = 0, cy = 0;
    int line_step = (f->line_h * scale_num + scale_den - 1) / scale_den;
    if(line_step < 1) line_step = 1;
    int min_x = 0, min_y = 0, max_x = 0, max_y = line_step;
    int have = 0;

    for(const unsigned char* p=(const unsigned char*)text; *p; ++p){
        if(*p == '\n'){
            cx = 0;
            cy += line_step;
            if(cy + line_step > max_y) max_y = cy + line_step;
            continue;
        }

        const Glyph* g = &f->glyphs[*p];
        if(g->valid && g->w > 0 && g->h > 0){
            int dx = cx + (g->xoff * scale_num) / scale_den;
            int dy = cy + (g->yoff * scale_num) / scale_den;
            int dw = (g->w * scale_num + scale_den - 1) / scale_den;
            int dh = (g->h * scale_num + scale_den - 1) / scale_den;
            if(dw < 1) dw = 1;
            if(dh < 1) dh = 1;
            if(!have){
                min_x = dx; min_y = dy; max_x = dx + dw; max_y = dy + dh; have = 1;
            }else{
                if(dx < min_x) min_x = dx;
                if(dy < min_y) min_y = dy;
                if(dx + dw > max_x) max_x = dx + dw;
                if(dy + dh > max_y) max_y = dy + dh;
            }
        }

        int adv = ((g->valid ? g->xadv : 8) * scale_num + scale_den - 1) / scale_den;
        if(adv < 1) adv = 1;
        cx += adv;
        if(cx > max_x) max_x = cx;
    }

    if(!have){
        b.min_x = 0; b.min_y = 0; b.max_x = 0; b.max_y = line_step;
        b.width = 0; b.height = line_step;
        return b;
    }

    if(min_x > 0) min_x = 0;
    if(min_y > 0) min_y = 0;
    b.min_x = min_x; b.min_y = min_y; b.max_x = max_x; b.max_y = max_y;
    b.width = max_x - min_x;
    b.height = max_y - min_y;
    if(b.width < 0) b.width = 0;
    if(b.height < 1) b.height = 1;
    return b;
}

static void font_draw_text_scaled(Framebuffer* fb, const BitmapFont* f,
                                  int x, int y, int scale_num, int scale_den,
                                  const char* text){
    if(!fb || !f || !text || scale_num <= 0 || scale_den <= 0) return;
    int cx = x, cy = y;
    int line_step = (f->line_h * scale_num + scale_den - 1) / scale_den;
    if(line_step < 1) line_step = 1;
    for(const unsigned char* p=(const unsigned char*)text; *p; ++p){
        if(*p == '\n'){
            cx = x;
            cy += line_step;
            continue;
        }
        const Glyph* g = &f->glyphs[*p];
        if(g->valid && g->w > 0 && g->h > 0){
            int dx = cx + (g->xoff * scale_num) / scale_den;
            int dy = cy + (g->yoff * scale_num) / scale_den;
            int dw = (g->w * scale_num + scale_den - 1) / scale_den;
            int dh = (g->h * scale_num + scale_den - 1) / scale_den;
            if(dw < 1) dw = 1;
            if(dh < 1) dh = 1;
            fb_blit_subsprite_black_transparent_scaled(fb, &f->atlas,
                g->x, g->y, g->w, g->h,
                dx, dy, dw, dh);
            cx += (g->xadv * scale_num + scale_den - 1) / scale_den;
        }else{
            int adv = (8 * scale_num + scale_den - 1) / scale_den;
            cx += adv < 1 ? 1 : adv;
        }
    }
}

static void font_draw_text(Framebuffer* fb, const BitmapFont* f, int x, int y, int scale, const char* text){
    if(scale <= 0) return;
    font_draw_text_scaled(fb, f, x, y, scale, 1, text);
}

static int marker_name_is_destination(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "destination", 11) == 0;
}

static int marker_name_is_shells(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "shells", 6) == 0;
}

static int marker_name_is_armor(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "armor", 5) == 0;
}

static int marker_name_is_medkit(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "medkit", 6) == 0;
}

static int marker_name_is_plasmagun_item(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "plasmagun_item", 14) == 0;
}

static int marker_name_is_plasmaball(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "plasmaball", 10) == 0;
}

static int marker_name_is_secret(const char* name){
    if(!name) return 0;
    return _strnicmp(name, "secret", 6) == 0;
}

typedef struct PickupState {
    uint8_t* collected;
    size_t count;
} PickupState;

static bool pickup_state_init(PickupState* ps, size_t count){
    if(!ps) return false;
    ps->collected = NULL;
    ps->count = count;
    if(count == 0) return true;
    ps->collected = (uint8_t*)calloc(count, sizeof(uint8_t));
    return ps->collected != NULL;
}

static void pickup_state_free(PickupState* ps){
    if(!ps) return;
    free(ps->collected);
    ps->collected = NULL;
    ps->count = 0;
}

static bool pickup_state_resize(PickupState* ps, size_t new_count){
    if(!ps) return false;
    if(new_count == ps->count) return true;
    if(new_count == 0){
        free(ps->collected);
        ps->collected = NULL;
        ps->count = 0;
        return true;
    }
    uint8_t* nn = (uint8_t*)realloc(ps->collected, new_count * sizeof(uint8_t));
    if(!nn) return false;
    if(new_count > ps->count) memset(nn + ps->count, 0, new_count - ps->count);
    ps->collected = nn;
    ps->count = new_count;
    return true;
}


static bool load_runtime_map(World* world, PickupState* pickup_state, EnemySystem* enemies,
                             FpsController* ctrl, float* vel_y, bool* on_ground,
                             float* bob_phase, float* bob_blend, float* hurt_timer,
                             bool* player_dead, float* death_anim, bool* idle_anchor_valid,
                             float* preview_update_accum, Vec3* preview_last_cam_pos, Vec3* preview_last_aim,
                             int* current_ep1_map, bool* game_completed,
                             float* gameplay_msg_timer, char* gameplay_msg, size_t gameplay_msg_sz,
                             const char* exe_dir, const char* rel_path, const char* label, int next_map_index,
                             bool multiplayer_mode,
                             Texture* tex_wall, Texture* tex_wall2, Texture* tex_wall3, Texture* tex_wall4, Texture* tex_wall5, Texture* tex_wall6, Texture* tex_wall7,
                             Texture* tex_floor, Texture* tex_floor2, Texture* tex_floor3, Texture* tex_floor4, Texture* tex_floor5, Texture* tex_floor6, Texture* tex_floor7,
                             Texture* tex_ceil, Texture* tex_ceil2, Texture* tex_ceil3, Texture* tex_ceil4, Texture* tex_ceil5, Texture* tex_ceil6, Texture* tex_ceil7,
                             Texture* tex_stair, Texture* tex_door, Texture* tex_destination, Texture* tex_switch){
    World next_world = (World){0};
    char next_obj_path[1024];
    path_build(next_obj_path, (int)sizeof(next_obj_path), exe_dir, rel_path);
    if(!world_load_obj_map(&next_world, next_obj_path,
            tex_wall, tex_wall2, tex_wall3, tex_wall4, tex_wall5, tex_wall6, tex_wall7,
            tex_floor, tex_floor2, tex_floor3, tex_floor4, tex_floor5, tex_floor6, tex_floor7,
            tex_ceil, tex_ceil2, tex_ceil3, tex_ceil4, tex_ceil5, tex_ceil6, tex_ceil7,
            tex_stair, tex_door, tex_door, tex_destination, tex_switch)){
        return false;
    }
    pickup_state_free(pickup_state);
    if(!pickup_state_init(pickup_state, next_world.marker_count)){
        world_free(&next_world);
        return false;
    }
    world_free(world);
    *world = next_world;
    enemy_sys_free(enemies);
    enemy_sys_init(enemies);
    if(!enemy_sys_load_gore_assets(enemies, exe_dir)){}
    enemy_sys_load_audio_assets(enemies, exe_dir);
    if(!multiplayer_mode) enemy_sys_spawn_from_world(enemies, world, PLAYER_HEIGHT);
    {
        Vec3 spawn = world->has_spawn ? world->spawn_pos : v3(0.0f, 0.0f, 0.0f);
        ctrl->pos = v3(spawn.x, spawn.y + CAMERA_EYE_HEIGHT, spawn.z);
        *vel_y = 0.0f;
        *on_ground = false;
        *bob_phase = 0.0f;
        *bob_blend = 0.0f;
        *hurt_timer = 0.0f;
        *player_dead = false;
        *death_anim = 0.0f;
        *idle_anchor_valid = false;
        *preview_update_accum = 0.0f;
        *preview_last_cam_pos = v3(1e9f,1e9f,1e9f);
        *preview_last_aim = v3(0,0,0);
        *current_ep1_map = next_map_index;
        *game_completed = false;
        *gameplay_msg_timer = 1.8f;
        snprintf(gameplay_msg, gameplay_msg_sz, "entered %s", label);
    }
    return true;
}

static bool summon_pickup_marker(World* world, PickupState* pickup_state, const char* name, Vec3 pos, Vec3 forward){
    if(!world || !pickup_state || !name) return false;
    if(!world_add_runtime_marker(world, name, pos, v3(1.0f, 1.0f, 1.0f), forward)) return false;
    if(!pickup_state_resize(pickup_state, world->marker_count)){
        world->marker_count--;
        return false;
    }
    pickup_state->collected[world->marker_count - 1] = 0;
    return true;
}

static bool find_homing_target(const EnemySystem* enemies, Vec3 ro, Vec3 aim_fwd, Vec3* out_dir){
    if(!enemies || !out_dir) return false;
    float best_score = -1e30f;
    bool found = false;
    for(int i=0; i<enemies->count; ++i){
        const Enemy* e = &enemies->items[i];
        if(!e->active) continue;
        if(e->state == ENEMY_DYING || e->state == ENEMY_CORPSE || e->hp <= 0.0f) continue;
        Vec3 target = v3(e->pos.x, e->pos.y + e->height * 0.55f, e->pos.z);
        Vec3 to = v3_sub(target, ro);
        float dist = v3_len(to);
        if(dist < 0.0001f) continue;
        Vec3 dir = v3_mul(to, 1.0f / dist);
        float dot = v3_dot(dir, aim_fwd);
        if(dot < 0.15f) continue;
        float score = dot * 4.0f - dist * 0.035f;
        if(score > best_score){
            best_score = score;
            *out_dir = dir;
            found = true;
        }
    }
    return found;
}

static void draw_hud_panel(Framebuffer* fb, const Texture* panel_tex, int x, int y, int w, int h){
    if(!fb || w <= 0 || h <= 0) return;
    if(panel_tex && panel_tex->pixels && panel_tex->w > 0 && panel_tex->h > 0){
        fb_blit_sprite_scaled_black_transparent(fb, panel_tex, x, y, w, h);
    }else{
        fb_fill_rect_blend(fb, x, y, w, h, 0x00000000u, 0.72f);
    }
}

static bool player_reached_destination(const World* w, Vec3 pos){
    if(!w) return false;
    for(size_t i=0; i<w->marker_count; ++i){
        const WorldMarker* m = &w->markers[i];
        if(!marker_name_is_destination(m->name)) continue;
        float dx = pos.x - m->pos.x;
        float dy = pos.y - (m->pos.y + CAMERA_EYE_HEIGHT * 0.15f);
        float dz = pos.z - m->pos.z;
        if(dx*dx + dy*dy + dz*dz <= (1.20f * 1.20f)) return true;
    }
    return false;
}




typedef struct {
    char lines[128][160];
    int count;
    int head;
} ConsoleLog;

static void console_log_add(ConsoleLog* log, const char* fmt, ...){
    if(!log || !fmt) return;
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    buf[sizeof(buf)-1] = 0;
    int idx = (log->count < 128) ? log->count++ : log->head;
    if(log->count >= 128) log->head = (log->head + 1) % 128;
    strncpy(log->lines[idx], buf, sizeof(log->lines[idx]) - 1);
    log->lines[idx][sizeof(log->lines[idx]) - 1] = 0;
}

static const char* console_log_get(const ConsoleLog* log, int i_from_oldest){
    if(!log || i_from_oldest < 0 || i_from_oldest >= log->count) return NULL;
    int idx = (log->count < 128) ? i_from_oldest : ((log->head + i_from_oldest) % 128);
    return log->lines[idx];
}

static int enemy_dead_count(const EnemySystem* s){
    if(!s) return 0;
    int n = 0;
    for(int i=0;i<s->count;i++){
        const Enemy* e = &s->items[i];
        if(!e->active) continue;
        if(e->state == ENEMY_DYING || e->state == ENEMY_CORPSE || e->hp <= 0.0f) n++;
    }
    return n;
}

static void draw_console_overlay(Framebuffer* fb, const BitmapFont* font,
                                 const ConsoleLog* log, const char* input,
                                 bool godmode, bool noclip, int kills, int enemies_total)
{
    if(!fb || !font) return;
    const int panel_h = fb->h * 11 / 25;
    fb_fill_rect(fb, 0, 0, fb->w, panel_h, 0x00000000u);
    fb_fill_rect(fb, 0, panel_h - 2, fb->w, 2, 0x00404040u);

    char status[256];
    snprintf(status, sizeof(status), "console  kills:%d/%d  godmod:%s  noclip:%s",
             kills, enemies_total, godmode ? "on" : "off", noclip ? "on" : "off");
    font_draw_text(fb, font, 8, 6, 1, status);

    int max_lines = (panel_h - 28) / (font->line_h + 1);
    if(max_lines < 1) max_lines = 1;
    int start = (log && log->count > max_lines) ? (log->count - max_lines) : 0;
    int y = 18;
    for(int i = start; log && i < log->count; ++i){
        const char* line = console_log_get(log, i);
        if(line) font_draw_text(fb, font, 8, y, 1, line);
        y += font->line_h + 1;
    }

    char prompt[192];
    snprintf(prompt, sizeof(prompt), "> %s", input ? input : "");
    font_draw_text(fb, font, 8, panel_h - font->line_h - 8, 1, prompt);
}



static void draw_player_hud(Framebuffer* fb, const BitmapFont* font,
                            const Texture* health_tex, const Texture* armor_tex, const Texture* ammo_tex,
                            const Texture* mainhud_tex, const Texture* face_tex,
                            int player_health, int player_armor, int ammo_count, const char* ammo_label,
                            float hud_slide_down)
{
    if(!fb || !font) return;
    if(player_health < 0) player_health = 0;
    if(player_health > 100) player_health = 100;
    if(player_armor < 0) player_armor = 0;
    if(player_armor > 999) player_armor = 999;
    if(ammo_count < 0) ammo_count = 0;
    if(!ammo_label || !ammo_label[0]) ammo_label = "ammo:";
    if(hud_slide_down < 0.0f) hud_slide_down = 0.0f;
    if(hud_slide_down > 1.0f) hud_slide_down = 1.0f;

    const int margin = 10;
    const int gap = 8;
    const int pad_x = 10;
    const int pad_y = 7;

    char hp_text[64];
    char armor_text[64];
    char shells_text[64];
    snprintf(hp_text, sizeof(hp_text), "%d", player_health);
    snprintf(armor_text, sizeof(armor_text), "%d", player_armor);
    snprintf(shells_text, sizeof(shells_text), "%d", ammo_count);

    const char* health_label = "health:";
    const char* armor_label = "armor:";
    const char* shells_label = ammo_label;

    int small_num = 1;
    int small_den = 1;
    int big_num = 2;
    int big_den = 1;

    TextBounds health_label_b = font_measure_bounds_scaled(font, health_label, small_num, small_den);
    TextBounds armor_label_b = font_measure_bounds_scaled(font, armor_label, small_num, small_den);
    TextBounds armor_num_b   = font_measure_bounds_scaled(font, armor_text, big_num, big_den);
    TextBounds hp_num_b      = font_measure_bounds_scaled(font, hp_text,    big_num, big_den);
    TextBounds ammo_label_b  = font_measure_bounds_scaled(font, shells_label, small_num, small_den);
    TextBounds ammo_num_b    = font_measure_bounds_scaled(font, shells_text,  big_num, big_den);

    int health_label_w = font_measure_text_scaled(font, health_label, small_num, small_den);
    int armor_label_w = font_measure_text_scaled(font, armor_label, small_num, small_den);
    int armor_num_w   = font_measure_text_scaled(font, armor_text,  big_num, big_den);
    int hp_num_w      = font_measure_text_scaled(font, hp_text,     big_num, big_den);
    int ammo_label_w  = font_measure_text_scaled(font, shells_label, small_num, small_den);
    int ammo_num_w    = font_measure_text_scaled(font, shells_text,  big_num, big_den);

    int armor_h = armor_label_b.height > armor_num_b.height ? armor_label_b.height : armor_num_b.height;
    int hp_h    = health_label_b.height > hp_num_b.height ? health_label_b.height : hp_num_b.height;
    int ammo_h  = ammo_label_b.height > ammo_num_b.height ? ammo_label_b.height : ammo_num_b.height;
    if(armor_h < 1) armor_h = font->line_h;
    if(hp_h < 1) hp_h = font->line_h;
    if(ammo_h < 1) ammo_h = font->line_h;

    int right_inner_w = armor_label_w + 6 + armor_num_w;
    int hp_inner_w = health_label_w + 6 + hp_num_w;
    if(hp_inner_w > right_inner_w) right_inner_w = hp_inner_w;
    int right_box_w = right_inner_w + pad_x * 2;
    int armor_box_h = armor_h + pad_y * 2;
    int hp_box_h = hp_h + pad_y * 2;

    int left_inner_w = ammo_label_w + 6 + ammo_num_w;
    int ammo_box_w = left_inner_w + pad_x * 2;
    int ammo_box_h = ammo_h + pad_y * 2;

    int slide_px = (int)(hud_slide_down * 44.0f + 0.5f);

    if(mainhud_tex && mainhud_tex->pixels && mainhud_tex->w > 0 && mainhud_tex->h > 0){
        int hud_h = mainhud_tex->h;
        int hud_y = fb->h - hud_h + slide_px;
        fb_blit_sprite_scaled(fb, mainhud_tex, 0, hud_y, fb->w, hud_h);
    }else{
        fb_fill_rect_blend(fb, 0, fb->h - 112 + slide_px, fb->w, 112, 0x00000000u, 0.82f);
    }

    int hp_x = fb->w - right_box_w - margin;
    int hp_y = fb->h - hp_box_h - margin + slide_px;
    int armor_x = hp_x;
    int armor_y = hp_y - armor_box_h - gap;
    int ammo_x = margin;
    int ammo_y = fb->h - ammo_box_h - margin + slide_px;

    draw_hud_panel(fb, armor_tex, armor_x, armor_y, right_box_w, armor_box_h);
    draw_hud_panel(fb, health_tex, hp_x, hp_y, right_box_w, hp_box_h);
    draw_hud_panel(fb, ammo_tex, ammo_x, ammo_y, ammo_box_w, ammo_box_h);

    fb_fill_rect(fb, armor_x, armor_y + armor_box_h - 2, right_box_w, 2, 0x002060C0u);
    fb_fill_rect(fb, hp_x, hp_y + hp_box_h - 2, right_box_w, 2, 0x00AA2020u);
    fb_fill_rect(fb, ammo_x, ammo_y + ammo_box_h - 2, ammo_box_w, 2, 0x00B08A20u);

    int armor_text_y = armor_y + pad_y + ((armor_h - armor_label_b.height) / 2) - armor_label_b.min_y;
    int armor_num_y  = armor_y + pad_y + ((armor_h - armor_num_b.height) / 2) - armor_num_b.min_y;
    int hp_text_y    = hp_y + pad_y + ((hp_h - health_label_b.height) / 2) - health_label_b.min_y;
    int hp_num_y     = hp_y + pad_y + ((hp_h - hp_num_b.height) / 2) - hp_num_b.min_y;
    int ammo_text_y  = ammo_y + pad_y + ((ammo_h - ammo_label_b.height) / 2) - ammo_label_b.min_y;
    int ammo_num_y   = ammo_y + pad_y + ((ammo_h - ammo_num_b.height) / 2) - ammo_num_b.min_y;

    font_draw_text_scaled(fb, font, armor_x + pad_x - armor_label_b.min_x, armor_text_y, small_num, small_den, armor_label);
    font_draw_text_scaled(fb, font, armor_x + right_box_w - pad_x - armor_num_w - armor_num_b.min_x, armor_num_y, big_num, big_den, armor_text);

    font_draw_text_scaled(fb, font, hp_x + pad_x - health_label_b.min_x, hp_text_y, small_num, small_den, health_label);
    font_draw_text_scaled(fb, font, hp_x + right_box_w - pad_x - hp_num_w - hp_num_b.min_x, hp_num_y, big_num, big_den, hp_text);

    font_draw_text_scaled(fb, font, ammo_x + pad_x - ammo_label_b.min_x, ammo_text_y, small_num, small_den, shells_label);
    font_draw_text_scaled(fb, font, ammo_x + ammo_box_w - pad_x - ammo_num_w - ammo_num_b.min_x, ammo_num_y, big_num, big_den, shells_text);

    if(face_tex && face_tex->pixels && face_tex->w > 0 && face_tex->h > 0){
        const int face_dst = 96;
        int hud_h = (mainhud_tex && mainhud_tex->h > 0) ? mainhud_tex->h : 112;
        int face_x = (fb->w - face_dst) / 2;
        int face_y = fb->h - hud_h + (hud_h - face_dst) / 2 + slide_px;
        if(face_y < 0) face_y = 0;
        fb_blit_sprite_scaled(fb, face_tex, face_x, face_y, face_dst, face_dst);
    }
}

static void draw_player_death_overlay(Framebuffer* fb, float death_anim)
{
    if(!fb) return;
    if(death_anim < 0.0f) death_anim = 0.0f;
    if(death_anim > 1.0f) death_anim = 1.0f;
    fb_fill_rect_blend(fb, 0, 0, fb->w, fb->h, 0x00000000u, 0.45f + death_anim * 0.55f);
    int vignette_h = (int)(fb->h * (0.12f + 0.24f * death_anim));
    if(vignette_h > 0){
        fb_fill_rect_blend(fb, 0, 0, fb->w, vignette_h, 0x00000000u, 0.85f);
        fb_fill_rect_blend(fb, 0, fb->h - vignette_h, fb->w, vignette_h, 0x00000000u, 0.92f);
    }
}

typedef struct LoadingPhaseState {
    DWORD start_ms;
    DWORD next_swap_ms;
    int msg_idx;
} LoadingPhaseState;

static void loading_phase_begin(LoadingPhaseState* st){
    if(!st) return;
    st->start_ms = timeGetTime();
    st->next_swap_ms = st->start_ms;
    st->msg_idx = 0;
}

static void loading_phase_draw(Platform* plat, Framebuffer* fb, const BitmapFont* font,
                               LoadingPhaseState* st, float progress, const char* detail)
{
    static const char* msgs[] = { "loading alien UFOs...", "loading aliens", "loading bullets" };
    if(!plat || !fb || !st) return;
    (void)platform_pump(plat);
    DWORD now = timeGetTime();
    if(now >= st->next_swap_ms){
        st->msg_idx = rand() % 3;
        st->next_swap_ms = now + 1000u + (DWORD)(rand() % 2001);
    }
    if(progress < 0.0f) progress = 0.0f;
    if(progress > 1.0f) progress = 1.0f;

    fb_set_clip(fb, 0, 0, fb->w-1, fb->h-1);
    fb_clear(fb, 0x00000000u);
    fb_clear_z(fb, -1e30f);

    int bar_w = fb->w * 3 / 5;
    int bar_h = 20;
    int bar_x = (fb->w - bar_w) / 2;
    int bar_y = fb->h / 2 + 24;
    fb_fill_rect(fb, bar_x-2, bar_y-2, bar_w+4, bar_h+4, 0x00383838u);
    fb_fill_rect(fb, bar_x, bar_y, bar_w, bar_h, 0x00101010u);
    fb_fill_rect(fb, bar_x, bar_y, (int)(bar_w * progress + 0.5f), bar_h, 0x0088ff88u);

    if(font && font->atlas.pixels){
        const char* title = msgs[st->msg_idx];
        int tw = font_measure_text(font, title, 2);
        font_draw_text(fb, font, (fb->w - tw)/2, fb->h/2 - 36, 2, title);
        if(detail && detail[0]){
            int dw = font_measure_text(font, detail, 1);
            font_draw_text(fb, font, (fb->w - dw)/2, bar_y + 30, 1, detail);
        }
    }
    platform_present(plat, fb);
}

static void loading_phase_wait(Platform* plat, Framebuffer* fb, const BitmapFont* font,
                               LoadingPhaseState* st, float progress, const char* detail,
                               DWORD min_ms)
{
    if(!st) return;
    DWORD end_ms = timeGetTime() + min_ms;
    do{
        loading_phase_draw(plat, fb, font, st, progress, detail);
        Sleep(16);
    }while(plat && plat->running && timeGetTime() < end_ms);
}

static bool try_axis_step_or_slope_move(const World* world, Vec3* pos, float radius,
                                       float dx, float dz, bool x_axis)
{
    if(!world || !pos) return false;

    const float step_height = g_player_step_height;
    Vec3 stepped = *pos;
    if(x_axis) stepped.x += dx; else stepped.z += dz;

    const float want_x = stepped.x;
    const float want_z = stepped.z;
    const float cur_foot_y = pos->y - g_player_eye_height;

    float floor_y = 0.0f;
    Vec3 floor_n = v3(0, 1, 0);
    if(!world_probe_floor_info(world,
                               want_x, want_z,
                               cur_foot_y + step_height + 0.35f,
                               cur_foot_y - 0.35f,
                               &floor_y, &floor_n))
        return false;

    const float rise = floor_y - cur_foot_y;
    const float slope_len = sqrtf(floor_n.x*floor_n.x + floor_n.z*floor_n.z);
    const bool walkable = (floor_n.y > 0.28f) || (slope_len < 1e-4f);
    if(!walkable) return false;
    if(rise > step_height + 0.08f) return false;
    if(rise < -0.35f) return false;

    if(rise > 0.0f){
        const float smooth_rise_cap = PLAYER_STEP_SMOOTH_MAX_RISE_PER_SOLVE;
        const float smooth_rise = (rise > smooth_rise_cap) ? smooth_rise_cap : rise;
        stepped.y += smooth_rise;
    }

    bool hit = player_world_collide_dims(world, &stepped, radius, g_player_eye_height, g_player_height, g_player_step_height);
    const float cross_drift = x_axis ? fabsf(stepped.z - pos->z) : fabsf(stepped.x - pos->x);
    const float axis_err = x_axis ? fabsf(stepped.x - want_x) : fabsf(stepped.z - want_z);

    if(axis_err <= fx16_to_float(fx16_from_float(0.020f)) && cross_drift <= fx16_to_float(fx16_from_float(0.0035f))){
        if(x_axis) pos->x = stepped.x; else pos->z = stepped.z;
        if(stepped.y > pos->y) pos->y = stepped.y;
        if(!hit) *pos = stepped;
        return true;
    }
    return false;
}

static void move_player_no_slide(const World* world, Vec3* pos, float radius, Vec3 disp){
    if(!world || !pos) return;

    const fx16 adx = fx16_abs(fx16_from_float(disp.x));
    const fx16 adz = fx16_abs(fx16_from_float(disp.z));
    const fx16 total = fx16_max(adx, adz);
    const fx16 max_step_fx = fx16_from_float(0.12f);

    int steps = (total > 0) ? (int)((total + max_step_fx - 1) / max_step_fx) : 1;
    if(steps < 1) steps = 1;
    if(steps > 16) steps = 16;

    const float sx = disp.x / (float)steps;
    const float sz = disp.z / (float)steps;

    for(int i=0; i<steps; ++i){
        if(fabsf(sx) > 1e-8f){
            Vec3 try_pos = *pos;
            try_pos.x += sx;
            const float want_x = try_pos.x;
            const float keep_z = pos->z;
            bool hit = player_world_collide_dims(world, &try_pos, radius, g_player_eye_height, g_player_height, g_player_step_height);
            const float x_err = fabsf(try_pos.x - want_x);
            const float z_drift = fabsf(try_pos.z - keep_z);
            if(!hit){
                *pos = try_pos;
                pos->z = keep_z;
            }else if(x_err <= 0.0010f && z_drift <= 0.0010f){
                pos->x = try_pos.x;
                pos->y = try_pos.y;
            }else{
                (void)try_axis_step_or_slope_move(world, pos, radius, sx, 0.0f, true);
            }
        }
        if(fabsf(sz) > 1e-8f){
            Vec3 try_pos = *pos;
            try_pos.z += sz;
            const float want_z = try_pos.z;
            const float keep_x = pos->x;
            bool hit = player_world_collide_dims(world, &try_pos, radius, g_player_eye_height, g_player_height, g_player_step_height);
            const float z_err = fabsf(try_pos.z - want_z);
            const float x_drift = fabsf(try_pos.x - keep_x);
            if(!hit){
                *pos = try_pos;
                pos->x = keep_x;
            }else if(z_err <= 0.0010f && x_drift <= 0.0010f){
                pos->z = try_pos.z;
                pos->y = try_pos.y;
            }else{
                (void)try_axis_step_or_slope_move(world, pos, radius, 0.0f, sz, false);
            }
        }
    }
}

static void apply_player_slope_slide(const World* world, Vec3* pos, float radius, float dt){
    if(!world || !pos || dt <= 0.0f) return;

    const float foot_y = pos->y - g_player_eye_height;
    float floor_y = 0.0f;
    Vec3 floor_n = v3(0, 1, 0);
    if(!world_probe_floor_info(world,
                               pos->x, pos->z,
                               foot_y + PLAYER_STEP_HEIGHT + 0.20f,
                               foot_y - 0.18f,
                               &floor_y, &floor_n))
        return;

    const float slope_len = sqrtf(floor_n.x*floor_n.x + floor_n.z*floor_n.z);
    const bool walkable = (floor_n.y > 0.28f) || (slope_len < 1e-4f);
    /*
       Do not slide on almost-flat floors. Imported OBJ maps often split flat ground
       into many triangles with tiny normal variation, which can look like the player
       is "sliding while idle". Only enable auto-slide on clearly sloped walkable floors.
    */
    const bool is_slope = walkable && slope_len > 0.30f && floor_n.y < 0.955f;
    if(!is_slope) return;

    Vec3 downhill = v3(floor_n.x, 0.0f, floor_n.z);
    float downhill_len = v3_len(downhill);
    if(downhill_len <= 1e-6f) return;
    downhill = v3_mul(downhill, 1.0f / downhill_len);

    const float steepness = clampf((slope_len - 0.28f) / 0.52f, 0.0f, 1.0f);
    const float slide_speed = (PLAYER_SPEED * 0.08f) + (PLAYER_SPEED * 0.45f * steepness);
    move_player_no_slide(world, pos, radius, v3_mul(downhill, slide_speed * dt));
    player_world_resolve_vertical_only(world, pos, radius);
}

static bool player_world_collide_dims(const World* world, Vec3* pos, float radius,
                                      float eye_height, float player_height, float step_height)
{
    if(!world || !pos) return false;
    Vec3 feet = *pos;
    feet.y -= eye_height;
    bool any = world_collide_entity(world, &feet, radius, player_height, step_height);
    *pos = feet;
    pos->y += eye_height;
    return any;
}

static void player_world_resolve_vertical_only_dims(const World* world, Vec3* pos, float radius,
                                                    float eye_height, float player_height, float step_height)
{
    if(!world || !pos) return;
    const float keep_x = pos->x;
    const float keep_z = pos->z;
    player_world_collide_dims(world, pos, radius, eye_height, player_height, step_height);
    pos->x = keep_x;
    pos->z = keep_z;
}

static bool player_can_use_dims(const World* world, Vec3 pos, float radius,
                                float eye_height, float player_height, float step_height)
{
    Vec3 test = pos;
    const float old_y = test.y;
    player_world_resolve_vertical_only_dims(world, &test, radius, eye_height, player_height, step_height);
    const float dx = fabsf(test.x - pos.x);
    const float dz = fabsf(test.z - pos.z);
    const float dy = fabsf(test.y - old_y);
    return (dx <= 0.0015f && dz <= 0.0015f && dy <= 0.0015f);
}

static void player_world_resolve_vertical_only(const World* world, Vec3* pos, float radius){
    player_world_resolve_vertical_only_dims(world, pos, radius, g_player_eye_height, g_player_height, g_player_step_height);
}

static void warm_up_spawn_frame(Platform* plat, Framebuffer* fb, const BitmapFont* font,
                                LoadingPhaseState* st,
                                const World* world, const EnemySystem* enemies, const EnemyRenderAssets* enemy_assets,
                                const Mesh* vm_mesh, Vec3 player_pos, float yaw, float pitch)
{
    if(!plat || !fb || !world) return;

    loading_phase_draw(plat, fb, font, st, 0.97f, "warming up spawn and renderer...");

    Camera cam;
    cam.pos = player_pos;
    cam.yaw = yaw;
    cam.pitch = pitch;
    cam.roll = 0.0f;

    for(int i=0; i<3; ++i){
        fb_set_clip(fb, 0, 0, FB_W - 1, FB_H - 1);
        fb_clear(fb, 0x00202020u);
        fb_clear_z(fb, -1e30f);
        renderer_draw_world(fb, world, &cam, CAMERA_FOV_DEG);
        if(enemies && enemy_assets){
            enemy_sys_draw((EnemySystem*)enemies, (EnemyRenderAssets*)enemy_assets, fb, world, &cam, CAMERA_FOV_DEG);
        }
        if(vm_mesh && vm_mesh->tri_count > 0){
            Vec3 dummy_muzzle = v3(0,0,0);
            int dummy_ok = 0;
            renderer_draw_viewmodel(fb, vm_mesh, CAMERA_FOV_DEG,
                                    1.18f, v3(0.00f, -0.84f, 2.85f), v3(-1.5f, 0.0f, 0.0f),
                                    &dummy_muzzle, &dummy_ok);
        }
        platform_present(plat, fb);
        (void)platform_pump(plat);
    }
}

#if 0
static void present_loading_screen(Platform* plat, Framebuffer* fb, const BitmapFont* font, DWORD duration_ms){
    static const char* msgs[] = { "loading alien UFOs...", "loading aliens", "loading bullets" };
    if(!plat || !fb) return;
    DWORD start = timeGetTime();
    DWORD now = start;
    DWORD next_swap = start;
    int msg_idx = 0;
    while(plat->running && (now - start) < duration_ms){
        (void)platform_pump(plat);
        now = timeGetTime();
        if(now >= next_swap){
            msg_idx = rand() % 3;
            next_swap = now + 1000u + (DWORD)(rand() % 2001);
        }
        float t = (float)(now - start) / (float)duration_ms;
        if(t < 0.0f) t = 0.0f;
        if(t > 1.0f) t = 1.0f;
        fb_set_clip(fb, 0, 0, fb->w-1, fb->h-1);
        fb_clear(fb, 0x00000000u);
        fb_clear_z(fb, -1e30f);
        int bar_w = fb->w * 3 / 5;
        int bar_h = 20;
        int bar_x = (fb->w - bar_w) / 2;
        int bar_y = fb->h / 2 + 24;
        fb_fill_rect(fb, bar_x-2, bar_y-2, bar_w+4, bar_h+4, 0x00383838u);
        fb_fill_rect(fb, bar_x, bar_y, bar_w, bar_h, 0x00101010u);
        fb_fill_rect(fb, bar_x, bar_y, (int)(bar_w * t + 0.5f), bar_h, 0x0088ff88u);
        if(font && font->atlas.pixels){
            const char* title = msgs[msg_idx];
            int tw = font_measure_text(font, title, 2);
            font_draw_text(fb, font, (fb->w - tw)/2, fb->h/2 - 32, 2, title);
            font_draw_text(fb, font, (fb->w - font_measure_text(font, "loading...", 1))/2, bar_x > 0 ? bar_y + 30 : bar_y + 30, 1, "loading...");
        }
        platform_present(plat, fb);
        Sleep(16);
    }
}
#endif

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE hPrev, LPSTR lpCmdLine, int nCmdShow){

    (void)hInstance;
    (void)hPrev;
    (void)lpCmdLine;
    (void)nCmdShow;

    Platform plat;
    if(!platform_init(&plat, FB_W, FB_H)){
        MessageBoxA(NULL, "Failed to init Win32 platform", "zz", MB_ICONERROR);
        return 1;
    }

    // Improve sleep precision for our FPS limiter.
    timeBeginPeriod(1);

    Framebuffer fb;
    if(!fb_init(&fb, FB_W, FB_H)){
        MessageBoxA(NULL, "Failed to allocate framebuffer", "zz", MB_ICONERROR);
        platform_shutdown(&plat);
        timeEndPeriod(1);
        return 1;
    }


    char exe_dir[1024];
    if(!platform_get_exe_dir(exe_dir, (int)sizeof(exe_dir))) exe_dir[0] = 0;

    ClientNetState mp;
    ClientRemotePlayer mp_remote = {0};
    ClientPlayerVisualSet mp_visuals = {0};
    char player_name[MP_MAX_NAME + 1] = {0};
    char requested_mp_pw[16] = {0};
    char server_addr[MP_SERVER_ADDR_MAX + 1] = {0};
    float startup_spawn[3] = {0};
    bool startup_multiplayer = false;
    bool mp_lib_ok = client_net_startup();
    client_net_init(&mp);
    client_net_load_server_addr(exe_dir, server_addr, (int)sizeof(server_addr));
    if(!client_profile_load_name(exe_dir, player_name, (int)sizeof(player_name)) || !player_name[0]){
        if(!client_dialog_input_box(hInstance, "Nickname", "enter nickname", player_name, (int)sizeof(player_name), 0) || !player_name[0]){
            strncpy(player_name, "player", MP_MAX_NAME);
        }
        client_profile_save_name(exe_dir, player_name);
    }
    if(client_dialog_input_box(hInstance, "Multiplayer", "enter server PW for multiplayer(leave blank if singelplayer)", requested_mp_pw, (int)sizeof(requested_mp_pw), 1)){
        if(strlen(requested_mp_pw) == 5 && mp_lib_ok){
            if(client_net_connect(&mp, server_addr, requested_mp_pw, player_name, startup_spawn)){
                startup_multiplayer = true;
            }else{
                MessageBoxA(NULL, "multiplayer connect failed. starting singleplayer instead.", "client", MB_ICONWARNING);
            }
        }
    }
    if(startup_multiplayer){
        if(!client_player_visuals_load(&mp_visuals, exe_dir)){
            MessageBoxA(NULL, "Failed to load DATA/assets/enemy/enemy_type1/enemy1.obj for multiplayer player visuals.", "client", MB_ICONWARNING);
        }
    }

    /* Keep the startup dialogs in windowed mode, then switch to fullscreen. */
    platform_toggle_fullscreen(&plat);

    Texture tex_flash={0}, tex_hud={0}, tex_hole={0}, tex_sky={0};
    Texture tex_hud_health={0}, tex_hud_armor={0}, tex_hud_ammo={0};
    Texture tex_mainhud={0};
    Texture tex_face_80={0}, tex_face_50={0}, tex_face_30={0}, tex_face_10={0}, tex_face_dead={0}, tex_face_gmod={0};
    char path[1024];

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gun model\\shotgun\\flash.bmp");
    tex_load_bmp(&tex_flash, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\mainhud.bmp");
    tex_load_bmp(&tex_mainhud, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\health_tex.bmp");
    tex_load_bmp(&tex_hud_health, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\armor_tex.bmp");
    tex_load_bmp(&tex_hud_armor, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\ammo_tex.bmp");
    tex_load_bmp(&tex_hud_ammo, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\face\\F_80_normal.bmp");
    tex_load_bmp(&tex_face_80, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\face\\F_50_normal.bmp");
    tex_load_bmp(&tex_face_50, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\face\\F_30_normal.bmp");
    tex_load_bmp(&tex_face_30, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\face\\F_10_normal.bmp");
    tex_load_bmp(&tex_face_10, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\face\\F_dead.bmp");
    tex_load_bmp(&tex_face_dead, path);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\HUDs\\face\\F_gmod.bmp");
    tex_load_bmp(&tex_face_gmod, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gun model\\gun general tex\\gun_fire_hole.bmp");
    tex_load_bmp(&tex_hole, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\sky.bmp");
    tex_load_bmp(&tex_sky, path);

    // Map textures (generated BMPs)
    Texture tex_wall  = {0};
    Texture tex_wall2 = {0};
    Texture tex_wall3 = {0};
    Texture tex_wall4 = {0};
    Texture tex_wall5 = {0};
    Texture tex_wall6 = {0};
    Texture tex_wall7 = {0};
    Texture tex_floor = {0};
    Texture tex_floor2= {0};
    Texture tex_floor3= {0};
    Texture tex_floor4= {0};
    Texture tex_floor5= {0};
    Texture tex_floor6= {0};
    Texture tex_floor7= {0};
    Texture tex_ceil  = {0};
    Texture tex_ceil2 = {0};
    Texture tex_ceil3 = {0};
    Texture tex_ceil4 = {0};
    Texture tex_ceil5 = {0};
    Texture tex_ceil6 = {0};
    Texture tex_ceil7 = {0};
    Texture tex_stair = {0};
    Texture tex_door  = {0};
    Texture tex_switch = {0};
    Texture tex_destination = {0};
    BitmapFont ui_font = {0};
    BitmapFont hud_font = {0};
    BitmapFont gameplay_font = {0};

    bool console_open = false;
    bool tilde_prev = false;
    bool godmode = false;
    bool infinite_ammo = false;
    bool silverbullet = false;
    bool homing_bullet = false;
    bool noclip = false;
    bool classic_keybinds = false;
    bool ctrl_fire_prev = false;
    char console_input[128] = {0};
    ConsoleLog console_log = {0};
    int kill_count = 0;
    int last_dead_count = 0;
    bool last_destination_reached = false;
    bool last_combat_state = false;
    int player_health = 100;
    int player_armor = 0;
    int player_shells = 12;
    int player_plasma = 0;
    bool player_has_plasmagun = false;
    bool player_dead = false;
    float death_anim = 0.0f;
    float gameplay_msg_timer = 0.0f;
    char gameplay_msg[128] = {0};
    Mesh pickup_shells_mesh = {0};
    Mesh pickup_armor_mesh = {0};
    Mesh pickup_medkit_mesh = {0};
    Mesh pickup_plasmagun_mesh = {0};
    Mesh pickup_plasmaball_mesh = {0};
    PickupState pickup_state = {0};

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall.bmp");
    tex_load_bmp(&tex_wall, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall2.bmp");
    if(!tex_load_bmp(&tex_wall2, path)) tex_wall2 = tex_wall;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall3.bmp");
    if(!tex_load_bmp(&tex_wall3, path)) tex_wall3 = tex_wall;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall4.bmp");
    if(!tex_load_bmp(&tex_wall4, path)) tex_wall4 = tex_wall;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall5.bmp");
    if(!tex_load_bmp(&tex_wall5, path)) tex_wall5 = tex_wall;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall6.bmp");
    if(!tex_load_bmp(&tex_wall6, path)) tex_wall6 = tex_wall;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\wall7.bmp");
    if(!tex_load_bmp(&tex_wall7, path)) tex_wall7 = tex_wall;

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor.bmp");
    tex_load_bmp(&tex_floor, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor2.bmp");
    if(!tex_load_bmp(&tex_floor2, path)) tex_floor2 = tex_floor;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor3.bmp");
    if(!tex_load_bmp(&tex_floor3, path)) tex_floor3 = tex_floor;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor4.bmp");
    if(!tex_load_bmp(&tex_floor4, path)) tex_floor4 = tex_floor;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor5.bmp");
    if(!tex_load_bmp(&tex_floor5, path)) tex_floor5 = tex_floor;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor6.bmp");
    if(!tex_load_bmp(&tex_floor6, path)) tex_floor6 = tex_floor;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\floor7.bmp");
    if(!tex_load_bmp(&tex_floor7, path)) tex_floor7 = tex_floor;

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling.bmp");
    tex_load_bmp(&tex_ceil, path);

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling2.bmp");
    if(!tex_load_bmp(&tex_ceil2, path)) tex_ceil2 = tex_ceil;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling3.bmp");
    if(!tex_load_bmp(&tex_ceil3, path)) tex_ceil3 = tex_ceil;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling4.bmp");
    if(!tex_load_bmp(&tex_ceil4, path)) tex_ceil4 = tex_ceil;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling5.bmp");
    if(!tex_load_bmp(&tex_ceil5, path)) tex_ceil5 = tex_ceil;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling6.bmp");
    if(!tex_load_bmp(&tex_ceil6, path)) tex_ceil6 = tex_ceil;
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\ceiling7.bmp");
    if(!tex_load_bmp(&tex_ceil7, path)) tex_ceil7 = tex_ceil;

    // Optional: used only if your OBJ groups/materials contain "stair"/"stairs"
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\stair.bmp");
    if(!tex_load_bmp(&tex_stair, path)){
        tex_stair = tex_floor; // fallback to floor if stair texture not present
    }

    // Door texture (used for door1/door2 tagged meshes)
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\door.bmp");
    if(!tex_load_bmp(&tex_door, path)) tex_door = tex_wall;

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\switch.bmp");
    if(!tex_load_bmp(&tex_switch, path)) tex_switch = tex_door.pixels ? tex_door : tex_wall;

    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gen_tex\\des1.bmp");
    if(!tex_load_bmp(&tex_destination, path)) tex_destination = tex_wall2.pixels ? tex_wall2 : tex_wall;

    {
        char font_bmp[1024];
        char font_fnt[1024];
        path_build(font_bmp, (int)sizeof(font_bmp), exe_dir, "DATA\\assets\\fonts\\font_util.bmp");
        path_build(font_fnt, (int)sizeof(font_fnt), exe_dir, "DATA\\assets\\fonts\\font_util.fnt");
        (void)font_load(&ui_font, font_bmp, font_fnt);
    }
    {
        char font_bmp[1024];
        char font_fnt[1024];
        path_build(font_bmp, (int)sizeof(font_bmp), exe_dir, "DATA\\assets\\fonts\\HUD.bmp");
        path_build(font_fnt, (int)sizeof(font_fnt), exe_dir, "DATA\\assets\\fonts\\HUD.fnt");
        if(!font_load(&hud_font, font_bmp, font_fnt)){
            path_build(font_bmp, (int)sizeof(font_bmp), exe_dir, "DATA\\assets\\fonts\\font_util.bmp");
            path_build(font_fnt, (int)sizeof(font_fnt), exe_dir, "DATA\\assets\\fonts\\font_util.fnt");
            (void)font_load(&hud_font, font_bmp, font_fnt);
        }
    }

    {
        char font_bmp[1024];
        char font_fnt[1024];
        path_build(font_bmp, (int)sizeof(font_bmp), exe_dir, "DATA\\assets\\fonts\\gameplay.bmp");
        path_build(font_fnt, (int)sizeof(font_fnt), exe_dir, "DATA\\assets\\fonts\\gameplay.fnt");
        if(!font_load(&gameplay_font, font_bmp, font_fnt)){
            path_build(font_bmp, (int)sizeof(font_bmp), exe_dir, "DATA\\assets\\fonts\\font_util.bmp");
            path_build(font_fnt, (int)sizeof(font_fnt), exe_dir, "DATA\\assets\\fonts\\font_util.fnt");
            (void)font_load(&gameplay_font, font_bmp, font_fnt);
        }
    }

    srand((unsigned int)GetTickCount());

    LoadingPhaseState load_state;
    loading_phase_begin(&load_state);
    loading_phase_wait(&plat, &fb, &ui_font, &load_state, 0.05f, "starting up...", 120u);

    World world={0};
    {
        char obj_path[1024];
        const char* startup_map_rel = startup_multiplayer ? "DATA/maps/multiplay/pvp.obj" : "DATA/maps/ep1/map1.obj";
        path_build(obj_path, (int)sizeof(obj_path), exe_dir, startup_map_rel);

        if(!world_load_obj_map(&world, obj_path,
                &tex_wall, &tex_wall2, &tex_wall3, &tex_wall4, &tex_wall5, &tex_wall6, &tex_wall7,
                &tex_floor, &tex_floor2, &tex_floor3, &tex_floor4, &tex_floor5, &tex_floor6, &tex_floor7,
                &tex_ceil, &tex_ceil2, &tex_ceil3, &tex_ceil4, &tex_ceil5, &tex_ceil6, &tex_ceil7,
                &tex_stair,
                &tex_door, &tex_door, &tex_destination, &tex_switch)){
            char msg[768];
            snprintf(msg, sizeof(msg),
                "Failed to load %s\n\nExpected the OBJ/MTL to exist next to the game data.",
                startup_map_rel);
            MessageBoxA(NULL, msg, "Map Load Error", MB_ICONERROR);
            world_init(&world, &tex_wall, &tex_floor, &tex_ceil);
        }
    }

    if(!pickup_state_init(&pickup_state, world.marker_count)){
        MessageBoxA(NULL, "Failed to allocate pickup state", "zz", MB_ICONERROR);
        world_free(&world);
        font_free(&ui_font);
        font_free(&hud_font);
        font_free(&gameplay_font);
        fb_free(&fb);
        platform_shutdown(&plat);
        timeEndPeriod(1);
        return 1;
    }

    Mesh gun_shotgun={0};
    Mesh gun_plasmagun={0};
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gun model\\shotgun\\shotgun.obj");
    mesh_load_obj(&gun_shotgun, path, exe_dir);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gun model\\plasmagun\\plasmagun_item.obj");
    if(!mesh_load_obj(&gun_plasmagun, path, exe_dir)){
        path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gun model\\shotgun\\shotgun.obj");
        mesh_load_obj(&gun_plasmagun, path, exe_dir);
    }
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\models\\shells.obj");
    mesh_load_obj(&pickup_shells_mesh, path, exe_dir);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\models\\armor_small.obj");
    mesh_load_obj(&pickup_armor_mesh, path, exe_dir);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\models\\medkit.obj");
    mesh_load_obj(&pickup_medkit_mesh, path, exe_dir);
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\gun model\\plasmagun\\plasmagun_item.obj");
    if(!mesh_load_obj(&pickup_plasmagun_mesh, path, exe_dir)){
        path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\models\\shells.obj");
        mesh_load_obj(&pickup_plasmagun_mesh, path, exe_dir);
    }
    path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\models\\plasmaball.obj");
    if(!mesh_load_obj(&pickup_plasmaball_mesh, path, exe_dir)){
        path_build(path, (int)sizeof(path), exe_dir, "DATA\\assets\\models\\shells.obj");
        mesh_load_obj(&pickup_plasmaball_mesh, path, exe_dir);
    }

    EnemyRenderAssets enemy_assets[ENEMY_TYPE_COUNT];
    memset(enemy_assets, 0, sizeof(enemy_assets));

    FpsController ctrl;

    Vec3 spawn = world.has_spawn ? world.spawn_pos : v3(0.0f, 0.0f, 0.0f);

    fps_init(&ctrl, v3(spawn.x, spawn.y + CAMERA_EYE_HEIGHT, spawn.z));
    if(startup_multiplayer){ ctrl.pos = v3(startup_spawn[0], startup_spawn[1] + CAMERA_EYE_HEIGHT, startup_spawn[2]); }
    ctrl.yaw = 0.0f;
    ctrl.pitch = 0.0f;

    // -----------------------------------------------------------------
    // PLAYER UNSTUCK (HOLLOW-SHELL MAP SUPPORT)
    // -----------------------------------------------------------------
    // With 0-thickness shell maps, a spawn marker can land exactly on a sheet.
    // Double-sided triangle collision may then push the capsule "down" into the
    // sheet, leaving the player embedded and unable to move.
    //
    // Bias the initial resolution upward until we are free.
    {
        for(int it=0; it<64; ++it){
            Vec3 before = ctrl.pos;
            bool col = player_world_collide_dims(&world, &ctrl.pos, PLAYER_RADIUS, g_player_eye_height, g_player_height, g_player_step_height);
            if(!col) break;
            if(ctrl.pos.y < before.y - 1e-5f){
                ctrl.pos = before;
                ctrl.pos.y += 0.10f;
            }
        }
        for(int it=0; it<8; ++it){
            if(!player_world_collide_dims(&world, &ctrl.pos, PLAYER_RADIUS, g_player_eye_height, g_player_height, g_player_step_height)) break;
        }
    }

    EnemySystem enemies;
    enemy_sys_init(&enemies);
    loading_phase_draw(&plat, &fb, &ui_font, &load_state, 0.68f, "loading enemy system...");

    if(!enemy_assets_init(&enemy_assets[ENEMY_TYPE_SOLDIER], ENEMY_TYPE_SOLDIER, exe_dir)){
        MessageBoxA(NULL, "Failed to load enemy soldier model/texture. Falling back to box.", "Enemy Error", MB_ICONWARNING);
    }
    if(!enemy_assets_init(&enemy_assets[ENEMY_TYPE_DOG], ENEMY_TYPE_DOG, exe_dir)){
        MessageBoxA(NULL, "Failed to load dog enemy model/texture. Falling back to box.", "Enemy Error", MB_ICONWARNING);
    }
    loading_phase_draw(&plat, &fb, &ui_font, &load_state, 0.78f, "loading enemy meshes and textures...");

if(!enemy_sys_load_gore_assets(&enemies, exe_dir)){
    // Gore assets are optional; game still runs without them.
    // (Requires: DATA/assets/general mesh/gores/guts.obj + guts.mtl + guts.bmp, and DATA/assets/gen_tex/blood.bmp)
}
enemy_sys_load_audio_assets(&enemies, exe_dir);

    if(!mp.in_multiplayer) enemy_sys_spawn_from_world(&enemies, &world, PLAYER_HEIGHT);
    console_log_add(&console_log, "console ready");
    console_log_add(&console_log, "commands: godmod, noclip, classic keybinds, allweapons, map e1m1/e1m2/pvp");
    console_log_add(&console_log, "noclip flight: . up, , down");
    console_log_add(&console_log, "enemy spawns: %d", enemies.count);
    loading_phase_draw(&plat, &fb, &ui_font, &load_state, 0.86f, "placing enemy spawns...");

    VMAnim vm;
    vm_anim_init(&vm);

    platform_audio_init(44100);

    // Combat music. Expected at: DATA/general sound/musics/music001.ogg .. music004.ogg
    enum { COMBAT_MUSIC_COUNT = 4 };
    AudioClip combat_music[COMBAT_MUSIC_COUNT] = {0};
    char combat_music_path[COMBAT_MUSIC_COUNT][1024];
    char wav_fire[1024], wav_pump[1024], wav_jump[1024], wav_noise[1024], wav_player_damage[1024], wav_secret[1024], wav_secret_alt[1024], wav_plasma_fire[1024];
    AudioClip sfx_fire = {0}, sfx_pump = {0}, sfx_jump = {0}, sfx_player_damage = {0}, sfx_secret = {0}, loop_noise = {0}, sfx_plasma_fire = {0};

    path_build(wav_fire, (int)sizeof(wav_fire), exe_dir, "DATA\\assets\\gun model\\shotgun\\shotgun_fire.wav");
    path_build(wav_pump, (int)sizeof(wav_pump), exe_dir, "DATA\\assets\\gun model\\shotgun\\shotgun_pump.wav");
    path_build(wav_jump, (int)sizeof(wav_jump), exe_dir, "DATA\\general sound\\protagonist\\jump.wav");
    path_build(wav_noise, (int)sizeof(wav_noise), exe_dir, "DATA\\general sound\\noises\\noise.wav");
    path_build(wav_player_damage, (int)sizeof(wav_player_damage), exe_dir, "DATA\\general sound\\protagonist\\damage.wav");
    path_build(wav_secret, (int)sizeof(wav_secret), exe_dir, "DATA\\general sounds\\noises\\secret.wav");
    path_build(wav_secret_alt, (int)sizeof(wav_secret_alt), exe_dir, "DATA\\general sound\\noises\\secret.wav");
    for(int mi=0; mi<COMBAT_MUSIC_COUNT; ++mi){
        char rel[128];
        // NOTE: keep zero-padding (001..004)
        snprintf(rel, sizeof(rel), "DATA\\general sound\\musics\\music%03d.ogg", mi+1);
        path_build(combat_music_path[mi], (int)sizeof(combat_music_path[mi]), exe_dir, rel);
        platform_audio_load_ogg(&combat_music[mi], combat_music_path[mi]);
    }

    platform_audio_load_wav(&sfx_fire, wav_fire);
    platform_audio_load_wav(&sfx_pump, wav_pump);
    platform_audio_load_wav(&sfx_jump, wav_jump);
    platform_audio_load_wav(&sfx_player_damage, wav_player_damage);
    if(!platform_audio_load_wav(&sfx_plasma_fire, wav_plasma_fire)) platform_audio_load_wav(&sfx_plasma_fire, wav_fire);
    if(!platform_audio_load_wav(&sfx_secret, wav_secret)) platform_audio_load_wav(&sfx_secret, wav_secret_alt);
    platform_audio_load_wav(&loop_noise, wav_noise);
    loading_phase_draw(&plat, &fb, &ui_font, &load_state, 0.93f, "loading sounds and bullets...");

    platform_audio_set_loop(loop_noise.samples ? &loop_noise : NULL, 0.25f);
    renderer_set_render_distance(renderer_get_render_distance());
    loading_phase_wait(&plat, &fb, &ui_font, &load_state, 0.96f, "optimizing render distance...", 180u);

    // Prime hot collision/render paths during the loading screen so the first live frame
    // does not hitch when the player spawns in.
    {
        Vec3 warm_probe = ctrl.pos;
        for(int i=0; i<8; ++i){
            player_world_resolve_vertical_only(&world, &warm_probe, PLAYER_RADIUS);
            Vec3 test = warm_probe;
            test.x += (i & 1) ? 0.08f : -0.08f;
            move_player_no_slide(&world, &test, PLAYER_RADIUS, v3(0.06f, 0.0f, 0.06f));
            test = warm_probe;
            test.z += (i & 1) ? -0.08f : 0.08f;
            move_player_no_slide(&world, &test, PLAYER_RADIUS, v3(-0.06f, 0.0f, 0.05f));
        }
        warm_up_spawn_frame(&plat, &fb, &ui_font, &load_state,
                            &world, &enemies, enemy_assets,
                            &gun_shotgun,
                            v3(ctrl.pos.x, ctrl.pos.y, ctrl.pos.z),
                            ctrl.yaw, ctrl.pitch);
    }

    loading_phase_wait(&plat, &fb, &ui_font, &load_state, 1.0f, "finalizing spawn...", 120u);

    const float vm_scale = 1.18f;
    const Vec3 vm_base_t = { 0.00f, -0.66f, 2.85f }; /* raised to sit above HUD */
    const float CROUCH_EYE_HEIGHT = 1.10f;
    const float CROUCH_PLAYER_HEIGHT = 1.25f;
    const float CROUCH_STEP_HEIGHT = 0.24f;
    const Vec3 vm_base_r = { -1.5f, 0.0f, 0.0f };

    const int view_h = FB_H;

    float vel_y = 0.0f;
    bool on_ground = true;

    // Floor support smoothing (prevents 1-frame floor query dropouts from causing
    // visible snaps or "floating" when traversing triangle edges / ramps).
    // (legacy) raycast floor smoothing variables removed: floor is capsule-based now.

    float hurt_timer = 0.0f;
    bool space_prev = false;
    bool e_prev = false;
    bool c_prev = false;
    bool plus_prev = false;
    bool minus_prev = false;

    float cam_roll = 0.0f;

    float cam_y = ctrl.pos.y;
    bool crouched = false;

    // Camera recoil (applied on top of player look angles).
    float recoil_pitch = 0.0f;
    float recoil_yaw   = 0.0f;

    float bob_phase = 0.0f;
    float bob_blend = 0.0f;

    /*
       Idle/fire drift guard:
       keep a horizontal anchor while the player is standing still on the ground.
       This removes tiny XZ nudges coming from repeated collision re-resolution,
       uneven OBJ triangle normals, and nearby dynamic entities.
    */
    bool idle_anchor_valid = false;
    Vec3 idle_anchor_pos = ctrl.pos;
    float preview_update_accum = 0.0f;
    Vec3 preview_last_cam_pos = v3(1e9f,1e9f,1e9f);
    Vec3 preview_last_aim = v3(0,0,0);

    WeaponType weapon = WEAPON_SHOTGUN;
    float plasmagun_cooldown = 0.0f;
    float plasmagun_flash_t = 0.0f;

    bool combat_active = false;
    float combat_grace = 0.0f;
    int combat_track = -1;
    bool game_completed = false;
    int current_ep1_map = startup_multiplayer ? 0 : 1;
    while(plat.running){
        DWORD frame_start_ms = timeGetTime();
        float dt = platform_pump(&plat);
        if(dt > 0.05f) dt = 0.05f;

        if(player_dead){
            death_anim += dt * 1.65f;
            if(death_anim > 1.0f) death_anim = 1.0f;
        }else{
            death_anim = 0.0f;
        }
        if(gameplay_msg_timer > 0.0f){
            gameplay_msg_timer -= dt;
            if(gameplay_msg_timer < 0.0f) gameplay_msg_timer = 0.0f;
        }
        if(plasmagun_cooldown > 0.0f){
            plasmagun_cooldown -= dt;
            if(plasmagun_cooldown < 0.0f) plasmagun_cooldown = 0.0f;
        }
        if(plasmagun_flash_t > 0.0f){
            plasmagun_flash_t -= dt;
            if(plasmagun_flash_t < 0.0f) plasmagun_flash_t = 0.0f;
        }

        // Recoil return toward 0.
        {
            float k = 1.0f - expf(-RECOIL_RETURN_SMOOTH * dt);
            recoil_pitch += (0.0f - recoil_pitch) * k;
            recoil_yaw   += (0.0f - recoil_yaw)   * k;
        }

        // Update sliding doors before movement/collision so they can block/push.
        world_doors_update(&world, dt);

        // (elevator system removed)

        if(platform_key(&plat, VK_ESCAPE)) break;

        if(game_completed){
            fb_set_clip(&fb, 0, 0, FB_W-1, FB_H-1);
            fb_clear(&fb, 0x00000000u);
            fb_clear_z(&fb, -1e30f);
            if(ui_font.atlas.pixels){
                const char* l1 = "Congrats!";
                const char* l2 = "you completed early access version of Abcuted!";
                const char* l3 = "thank you!";
                const char* l4 = "(esc to exit)";
                font_draw_text(&fb, &ui_font, (FB_W - font_measure_text(&ui_font, l1, 3))/2, 120, 3, l1);
                font_draw_text(&fb, &ui_font, (FB_W - font_measure_text(&ui_font, l2, 2))/2, 190, 2, l2);
                font_draw_text(&fb, &ui_font, (FB_W - font_measure_text(&ui_font, l3, 2))/2, 225, 2, l3);
                font_draw_text(&fb, &ui_font, (FB_W - font_measure_text(&ui_font, l4, 1))/2, 300, 1, l4);
            }
            platform_present(&plat, &fb);
            Sleep(16);
            continue;
        }

        // Runtime render-distance tuning:
        //   '+' increases, '-' decreases.
        // Works with both the main keyboard and numpad keys.
        {
            bool plus_now  = platform_key(&plat, VK_OEM_PLUS) || platform_key(&plat, VK_ADD);
            bool minus_now = platform_key(&plat, VK_OEM_MINUS) || platform_key(&plat, VK_SUBTRACT);

            if(plus_now && !plus_prev){
                renderer_adjust_render_distance(+10.0f);
            }
            if(minus_now && !minus_prev){
                renderer_adjust_render_distance(-10.0f);
            }

            plus_prev = plus_now;
            minus_prev = minus_now;
        }

        bool tilde_now = platform_key(&plat, VK_OEM_3);
        if(tilde_now && !tilde_prev){
            console_open = !console_open;
            console_log_add(&console_log, console_open ? "console opened" : "console closed");
        }
        tilde_prev = tilde_now;

        if(console_open){
            for(int ti=0; ti<plat.text_input_len; ++ti){
                unsigned char ch = (unsigned char)plat.text_input[ti];
                if(ch >= 32 && ch < 127){
                    size_t len = strlen(console_input);
                    if(len + 1 < sizeof(console_input)){
                        console_input[len] = (char)tolower(ch);
                        console_input[len+1] = 0;
                    }
                }
            }
            if(plat.key_backspace_pressed){
                size_t len = strlen(console_input);
                if(len > 0) console_input[len-1] = 0;
            }
            if(plat.key_enter_pressed && console_input[0]){
                console_log_add(&console_log, "> %s", console_input);
                if(strcmp(console_input, "godmod") == 0){
                    godmode = !godmode;
                    console_log_add(&console_log, "godmod %s", godmode ? "on" : "off");
                }else if(strcmp(console_input, "noclip") == 0){
                    noclip = !noclip;
                    console_log_add(&console_log, "noclip %s", noclip ? "on" : "off");
                }else if(strcmp(console_input, "allweapons") == 0){
                    player_has_plasmagun = true;
                    player_shells = 50;
                    player_plasma = 150;
                    weapon = WEAPON_PLASMAGUN;
                    console_log_add(&console_log, "all weapons granted");
                }else if(strcmp(console_input, "infiniteammo") == 0){
                    infinite_ammo = !infinite_ammo;
                    console_log_add(&console_log, "infinite ammo %s", infinite_ammo ? "on" : "off");
                }else if(strcmp(console_input, "silverbullet") == 0){
                    silverbullet = !silverbullet;
                    console_log_add(&console_log, "silver bullet %s", silverbullet ? "on" : "off");
                }else if(strcmp(console_input, "homing bullet") == 0){
                    homing_bullet = !homing_bullet;
                    console_log_add(&console_log, "homing bullet %s", homing_bullet ? "on" : "off");
                }else if(strcmp(console_input, "killall") == 0){
                    int killed_now = enemy_sys_kill_all(&enemies);
                    console_log_add(&console_log, "killall: %d enemies", killed_now);
                }else if(strcmp(console_input, "all switches enabled") == 0){
                    int changed = world_enable_all_switches(&world);
                    console_log_add(&console_log, "all switches enabled (%d)", changed);
                }else if(strcmp(console_input, "spawn shotgun_alien") == 0 || strcmp(console_input, "spawn biter_alien") == 0){
                    EnemyType st = (strcmp(console_input, "spawn biter_alien") == 0) ? ENEMY_TYPE_DOG : ENEMY_TYPE_SOLDIER;
                    float spawn_dist = (st == ENEMY_TYPE_DOG) ? 1.35f : 1.85f;
                    Vec3 cheat_eye = v3(ctrl.pos.x, cam_y, ctrl.pos.z);
                    Vec3 cheat_fwd = v3_norm(cam_forward(ctrl.yaw, ctrl.pitch));
                    Vec3 spawn_pos = v3_add(cheat_eye, v3_mul(cheat_fwd, spawn_dist));
                    spawn_pos.y -= g_player_eye_height * 0.82f;
                    if(enemy_sys_spawn_cheat(&enemies, &world, spawn_pos, cheat_fwd, st, g_player_eye_height)){
                        console_log_add(&console_log, "%s spawned", (st == ENEMY_TYPE_DOG) ? "biter alien" : "shotgun alien");
                    }else{
                        console_log_add(&console_log, "spawn failed");
                    }
                }else if(strcmp(console_input, "summon shells") == 0 || strcmp(console_input, "summon plasmaballs") == 0 || strcmp(console_input, "summon plasmagun") == 0){
                    const char* marker = "shells";
                    const char* label = "shells";
                    Vec3 cheat_eye = v3(ctrl.pos.x, cam_y, ctrl.pos.z);
                    Vec3 cheat_fwd = v3_norm(cam_forward(ctrl.yaw, ctrl.pitch));
                    if(strcmp(console_input, "summon plasmaballs") == 0){ marker = "plasmaball"; label = "plasma balls"; }
                    else if(strcmp(console_input, "summon plasmagun") == 0){ marker = "plasmagun_item"; label = "plasmagun"; }
                    Vec3 pos = v3_add(cheat_eye, v3_mul(cheat_fwd, 1.2f));
                    pos.y -= g_player_eye_height * 0.78f;
                    if(summon_pickup_marker(&world, &pickup_state, marker, pos, cheat_fwd)) console_log_add(&console_log, "%s summoned", label);
                    else console_log_add(&console_log, "summon failed");
                }else if(strncmp(console_input, "multiplay join ", 15) == 0){
                    const char* pw = console_input + 15;
                    if(strlen(pw) == 5 && mp_lib_ok){
                        if(client_net_connect(&mp, server_addr, pw, player_name, startup_spawn)){
                            startup_multiplayer = true;
                            if(mp_visuals.idle_count == 0) client_player_visuals_load(&mp_visuals, exe_dir);
                            if(!load_runtime_map(&world, &pickup_state, &enemies, &ctrl, &vel_y, &on_ground,
                                                 &bob_phase, &bob_blend, &hurt_timer, &player_dead, &death_anim,
                                                 &idle_anchor_valid, &preview_update_accum, &preview_last_cam_pos, &preview_last_aim,
                                                 &current_ep1_map, &game_completed, &gameplay_msg_timer, gameplay_msg, sizeof(gameplay_msg),
                                                 exe_dir, "DATA\\maps\\multiplay\\pvp.obj", "pvp", 0, true,
                                                 &tex_wall, &tex_wall2, &tex_wall3, &tex_wall4, &tex_wall5, &tex_wall6, &tex_wall7,
                                                 &tex_floor, &tex_floor2, &tex_floor3, &tex_floor4, &tex_floor5, &tex_floor6, &tex_floor7,
                                                 &tex_ceil, &tex_ceil2, &tex_ceil3, &tex_ceil4, &tex_ceil5, &tex_ceil6, &tex_ceil7,
                                                 &tex_stair, &tex_door, &tex_destination, &tex_switch)){
                                console_log_add(&console_log, "failed to load DATA\\maps\\multiplay\\pvp.obj");
                            }
                            ctrl.pos = v3(startup_spawn[0], startup_spawn[1] + CAMERA_EYE_HEIGHT, startup_spawn[2]);
                            console_log_add(&console_log, "multiplayer connected (%s)", pw);
                        }else{
                            console_log_add(&console_log, "multiplayer connect failed");
                        }
                    }else{
                        console_log_add(&console_log, "usage: multiplay join 12345");
                    }
                }else if(strcmp(console_input, "map e1m1") == 0 || strcmp(console_input, "map e1m2") == 0 || strcmp(console_input, "map pvp") == 0){
                    const char* rel_path = "DATA\\maps\\ep1\\map1.obj";
                    const char* label = "e1m1";
                    int next_map_index = 1;
                    bool target_pvp = false;
                    if(strcmp(console_input, "map e1m2") == 0){
                        rel_path = "DATA\\maps\\ep1\\map2.obj";
                        label = "e1m2";
                        next_map_index = 2;
                    }else if(strcmp(console_input, "map pvp") == 0){
                        rel_path = "DATA\\maps\\multiplay\\pvp.obj";
                        label = "pvp";
                        next_map_index = 0;
                        target_pvp = true;
                    }
                    if(load_runtime_map(&world, &pickup_state, &enemies, &ctrl, &vel_y, &on_ground,
                                        &bob_phase, &bob_blend, &hurt_timer, &player_dead, &death_anim,
                                        &idle_anchor_valid, &preview_update_accum, &preview_last_cam_pos, &preview_last_aim,
                                        &current_ep1_map, &game_completed, &gameplay_msg_timer, gameplay_msg, sizeof(gameplay_msg),
                                        exe_dir, rel_path, label, next_map_index, mp.in_multiplayer,
                                        &tex_wall, &tex_wall2, &tex_wall3, &tex_wall4, &tex_wall5, &tex_wall6, &tex_wall7,
                                        &tex_floor, &tex_floor2, &tex_floor3, &tex_floor4, &tex_floor5, &tex_floor6, &tex_floor7,
                                        &tex_ceil, &tex_ceil2, &tex_ceil3, &tex_ceil4, &tex_ceil5, &tex_ceil6, &tex_ceil7,
                                        &tex_stair, &tex_door, &tex_destination, &tex_switch)){
                        console_log_add(&console_log, "loaded %s", rel_path);
                        if(target_pvp) console_log_add(&console_log, "pvp map loaded in %s mode", mp.in_multiplayer ? "multiplayer" : "singleplayer");
                    }else{
                        console_log_add(&console_log, "failed to load %s", rel_path);
                    }
                }else if(strcmp(console_input, "help") == 0){
                    console_log_add(&console_log, "commands: godmod, noclip, allweapons, infiniteammo, silverbullet");
                    console_log_add(&console_log, "spawn shotgun_alien, spawn biter_alien, killall");
                    console_log_add(&console_log, "summon shells, summon plasmaballs, summon plasmagun");
                    console_log_add(&console_log, "map e1m1, map e1m2, map pvp, multiplay join 12345");
                    console_log_add(&console_log, "all switches enabled, homing bullet, classic keybinds, clear");
                }else if(strcmp(console_input, "classic keybinds") == 0){
                    classic_keybinds = !classic_keybinds;
                    console_log_add(&console_log, "classic keybinds %s", classic_keybinds ? "on" : "off");
                }else if(strcmp(console_input, "clear") == 0){
                    memset(&console_log, 0, sizeof(console_log));
                    console_log_add(&console_log, "console cleared");
                }else{
                    console_log_add(&console_log, "unknown command: %s", console_input);
                }
                console_input[0] = 0;
            }
        }

        float mdx=0, mdy=0;
        platform_get_mouse_delta(&plat, &mdx, &mdy);
        if(!console_open) fps_apply_mouse(&ctrl, mdx, mdy, PLAYER_SENSITIVITY);

        bool w = platform_key(&plat, 'W');
        bool a = platform_key(&plat, 'A');
        bool s = platform_key(&plat, 'S');
        bool d = platform_key(&plat, 'D');
        if(classic_keybinds){
            const bool alt_down = platform_key(&plat, VK_MENU);
            if(platform_key(&plat, VK_UP))    w = true;
            if(platform_key(&plat, VK_DOWN))  s = true;
            if(alt_down){
                if(platform_key(&plat, VK_LEFT))  a = true;
                if(platform_key(&plat, VK_RIGHT)) d = true;
            }else{
                const float classic_turn_speed = 160.0f;
                if(platform_key(&plat, VK_LEFT))  ctrl.yaw -= classic_turn_speed * dt;
                if(platform_key(&plat, VK_RIGHT)) ctrl.yaw += classic_turn_speed * dt;
            }
        }
        if(console_open || player_dead){ w = a = s = d = false; }

        const bool wants_move_input = (w || a || s || d);
        const Vec3 xz_frame_start = v3(ctrl.pos.x, 0.0f, ctrl.pos.z);

        bool space = platform_key(&plat, VK_SPACE);
        bool jump_pressed = (space && !space_prev) && !player_dead;
        space_prev = space;

        bool e_key = platform_key(&plat, 'E');
        bool e_pressed = (e_key && !e_prev) && !player_dead;
        e_prev = e_key;

        bool ctrl_fire_key = classic_keybinds && platform_key(&plat, VK_CONTROL);
        bool fire_down = (!console_open && !player_dead) && (plat.mouse_left_down || ctrl_fire_key);
        bool fire_pressed = (!console_open && !player_dead) && (plat.mouse_left_pressed || (ctrl_fire_key && !ctrl_fire_prev));
        ctrl_fire_prev = ctrl_fire_key;

        bool crouch_key = platform_key(&plat, 'C');
        if(console_open || player_dead || noclip) crouch_key = false;
        bool crouch_pressed = (crouch_key && !c_prev);
        c_prev = crouch_key;
        if(crouch_pressed){
            if(!crouched){
                ctrl.pos.y -= (CAMERA_EYE_HEIGHT - CROUCH_EYE_HEIGHT);
                crouched = true;
            }else{
                Vec3 stand_pos = ctrl.pos;
                stand_pos.y += (CAMERA_EYE_HEIGHT - CROUCH_EYE_HEIGHT);
                if(player_can_use_dims(&world, stand_pos, PLAYER_RADIUS, CAMERA_EYE_HEIGHT, PLAYER_HEIGHT, PLAYER_STEP_HEIGHT)){
                    ctrl.pos = stand_pos;
                    crouched = false;
                }
            }
        }
        g_player_eye_height = crouched ? CROUCH_EYE_HEIGHT : CAMERA_EYE_HEIGHT;
        g_player_height = crouched ? CROUCH_PLAYER_HEIGHT : PLAYER_HEIGHT;
        g_player_step_height = crouched ? CROUCH_STEP_HEIGHT : PLAYER_STEP_HEIGHT;

        float speed = PLAYER_SPEED;
        if(crouched) speed *= 0.58f;
        if(platform_key(&plat, VK_SHIFT)) speed *= 1.6f;

        Vec3 move_dir = fps_move_dir_yaw_only(&ctrl, w,a,s,d);
        Vec3 disp = v3_mul(move_dir, speed * dt);

        if(noclip){
            Vec3 fly = v3(0,0,0);
            const float yaw_rad = ctrl.yaw * (3.14159265358979323846f / 180.0f);
            Vec3 flat_fwd = v3(sinf(yaw_rad), 0.0f, cosf(yaw_rad));
            Vec3 flat_right = v3(cosf(yaw_rad), 0.0f, -sinf(yaw_rad));
            if(w) fly = v3_add(fly, flat_fwd);
            if(s) fly = v3_sub(fly, flat_fwd);
            if(d) fly = v3_add(fly, flat_right);
            if(a) fly = v3_sub(fly, flat_right);
            if(!console_open && platform_key(&plat, VK_OEM_PERIOD)) fly.y += 1.0f;
            if(!console_open && platform_key(&plat, VK_OEM_COMMA)) fly.y -= 1.0f;
            if(v3_len(fly) > 1e-6f) fly = v3_norm(fly);
            ctrl.pos = v3_add(ctrl.pos, v3_mul(fly, speed * dt));
            vel_y = 0.0f;
            on_ground = false;
        }else{
            // Axis-separated movement prevents wall-contact from turning into sideways sliding.
            // Each axis is attempted independently; if that axis collides, we cancel that axis
            // instead of preserving a tangential glide along the wall.
            move_player_no_slide(&world, &ctrl.pos, PLAYER_RADIUS, disp);
        }

        // Player vs enemy clipping (XZ circle separation) so neither can pass through the other.
        // We do this after world collision so enemies and doors/walls win, then we separate locally.
        const float PLAYER_ENEMY_CLIP = 1.0f; // enable
        if(!noclip && PLAYER_ENEMY_CLIP && enemies.count > 0){
            const bool player_xz_locked = (on_ground && !wants_move_input);
            for(size_t ei=0; ei<(size_t)enemies.count; ++ei){
                Enemy* e = &enemies.items[ei];
                if(!e->active) continue;
                if(e->state == ENEMY_CORPSE) continue; // corpse doesn't block movement
                float dx = ctrl.pos.x - e->pos.x;
                float dz = ctrl.pos.z - e->pos.z;
                float rr = (PLAYER_RADIUS + e->radius);
                if(fabsf(dx) > rr + 0.10f || fabsf(dz) > rr + 0.10f) continue;
                float d2 = dx*dx + dz*dz;
                if(d2 < rr*rr && d2 > 1e-10f){
                    float d = sqrtf(d2);
                    float push = (rr - d);
                    float nx = dx / d;
                    float nz = dz / d;
                    if(player_xz_locked){
                        e->pos.x   -= nx * push;
                        e->pos.z   -= nz * push;
                    }else{
                        ctrl.pos.x += nx * (push * 0.5f);
                        ctrl.pos.z += nz * (push * 0.5f);
                        e->pos.x   -= nx * (push * 0.5f);
                        e->pos.z   -= nz * (push * 0.5f);
                    }
                    // Re-apply world collision to the enemy so it doesn't end up inside walls/doors.
                    world_collide_entity(&world, &e->pos, e->radius, e->height, 0.25f * e->height);
                }else if(d2 <= 1e-10f){
                    // Perfect overlap: when standing still, move the enemy away instead of nudging the player.
                    if(player_xz_locked) e->pos.x += rr;
                    else ctrl.pos.x += rr;
                }
            }
        }

        if(world.bounds_valid){
            float pad = PLAYER_RADIUS + 0.05f;
            ctrl.pos.x = clampf(ctrl.pos.x, world.bounds_min.x + pad, world.bounds_max.x - pad);
            ctrl.pos.z = clampf(ctrl.pos.z, world.bounds_min.z + pad, world.bounds_max.z - pad);
        }

        float incoming_damage = 0.0f;
        if(!mp.in_multiplayer) enemy_sys_update(&enemies, &world, &ctrl, dt, &incoming_damage);
        if(incoming_damage > 0.0f){
            if(!godmode && !player_dead){
                int total_damage = (int)(incoming_damage + 0.5f);
                int armor_absorb = total_damage;
                if(armor_absorb > player_armor) armor_absorb = player_armor;
                player_armor -= armor_absorb;
                total_damage -= armor_absorb;
                player_health -= total_damage;
                if(player_health < 0) player_health = 0;
                hurt_timer = 0.25f;
                if(sfx_player_damage.samples && sfx_player_damage.frame_count) platform_audio_play_sfx(&sfx_player_damage, 1.0f);
                else platform_play_wav(wav_player_damage);
                if(player_health <= 0){
                    player_dead = true;
                    death_anim = 0.0f;
                    console_log_add(&console_log, "player died");
                }else{
                    if(armor_absorb > 0) console_log_add(&console_log, "player damaged (-%d hp, -%d armor)", total_damage, armor_absorb);
                    else console_log_add(&console_log, "player damaged (-%d, hp %d)", total_damage, player_health);
                }
            }else if(godmode){
                console_log_add(&console_log, "player hit ignored (godmod)");
            }
        }

        for(size_t mi = 0; mi < world.marker_count; ++mi){
            const WorldMarker* m = &world.markers[mi];
            if(pickup_state.collected && pickup_state.collected[mi]) continue;
            int is_shells = marker_name_is_shells(m->name);
            int is_armor = marker_name_is_armor(m->name);
            int is_medkit = marker_name_is_medkit(m->name);
            int is_plasmagun_item = marker_name_is_plasmagun_item(m->name);
            int is_plasmaball = marker_name_is_plasmaball(m->name);
            if(!is_shells && !is_armor && !is_medkit && !is_plasmagun_item && !is_plasmaball) continue;

            float dx = ctrl.pos.x - m->pos.x;
            float dy = (ctrl.pos.y - g_player_eye_height * 0.35f) - m->pos.y;
            float dz = ctrl.pos.z - m->pos.z;
            if(dx*dx + dy*dy + dz*dz > (1.10f * 1.10f)) continue;

            if(is_shells){
                if(player_shells >= 50) continue;
                player_shells += 3;
                if(player_shells > 50) player_shells = 50;
                pickup_state.collected[mi] = 1;
                console_log_add(&console_log, "picked shells (+3, %d/50)", player_shells);
            }else if(is_plasmagun_item){
                if(player_has_plasmagun) continue;
                player_has_plasmagun = true;
                player_plasma += 50;
                if(player_plasma > 150) player_plasma = 150;
                pickup_state.collected[mi] = 1;
                gameplay_msg_timer = 2.0f;
                snprintf(gameplay_msg, sizeof(gameplay_msg), "you got the plasmagun! press 2");
                console_log_add(&console_log, "picked plasmagun (+50 plasma, %d/150)", player_plasma);
            }else if(is_plasmaball){
                if(player_plasma >= 150) continue;
                player_plasma += 15;
                if(player_plasma > 150) player_plasma = 150;
                pickup_state.collected[mi] = 1;
                console_log_add(&console_log, "picked plasma ball (+15, %d/150)", player_plasma);
            }else if(is_armor){
                if(player_armor >= 100) continue;
                player_armor += 10;
                if(player_armor > 100) player_armor = 100;
                pickup_state.collected[mi] = 1;
                console_log_add(&console_log, "picked armor (+10, %d)", player_armor);
            }else if(is_medkit){
                if(player_health >= 100) continue;
                player_health += 25;
                if(player_health > 100) player_health = 100;
                pickup_state.collected[mi] = 1;
                console_log_add(&console_log, "picked medkit (+25, %d)", player_health);
            }
        }

        for(size_t mi = 0; mi < world.marker_count; ++mi){
            const WorldMarker* m = &world.markers[mi];
            if(pickup_state.collected && pickup_state.collected[mi]) continue;
            if(!marker_name_is_secret(m->name)) continue;

            float dx = ctrl.pos.x - m->pos.x;
            float dy = (ctrl.pos.y - g_player_eye_height * 0.35f) - m->pos.y;
            float dz = ctrl.pos.z - m->pos.z;
            if(dx*dx + dy*dy + dz*dz > (1.35f * 1.35f)) continue;

            pickup_state.collected[mi] = 1;
            gameplay_msg_timer = 2.4f;
            snprintf(gameplay_msg, sizeof(gameplay_msg), "you found the secret!");
            console_log_add(&console_log, "you found the secret!");
            if(sfx_secret.samples && sfx_secret.frame_count) platform_audio_play_sfx(&sfx_secret, 1.0f);
            else platform_play_wav(wav_secret_alt);
        }

        // Combat music: if any enemy is engaged (or recently engaged), play a random track.
        {
            bool any_combat = enemy_sys_is_combat_active(&enemies);
            if(any_combat){
                combat_grace = COMBAT_GRACE_TIME;
            }else if(combat_grace > 0.0f){
                combat_grace -= dt;
                if(combat_grace < 0.0f) combat_grace = 0.0f;
            }

            bool now_active = (combat_grace > 0.0f);
            if(now_active && !combat_active){
                // Entering combat.
                int pick = (int)(rng_f01() * (float)COMBAT_MUSIC_COUNT);
                if(pick < 0) pick = 0;
                if(pick >= COMBAT_MUSIC_COUNT) pick = COMBAT_MUSIC_COUNT - 1;
                // Avoid immediate repeats if possible.
                if(pick == combat_track){
                    int bump = 1 + (int)(rng_f01() * (float)(COMBAT_MUSIC_COUNT - 1));
                    pick = (pick + bump) % COMBAT_MUSIC_COUNT;
                }
                combat_track = pick;
                if(combat_music[pick].samples){
                    platform_audio_set_loop(&combat_music[pick], COMBAT_MUSIC_GAIN);
                }else{
                    // If missing/unloadable, keep ambient loop.
                    platform_audio_set_loop(loop_noise.samples ? &loop_noise : NULL, 0.25f);
                }
            }else if(!now_active && combat_active){
                // Leaving combat.
                platform_audio_set_loop(loop_noise.samples ? &loop_noise : NULL, 0.25f);
            }
            combat_active = now_active;
        }

        // Re-resolve player vs enemy clipping AFTER enemy AI moves (so enemies can't step into the player).
        if(!noclip && PLAYER_ENEMY_CLIP && enemies.count > 0){
            const bool player_xz_locked = (on_ground && !wants_move_input);
            for(size_t ei=0; ei<(size_t)enemies.count; ++ei){
                Enemy* e = &enemies.items[ei];
                if(!e->active) continue;
                if(e->state == ENEMY_CORPSE) continue;
                float dx = ctrl.pos.x - e->pos.x;
                float dz = ctrl.pos.z - e->pos.z;
                float rr = (PLAYER_RADIUS + e->radius);
                if(fabsf(dx) > rr + 0.10f || fabsf(dz) > rr + 0.10f) continue;
                float d2 = dx*dx + dz*dz;
                if(d2 < rr*rr && d2 > 1e-10f){
                    float d = sqrtf(d2);
                    float push = (rr - d);
                    float nx = dx / d;
                    float nz = dz / d;
                    if(player_xz_locked){
                        e->pos.x   -= nx * push;
                        e->pos.z   -= nz * push;
                    }else{
                        ctrl.pos.x += nx * (push * 0.5f);
                        ctrl.pos.z += nz * (push * 0.5f);
                        e->pos.x   -= nx * (push * 0.5f);
                        e->pos.z   -= nz * (push * 0.5f);
                    }
                    world_collide_entity(&world, &e->pos, e->radius, e->height, 0.25f * e->height);
                }else if(d2 <= 1e-10f){
                    if(player_xz_locked) e->pos.x += rr;
                    else ctrl.pos.x += rr;
                }
            }
            player_world_resolve_vertical_only(&world, &ctrl.pos, PLAYER_RADIUS);
        }
        if(hurt_timer > 0.0f){
            hurt_timer -= dt;
            if(hurt_timer < 0.0f) hurt_timer = 0.0f;
        }

        if(!noclip) player_world_resolve_vertical_only(&world, &ctrl.pos, PLAYER_RADIUS);
        if(player_reached_destination(&world, ctrl.pos)){
            if(current_ep1_map == 1){
                World next_world = (World){0};
                char next_obj_path[1024];
                path_build(next_obj_path, (int)sizeof(next_obj_path), exe_dir, "DATA\\maps\\ep1\\map2.obj");
                if(world_load_obj_map(&next_world, next_obj_path,
                        &tex_wall, &tex_wall2, &tex_wall3, &tex_wall4, &tex_wall5, &tex_wall6, &tex_wall7,
                        &tex_floor, &tex_floor2, &tex_floor3, &tex_floor4, &tex_floor5, &tex_floor6, &tex_floor7,
                        &tex_ceil, &tex_ceil2, &tex_ceil3, &tex_ceil4, &tex_ceil5, &tex_ceil6, &tex_ceil7,
                        &tex_stair,
                        &tex_door, &tex_door, &tex_destination, &tex_switch)){
                    pickup_state_free(&pickup_state);
                    if(!pickup_state_init(&pickup_state, next_world.marker_count)){
                        world_free(&next_world);
                        MessageBoxA(NULL, "Failed to allocate pickup state for map2", "Map Load Error", MB_ICONERROR);
                        break;
                    }
                    world_free(&world);
                    world = next_world;
                    enemy_sys_free(&enemies);
                    enemy_sys_init(&enemies);
                    if(!enemy_sys_load_gore_assets(&enemies, exe_dir)){
                        /* optional gore assets */
                    }
                    enemy_sys_load_audio_assets(&enemies, exe_dir);
                    if(!mp.in_multiplayer) enemy_sys_spawn_from_world(&enemies, &world, PLAYER_HEIGHT);
                    {
                        Vec3 spawn = world.has_spawn ? world.spawn_pos : v3(0.0f, 0.0f, 0.0f);
                        ctrl.pos = v3(spawn.x, spawn.y + CAMERA_EYE_HEIGHT, spawn.z);
                        vel_y = 0.0f;
                        on_ground = false;
                        bob_phase = 0.0f;
                        bob_blend = 0.0f;
                        hurt_timer = 0.0f;
                        player_dead = false;
                        death_anim = 0.0f;
                        gameplay_msg_timer = 1.8f;
                        snprintf(gameplay_msg, sizeof(gameplay_msg), "entered map2");
                        idle_anchor_valid = false;
                        preview_update_accum = 0.0f;
                        preview_last_cam_pos = v3(1e9f,1e9f,1e9f);
                        preview_last_aim = v3(0,0,0);
                    }
                    current_ep1_map = 2;
                    console_log_add(&console_log, "loaded DATA\\maps\\ep1\\map2.obj");
                }else{
                    MessageBoxA(NULL,
                        "Failed to load DATA\\maps\\ep1\\map2.obj (+ map2.mtl)",
                        "Map Load Error",
                        MB_ICONERROR);
                }
            }else{
                game_completed = true;
            }
        }
        if(world.bounds_valid){
            float pad = PLAYER_RADIUS + 0.05f;
            ctrl.pos.x = clampf(ctrl.pos.x, world.bounds_min.x + pad, world.bounds_max.x - pad);
            ctrl.pos.z = clampf(ctrl.pos.z, world.bounds_min.z + pad, world.bounds_max.z - pad);
        }

        // ---------------------------------------------------------------------
        // CAPSULE-BASED FLOOR/CEILING (NO RAYCAST SNAPS)
        // ---------------------------------------------------------------------
        // The project frequently uses hollow, single-sheet meshes (0 thickness).
        // A raycast-based floor system will inevitably miss a 0-thickness platform
        // for a frame (when the ray origin ends up under the sheet), then snap to a
        // much lower floor -> "teleport under platform".
        //
        // We solve this by treating the player as a true 3D capsule against the
        // world triangle mesh (double-sided), letting the mesh collision resolve
        // both floors and ceilings. Grounding is detected via a tiny downward probe.
        // ---------------------------------------------------------------------


        if(!player_dead && jump_pressed && on_ground){
            vel_y = PLAYER_JUMP_VEL;
            on_ground = false;
            platform_audio_play_sfx(sfx_jump.samples ? &sfx_jump : NULL, 1.0f);
        }

        // -----------------------------------------------------------------
        // CAPSULE-BASED VERTICAL MOTION (SUBSTEPPED)
        // -----------------------------------------------------------------
        // Thin (0-thickness) platforms require sub-stepping. Otherwise the eye
        // point can cross from above to below a sheet in one frame, and a purely
        // discrete solver will keep us on the "below" side (looks like a drop/teleport).
        {
            const float MAX_DY_STEP = 0.06f;
            float remaining = dt;
            int guard = 0;
            while(remaining > 0.0f && guard++ < 32){
                float dy_pred = vel_y * remaining;
                float step_dt = remaining;
                float ady = fabsf(dy_pred);
                if(ady > MAX_DY_STEP && ady > 1e-6f){
                    step_dt = remaining * (MAX_DY_STEP / ady);
                    if(step_dt < 1e-4f) step_dt = 1e-4f;
                }

                vel_y -= PLAYER_GRAVITY * step_dt;
                ctrl.pos.y += vel_y * step_dt;

                float y_before = ctrl.pos.y;
                float x_before = ctrl.pos.x;
                float z_before = ctrl.pos.z;
                player_world_resolve_vertical_only(&world, &ctrl.pos, PLAYER_RADIUS);
                float dy = ctrl.pos.y - y_before;

                // Prevent gravity / floor resolution from introducing sideways drift.
                // Horizontal motion should come from movement input and explicit collision response,
                // not from repeated vertical correction against sloped or uneven triangles.
                ctrl.pos.x = x_before;
                ctrl.pos.z = z_before;

                if(dy > 1e-6f && vel_y < 0.0f) vel_y = 0.0f;
                if(dy < -1e-6f && vel_y > 0.0f) vel_y = 0.0f;

                remaining -= step_dt;
            }

            bool grounded = false;
            {
                Vec3 probe = ctrl.pos;
                probe.y -= 0.04f;
                float y0 = probe.y;
                player_world_collide_dims(&world, &probe, PLAYER_RADIUS, g_player_eye_height, g_player_height, g_player_step_height);
                if(probe.y > y0 + 0.02f) grounded = true;
            }
            on_ground = grounded;
        }

        if(!noclip && on_ground){
            if(wants_move_input){
                apply_player_slope_slide(&world, &ctrl.pos, PLAYER_RADIUS, dt);
            }
        }

        if(!noclip && on_ground && !wants_move_input){
            /*
               Hard-lock horizontal position while standing still.
               This prevents idle/fire sliding from enemy separation, repeated collision
               re-resolution, tiny OBJ floor normal changes, and slope auto-slide.
            */
            ctrl.pos.x = xz_frame_start.x;
            ctrl.pos.z = xz_frame_start.z;
            player_world_resolve_vertical_only(&world, &ctrl.pos, PLAYER_RADIUS);
        }

        {
            const float climb_delta = ctrl.pos.y - cam_y;
            if(noclip){
                cam_y = ctrl.pos.y;
            }else if(on_ground && climb_delta > 0.0f && climb_delta <= g_player_step_height + 0.06f){
                const float k = 1.0f - expf(-14.0f * dt);
                cam_y += climb_delta * k;
                if((ctrl.pos.y - cam_y) < 0.002f) cam_y = ctrl.pos.y;
            }else{
                cam_y = ctrl.pos.y;
            }
        }

        float roll_target_deg = 0.0f;
        if(a && !d) roll_target_deg = +CAMERA_STRAFE_ROLL_DEG;
        else if(d && !a) roll_target_deg = -CAMERA_STRAFE_ROLL_DEG;
        float roll_target = deg_to_rad(roll_target_deg);
        {
            // Remove roll inertia so the view stops immediately with the input.
            cam_roll = roll_target;
        }
        if(player_dead){
            cam_roll += deg_to_rad(-65.0f) * death_anim;
        }

        {
            float moving = (v3_len(move_dir) > 1e-4f && on_ground) ? 1.0f : 0.0f;
            // No blend tail: viewmodel bob starts/stops exactly with movement.
            bob_blend = moving;
            if(bob_blend > 0.001f){
                float sp = speed / PLAYER_SPEED;
                bob_phase += dt * VM_BOB_FREQ * sp;
            }else{
                bob_phase = 0.0f;
            }
        }

        fb_clear(&fb, 0x00202020u);
        fb_clear_z(&fb, -1e30f);

        fb_set_clip(&fb, 0, 0, FB_W - 1, view_h - 1);

        if(tex_sky.pixels){
            fb_blit_sprite_scaled(&fb, &tex_sky, 0, 0, FB_W, view_h);
        }

        Camera cam;
        cam.pos = v3(ctrl.pos.x, cam_y - 0.95f * death_anim, ctrl.pos.z);
        if(mp.in_multiplayer){
            client_net_send_input(&mp, ctrl.pos.x, ctrl.pos.y - CAMERA_EYE_HEIGHT, ctrl.pos.z, ctrl.yaw, ctrl.pitch, move_dir.x, move_dir.z, wants_move_input ? 1 : 0, fire_down ? 1 : 0);
        }
        cam.yaw = ctrl.yaw + recoil_yaw;
        cam.pitch = ctrl.pitch + recoil_pitch + deg_to_rad(58.0f) * death_anim;
        cam.roll = cam_roll;

        Vec3 aim_fwd = v3_norm(cam_forward(cam.yaw, cam.pitch));
        Vec3 aim_right = v3_norm(yaw_right(cam.yaw));
        Vec3 aim_up = v3_norm(v3_cross(aim_right, aim_fwd));
        if(homing_bullet){
            Vec3 homing_dir;
            if(find_homing_target(&enemies, cam.pos, aim_fwd, &homing_dir)){
                aim_fwd = homing_dir;
                aim_right = v3_norm(yaw_right(atan2f(aim_fwd.z, aim_fwd.x)));
                aim_up = v3_norm(v3_cross(aim_right, aim_fwd));
            }
        }

        if(platform_key(&plat, '1')) weapon = WEAPON_SHOTGUN;
        if(player_has_plasmagun && platform_key(&plat, '2')) weapon = WEAPON_PLASMAGUN;
        if(weapon == WEAPON_PLASMAGUN && !player_has_plasmagun) weapon = WEAPON_SHOTGUN;

        bool used_e = false;

        if(world_switch_near(&world, cam.pos, aim_fwd)){
            gameplay_msg_timer = 0.06f;
            snprintf(gameplay_msg, sizeof(gameplay_msg), "press E to press the switch...");
        }else if(world_locked_switch_door_near(&world, cam.pos, aim_fwd)){
            gameplay_msg_timer = 0.06f;
            snprintf(gameplay_msg, sizeof(gameplay_msg), "find the switch to open the door..");
        }

        if(e_pressed && !used_e){
            if(world_switch_try_activate(&world, cam.pos, aim_fwd)){
                used_e = true;
                gameplay_msg_timer = 1.6f;
                snprintf(gameplay_msg, sizeof(gameplay_msg), "press E to press the switch...");
                console_log_add(&console_log, "switch pressed");
            }
        }

// Door interaction: press E near a door (mesh name contains "door") to toggle.
        if(e_pressed && !used_e){
            if(world_doors_try_toggle(&world, cam.pos, aim_fwd)){
                used_e = true;
                console_log_add(&console_log, "door toggled");
            }
        }


        if(!tex_hole.pixels || weapon != WEAPON_SHOTGUN){
            world.preview_active = false;
            preview_update_accum = 0.0f;
        }else{
            preview_update_accum += dt;
            Vec3 dcam = v3_sub(cam.pos, preview_last_cam_pos);
            const float moved2 = v3_dot(dcam, dcam);
            const float aim_change = v3_dot(v3_sub(aim_fwd, preview_last_aim), v3_sub(aim_fwd, preview_last_aim));
            const bool need_preview = world.preview_active == false || preview_update_accum >= 0.05f || moved2 > (0.08f * 0.08f) || aim_change > (0.010f * 0.010f);
            if(need_preview){
                const float preview_spread = 0.10f;
                const float offsets[3][2] = { {0,0}, {0.9f,0}, {-0.9f,0} };
                float best_t = 1e30f;
                RayHit best = {0};
                world.preview_active = false;
                for(int i=0;i<3;++i){
                    float ox = offsets[i][0] * preview_spread;
                    float oy = offsets[i][1] * preview_spread;
                    Vec3 rd = v3_norm(v3_add(aim_fwd, v3_add(v3_mul(aim_right, ox), v3_mul(aim_up, oy))));
                    RayHit hit;
                    if(world_raycast(&world, cam.pos, rd, 0.05f, 50.0f, &hit)){
                        if(hit.t < best_t){ best_t = hit.t; best = hit; }
                    }
                }
                if(best_t < 1e29f){
                    build_decal(&world.preview, best.pos, best.n, 0.12f, &tex_hole);
                    world.preview_active = true;
                }
                preview_last_cam_pos = cam.pos;
                preview_last_aim = aim_fwd;
                preview_update_accum = 0.0f;
            }
        }

        renderer_draw_world(&fb, &world, &cam, CAMERA_FOV_DEG);

        // Draw doors as moving meshes.
        for(size_t di=0; di<world.door_count; ++di){
            const Door* d = &world.doors[di];
            if(!d->mesh || d->mesh->tri_count == 0) continue;
            renderer_draw_mesh_world(&fb, &world, &cam, CAMERA_FOV_DEG,
                                     d->mesh, d->pos, d->yaw, 1.0f);
        }
        for(size_t mi = 0; mi < world.marker_count; ++mi){
            const WorldMarker* m = &world.markers[mi];
            if(pickup_state.collected && pickup_state.collected[mi]) continue;
            const Mesh* pm = NULL;
            float scale = 1.0f;
            if(marker_name_is_shells(m->name)){
                pm = pickup_shells_mesh.tri_count ? &pickup_shells_mesh : NULL;
                scale = 1.0f;
            }else if(marker_name_is_armor(m->name)){
                pm = pickup_armor_mesh.tri_count ? &pickup_armor_mesh : NULL;
                scale = 1.0f;
            }else if(marker_name_is_medkit(m->name)){
                pm = pickup_medkit_mesh.tri_count ? &pickup_medkit_mesh : NULL;
                scale = 1.0f;
            }else if(marker_name_is_plasmagun_item(m->name)){
                pm = pickup_plasmagun_mesh.tri_count ? &pickup_plasmagun_mesh : NULL;
                scale = 1.0f;
            }else if(marker_name_is_plasmaball(m->name)){
                pm = pickup_plasmaball_mesh.tri_count ? &pickup_plasmaball_mesh : NULL;
                scale = 1.0f;
            }
            if(!pm) continue;
            renderer_draw_mesh_world_ypr(&fb, &world, &cam, CAMERA_FOV_DEG,
                                         pm,
                                         v3(m->pos.x, m->pos.y + 0.15f, m->pos.z),
                                         (marker_name_is_medkit(m->name) || marker_name_is_plasmagun_item(m->name) || marker_name_is_plasmaball(m->name)) ? 0.0f : (float)(timeGetTime() & 4095u) * 0.0015f,
                                         0.0f, 0.0f,
                                         v3(0,0,0),
                                         scale);
        }
        if(!mp.in_multiplayer) enemy_sys_draw(&enemies, enemy_assets, &fb, &world, &cam, CAMERA_FOV_DEG);
        if(mp.in_multiplayer){
            client_net_pump(&mp);
            for(int mpi=0; mpi<2; ++mpi){
                const NetPlayerState* ps = &mp.world_state.players[mpi];
                if(!ps->connected || ps->id == mp.client_id) continue;
                client_remote_player_update(&mp_remote, dt, ps);
                client_remote_player_render(&mp_remote, &mp_visuals, &fb, &world, &cam, CAMERA_FOV_DEG);
            }
        }

        fb_clear_z(&fb, 0.0f);

        Vec3 vm_off_t = v3(0,0,0), vm_off_r = v3(0,0,0);
        bool flash_visible = false;
        bool pump_started = false;
        static bool plasma_dryfire_latched = false;

        if(weapon == WEAPON_SHOTGUN){
            bool can_fire_now = (player_shells > 0);
            bool shot = vm_anim_update(&vm, dt, fire_pressed && can_fire_now,
                                       &vm_off_t, &vm_off_r, &flash_visible, &pump_started);
            {
                static bool dryfire_latched = false;
                if(fire_pressed && !can_fire_now && !player_dead){
                    if(!dryfire_latched){
                        console_log_add(&console_log, "out of shells");
                        dryfire_latched = true;
                    }
                }
                if(!fire_down) dryfire_latched = false;
            }
            if(shot){
                if(!infinite_ammo && player_shells > 0) player_shells--;
                platform_audio_play_sfx(sfx_fire.samples ? &sfx_fire : NULL, 1.0f);

                recoil_pitch -= deg_to_rad(RECOIL_KICK_PITCH_DEG);
                recoil_yaw   += deg_to_rad((rng_f01()*2.0f - 1.0f) * RECOIL_KICK_YAW_DEG);

                if(recoil_pitch < deg_to_rad(-25.0f)) recoil_pitch = deg_to_rad(-25.0f);
                if(recoil_pitch > deg_to_rad( 25.0f)) recoil_pitch = deg_to_rad( 25.0f);
                if(recoil_yaw   < deg_to_rad(-15.0f)) recoil_yaw   = deg_to_rad(-15.0f);
                if(recoil_yaw   > deg_to_rad( 15.0f)) recoil_yaw   = deg_to_rad( 15.0f);

                if(!mp.in_multiplayer){
                    enemy_sys_notify_gunshot(&enemies, cam.pos, ENEMY_GUNSHOT_RADIUS);
                    {
                        int pellets = 6 + ((GetTickCount() & 1u) ? 1 : 0);
                        enemy_sys_shotgun_fire(&enemies, &world, cam.pos, aim_fwd, aim_right, aim_up,
                                               0.12f, pellets, 0.05f, 50.0f, silverbullet ? 9999.0f : 1.0f, &tex_hole);
                    }
                }else{
                    client_net_send_shoot(&mp, cam.pos.x, cam.pos.y, cam.pos.z, cam.yaw, cam.pitch, NET_WEAPON_SHOTGUN);
                }
            }
            if(pump_started) platform_audio_play_sfx(sfx_pump.samples ? &sfx_pump : NULL, 1.0f);
        }else if(weapon == WEAPON_PLASMAGUN){
            flash_visible = (plasmagun_flash_t > 0.0f);
            if(fire_down && plasmagun_cooldown <= 0.0f && !player_dead){
                if(player_plasma > 0){
                    if(!infinite_ammo) player_plasma--;
                    plasmagun_cooldown = 0.11f;
                    plasmagun_flash_t = 0.05f;
                    platform_audio_play_sfx(sfx_plasma_fire.samples ? &sfx_plasma_fire : &sfx_fire, 0.95f);
                    recoil_pitch -= deg_to_rad(2.0f);
                    recoil_yaw   += deg_to_rad((rng_f01()*2.0f - 1.0f) * 0.55f);
                    if(recoil_pitch < deg_to_rad(-18.0f)) recoil_pitch = deg_to_rad(-18.0f);
                    if(recoil_yaw   < deg_to_rad(-10.0f)) recoil_yaw   = deg_to_rad(-10.0f);
                    if(recoil_yaw   > deg_to_rad( 10.0f)) recoil_yaw   = deg_to_rad( 10.0f);
                    vm_off_t.z -= 0.070f;
                    vm_off_t.y += 0.020f;
                    vm_off_r.x += 2.5f;
                    if(!mp.in_multiplayer){
                        enemy_sys_notify_gunshot(&enemies, cam.pos, ENEMY_GUNSHOT_RADIUS);
                        enemy_sys_shotgun_fire(&enemies, &world, cam.pos, aim_fwd, aim_right, aim_up,
                                               0.030f, 1, 0.05f, 50.0f, silverbullet ? 9999.0f : 0.34f, &tex_hole);
                    }else{
                        client_net_send_shoot(&mp, cam.pos.x, cam.pos.y, cam.pos.z, cam.yaw, cam.pitch, NET_WEAPON_PLASMAGUN);
                    }
                }else{
                    if(!plasma_dryfire_latched){
                        console_log_add(&console_log, "out of plasma");
                        plasma_dryfire_latched = true;
                    }
                }
            }
            if(!fire_down) plasma_dryfire_latched = false;
        }

        if(!noclip && on_ground && !wants_move_input){
            if(!idle_anchor_valid){
                idle_anchor_pos = ctrl.pos;
                idle_anchor_valid = true;
            }
            {
                const float dx_anchor = ctrl.pos.x - idle_anchor_pos.x;
                const float dz_anchor = ctrl.pos.z - idle_anchor_pos.z;
                const float anchor_d2 = dx_anchor*dx_anchor + dz_anchor*dz_anchor;
                if(anchor_d2 <= (0.060f * 0.060f)){
                    ctrl.pos.x = idle_anchor_pos.x;
                    ctrl.pos.z = idle_anchor_pos.z;
                }else{
                    idle_anchor_pos = ctrl.pos;
                }
            }
        }else{
            idle_anchor_valid = false;
            idle_anchor_pos = ctrl.pos;
        }

        Vec3 muzzle_view = v3(0,0,0);
        int muzzle_ok = 0;

        float s0 = sinf(bob_phase);
        float s1 = sinf(bob_phase * 2.0f);
        Vec3 bob_t = v3(0.0f,
                        fabsf(s1) * VM_BOB_Y * bob_blend,
                        s0 * VM_BOB_Z * bob_blend);
        Vec3 bob_r = v3(s0 * VM_BOB_PITCH_DEG * bob_blend,
                        0.0f,
                        s0 * VM_BOB_ROLL_DEG * bob_blend);

        const Mesh* vm_mesh = (weapon == WEAPON_PLASMAGUN) ? &gun_plasmagun : &gun_shotgun;
        const float use_scale = vm_scale;
        Vec3 base_t = vm_base_t;
        if(crouched) base_t.y -= 0.10f;
        const Vec3 base_r = vm_base_r;

        Vec3 vm_t = v3_add(v3_add(base_t, vm_off_t), bob_t);
        Vec3 vm_r = v3_add(v3_add(base_r, vm_off_r), bob_r);

        vm_r.z += rad_to_deg(cam_roll) * 0.70f;

        renderer_draw_viewmodel(&fb, vm_mesh, CAMERA_FOV_DEG,
                                use_scale, vm_t, vm_r,
                                &muzzle_view, &muzzle_ok);

        if(vm_mesh == &gun_shotgun && flash_visible && muzzle_ok && tex_flash.pixels){
            float fov = deg_to_rad(CAMERA_FOV_DEG);
            float focal = (0.5f*(float)fb.w) / tanf(fov*0.5f);
            float cx = (float)fb.w * 0.5f;
            float cy = (float)view_h * 0.5f;
            int sx = (int)(cx + (muzzle_view.x / muzzle_view.z) * focal);
            int sy = (int)(cy - (muzzle_view.y / muzzle_view.z) * focal);
            int dx = sx - tex_flash.w/2;
            int dy = sy - tex_flash.h/2;
            fb_blit_sprite_black_transparent(&fb, &tex_flash, dx, dy);
        }

        // A tiny screen flash to sell the muzzle flash (kept subtle).
        if(flash_visible){
            fb_set_clip(&fb, 0, 0, FB_W - 1, view_h - 1);
            fb_apply_screen_flash(&fb, 0.10f);
        }

        {
            int cx = FB_W / 2;
            int cy = view_h / 2;
            uint32_t col = 0x0050FF50u;

            fb_fill_rect(&fb, cx - 3, cy, 7, 1, col);

            fb_fill_rect(&fb, cx, cy - 3, 1, 7, col);
        }

        fb_set_clip(&fb, 0, 0, FB_W-1, FB_H-1);

        {
            int dead_now = enemy_dead_count(&enemies);
            if(dead_now > last_dead_count){
                for(int dk=last_dead_count; dk<dead_now; ++dk){
                    ++kill_count;
                    console_log_add(&console_log, "enemy killed (%d/%d)", kill_count, enemies.count);
                }
            }
            last_dead_count = dead_now;

            bool combat_now = enemy_sys_is_combat_active(&enemies);
            if(combat_now != last_combat_state){
                console_log_add(&console_log, combat_now ? "combat started" : "combat ended");
                last_combat_state = combat_now;
            }
            bool dest_now = player_reached_destination(&world, ctrl.pos);
            if(dest_now && !last_destination_reached) console_log_add(&console_log, "destination reached");
            last_destination_reached = dest_now;
        }

        if(mp.in_multiplayer){
            for(int mpi=0; mpi<2; ++mpi){
                const NetPlayerState* ps = &mp.world_state.players[mpi];
                if(ps->connected && ps->id == mp.client_id){
                    player_health = ps->hp;
                    kill_count = ps->kills;
                    player_dead = ps->alive ? false : true;
                    if(fabsf(ctrl.pos.x - ps->pos_x) > 0.35f || fabsf(ctrl.pos.z - ps->pos_z) > 0.35f){
                        ctrl.pos.x = ps->pos_x; ctrl.pos.y = ps->pos_y + CAMERA_EYE_HEIGHT; ctrl.pos.z = ps->pos_z;
                    }
                }
            }
        }

        const Texture* face_tex = &tex_face_80;
        if(player_dead) face_tex = &tex_face_dead;
        else if(godmode) face_tex = &tex_face_gmod;
        else if(player_health >= 80) face_tex = &tex_face_80;
        else if(player_health >= 50) face_tex = &tex_face_50;
        else if(player_health >= 30) face_tex = &tex_face_30;
        else face_tex = &tex_face_10;

        draw_player_hud(&fb, hud_font.atlas.pixels ? &hud_font : &ui_font,
                        &tex_hud_health, &tex_hud_armor, &tex_hud_ammo,
                        &tex_mainhud, face_tex,
                        player_health, player_armor,
                        (weapon == WEAPON_PLASMAGUN) ? player_plasma : player_shells,
                        (weapon == WEAPON_PLASMAGUN) ? "plasma:" : "shells:",
                        player_dead ? death_anim : 0.0f);
        if(player_dead){
            draw_player_death_overlay(&fb, death_anim);
        }
        if(gameplay_msg_timer > 0.0f && gameplay_msg[0]){
            const BitmapFont* gp_font = gameplay_font.atlas.pixels ? &gameplay_font : (ui_font.atlas.pixels ? &ui_font : &hud_font);
            const char* msg = gameplay_msg;
            int scale = 2;
            int tw = font_measure_text(gp_font, msg, scale);
            int tx = (FB_W - tw) / 2;
            int ty = FB_H / 2 - 18;
            fb_fill_rect_blend(&fb, tx - 14, ty - 10, tw + 28, gp_font->line_h * scale + 18, 0x00000000u, 0.45f);
            font_draw_text(&fb, gp_font, tx, ty, scale, msg);
        }
        if(mp.in_multiplayer){
            char kbuf[128];
            int enemy_kills = 0;
            for(int mpi=0; mpi<2; ++mpi){
                const NetPlayerState* ps = &mp.world_state.players[mpi];
                if(ps->connected && ps->id != mp.client_id) enemy_kills = ps->kills;
            }
            snprintf(kbuf, sizeof(kbuf), "You: %d", kill_count);
            font_draw_text(&fb, &ui_font, FB_W - font_measure_text(&ui_font, kbuf, 1) - 8, 8, 1, kbuf);
            snprintf(kbuf, sizeof(kbuf), "Enemy: %d", enemy_kills);
            font_draw_text(&fb, &ui_font, FB_W - font_measure_text(&ui_font, kbuf, 1) - 8, 24, 1, kbuf);
            if(mp_remote.active){
                float sx, sy, sd;
                if(client_nametag_project(&cam, CAMERA_FOV_DEG, FB_W, FB_H, v3(mp_remote.render_pos.x, mp_remote.render_pos.y + 1.6f, mp_remote.render_pos.z), &sx, &sy, &sd)){
                    if(sd < 60.0f && sx >= 0.0f && sx < FB_W && sy >= 0.0f && sy < FB_H){
                        int tx = (int)sx - font_measure_text(&ui_font, mp_remote.name, 1) / 2;
                        int ty = (int)sy - 12;
                        fb_fill_rect_blend(&fb, tx - 4, ty - 2, font_measure_text(&ui_font, mp_remote.name, 1) + 8, ui_font.line_h + 4, 0x000000u, 0.35f);
                        font_draw_text(&fb, &ui_font, tx, ty, 1, mp_remote.name);
                    }
                }
            }
        }
        if(console_open){
            draw_console_overlay(&fb, &ui_font, &console_log, console_input, godmode, noclip, kill_count, enemies.count);
        }

        platform_present(&plat, &fb);

        // FPS cap: 50 FPS max (20 ms per frame).
        {
            const DWORD target_ms = 20;
            DWORD frame_ms = timeGetTime() - frame_start_ms;
            if(frame_ms < target_ms){
                Sleep(target_ms - frame_ms);
            }
        }
    }

    enemy_sys_free(&enemies);
    for(int i=0;i<ENEMY_TYPE_COUNT;i++) enemy_assets_free(&enemy_assets[i]);
    mesh_free(&gun_shotgun);
    mesh_free(&gun_plasmagun);
    mesh_free(&pickup_shells_mesh);
    mesh_free(&pickup_armor_mesh);
    mesh_free(&pickup_medkit_mesh);
    mesh_free(&pickup_plasmagun_mesh);
    mesh_free(&pickup_plasmaball_mesh);
    client_player_visuals_free(&mp_visuals);
    client_net_shutdown(&mp);
    if(mp_lib_ok) client_net_shutdown_lib();
    pickup_state_free(&pickup_state);
    world_free(&world);

    platform_audio_set_loop(NULL, 0.0f);
    platform_audio_free_clip(&sfx_fire);
    platform_audio_free_clip(&sfx_pump);
    platform_audio_free_clip(&sfx_jump);
    platform_audio_free_clip(&sfx_player_damage);
    platform_audio_free_clip(&sfx_secret);
    platform_audio_free_clip(&sfx_plasma_fire);
    platform_audio_free_clip(&loop_noise);
    platform_audio_shutdown();

    tex_free(&tex_flash);
    tex_free(&tex_hud);
    tex_free(&tex_mainhud);
    tex_free(&tex_face_80);
    tex_free(&tex_face_50);
    tex_free(&tex_face_30);
    tex_free(&tex_face_10);
    tex_free(&tex_face_dead);
    tex_free(&tex_face_gmod);
    tex_free(&tex_hole);
    tex_free(&tex_destination);
    font_free(&ui_font);
    font_free(&hud_font);
    font_free(&gameplay_font);
    fb_free(&fb);
    timeEndPeriod(1);
    platform_shutdown(&plat);
    return 0;
}
