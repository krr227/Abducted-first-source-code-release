/*
  swrast.c
  Software rasterizer: triangles, depth, texture sampling, blood tinting.
*/

#include "swrast.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

static inline int i_min(int a,int b){ return a<b?a:b; }
static inline int i_max(int a,int b){ return a>b?a:b; }
static inline float f_clamp(float v, float lo, float hi){ return v < lo ? lo : (v > hi ? hi : v); }

bool fb_init(Framebuffer* fb, int w, int h){
    if(!fb || w<=0 || h<=0) return false;
    fb->w = w; fb->h = h;
    fb->color = (uint32_t*)malloc((size_t)w*(size_t)h*sizeof(uint32_t));
    fb->z = (float*)malloc((size_t)w*(size_t)h*sizeof(float));
    if(!fb->color || !fb->z){
        free(fb->color); free(fb->z);
        fb->color = NULL; fb->z = NULL; fb->w = fb->h = 0;
        return false;
    }

    fb->clip_x0 = 0;
    fb->clip_y0 = 0;
    fb->clip_x1 = w - 1;
    fb->clip_y1 = h - 1;
    return true;
}

void fb_free(Framebuffer* fb){
    if(!fb) return;
    free(fb->color); free(fb->z);
    fb->color=NULL; fb->z=NULL;
    fb->w=fb->h=0;
}

void fb_clear(Framebuffer* fb, uint32_t rgb){
    if(!fb || !fb->color) return;
    size_t n = (size_t)fb->w*(size_t)fb->h;
    for(size_t i=0;i<n;++i) fb->color[i] = rgb;
}
void fb_clear_z(Framebuffer* fb, float value){
    if(!fb || !fb->z) return;
    size_t n = (size_t)fb->w*(size_t)fb->h;
    for(size_t i=0;i<n;++i) fb->z[i] = value;
}

void fb_set_clip(Framebuffer* fb, int x0, int y0, int x1, int y1){
    if(!fb) return;
    if(x0 < 0) x0 = 0;
    if(y0 < 0) y0 = 0;
    if(x1 >= fb->w) x1 = fb->w - 1;
    if(y1 >= fb->h) y1 = fb->h - 1;
    if(x1 < x0) x1 = x0;
    if(y1 < y0) y1 = y0;
    fb->clip_x0 = x0;
    fb->clip_y0 = y0;
    fb->clip_x1 = x1;
    fb->clip_y1 = y1;
}

void fb_fill_rect(Framebuffer* fb, int x, int y, int w, int h, uint32_t rgb){
    if(!fb || !fb->color || w<=0 || h<=0) return;
    int x0 = x;
    int y0 = y;
    int x1 = x + w - 1;
    int y1 = y + h - 1;

    if(x0 < fb->clip_x0) x0 = fb->clip_x0;
    if(y0 < fb->clip_y0) y0 = fb->clip_y0;
    if(x1 > fb->clip_x1) x1 = fb->clip_x1;
    if(y1 > fb->clip_y1) y1 = fb->clip_y1;
    if(x0 > x1 || y0 > y1) return;

    for(int py=y0; py<=y1; ++py){
        size_t row = (size_t)py*(size_t)fb->w;
        for(int px=x0; px<=x1; ++px){
            fb->color[row + (size_t)px] = rgb;
        }
    }
}

void fb_apply_screen_flash(Framebuffer* fb, float strength){
    if(!fb || !fb->color) return;
    strength = f_clamp(strength, 0.0f, 1.0f);
    if(strength <= 0.0001f) return;

    // Only apply over the current clip rectangle (UI/HUD may be outside).
    const int x0 = fb->clip_x0;
    const int y0 = fb->clip_y0;
    const int x1 = fb->clip_x1;
    const int y1 = fb->clip_y1;

    // Simple "brighten toward white" blend: c = c + s*(255-c)
    // This is cheap and works well in RGB888 packed into 0x00RRGGBB.
    for(int y=y0; y<=y1; ++y){
        size_t row = (size_t)y*(size_t)fb->w;
        for(int x=x0; x<=x1; ++x){
            uint32_t c = fb->color[row + (size_t)x];
            int r = (int)((c >> 16) & 255u);
            int g = (int)((c >> 8)  & 255u);
            int b = (int)( c        & 255u);

            r = r + (int)((255 - r) * strength);
            g = g + (int)((255 - g) * strength);
            b = b + (int)((255 - b) * strength);

            fb->color[row + (size_t)x] = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
        }
    }
}


static inline float edgef(float ax,float ay,float bx,float by,float cx,float cy){
    return (cx-ax)*(by-ay) - (cy-ay)*(bx-ax);
}

static inline uint32_t rgb_mul(uint32_t c, float m){
    if(m <= 0.0f) return 0;
    if(m > 4.0f) m = 4.0f;
    int r = (int)((float)((c >> 16) & 0xFF) * m);
    int g = (int)((float)((c >> 8) & 0xFF) * m);
    int b = (int)((float)(c & 0xFF) * m);
    if(r>255) r=255;
    if(g>255) g=255;
    if(b>255) b=255;
    return ((uint32_t)r<<16) | ((uint32_t)g<<8) | (uint32_t)b;
}

static inline uint32_t rgb_blood_tint(uint32_t c, float bloodiness){
    bloodiness = f_clamp(bloodiness, 0.0f, 1.0f);
    if(bloodiness <= 0.0001f) return c;
    int r = (int)((c >> 16) & 255u);
    int g = (int)((c >> 8)  & 255u);
    int b = (int)( c        & 255u);
    const float keep = 1.0f - 0.55f * bloodiness;
    const float gkeep = 1.0f - 0.80f * bloodiness;
    const float bkeep = 1.0f - 0.90f * bloodiness;
    r = (int)((float)r * keep + 70.0f * bloodiness);
    g = (int)((float)g * gkeep);
    b = (int)((float)b * bkeep);
    if(r > 255) r = 255;
    if(g > 255) g = 255;
    if(b > 255) b = 255;
    return ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}

static inline uint32_t tex_sample_nearest_fixed(const Texture* t, int32_t ufx, int32_t vfx, bool wrap){
    if(!t || !t->pixels || t->w<=0 || t->h<=0) return 0;
    const int32_t one = 1 << 16;
    if(wrap){
        ufx %= one; if(ufx < 0) ufx += one;
        vfx %= one; if(vfx < 0) vfx += one;
    }else{
        if(ufx < 0) ufx = 0;
        if(ufx > one) ufx = one;
        if(vfx < 0) vfx = 0;
        if(vfx > one) vfx = one;
    }
    int64_t xs = ((int64_t)ufx * (int64_t)(t->w - 1) + (1 << 15)) >> 16;
    int64_t ys = (((int64_t)(one - vfx) * (int64_t)(t->h - 1)) + (1 << 15)) >> 16;
    int x = (int)xs;
    int y = (int)ys;
    if(x < 0) x = 0; else if(x >= t->w) x = t->w - 1;
    if(y < 0) y = 0; else if(y >= t->h) y = t->h - 1;
    return t->pixels[(size_t)y*(size_t)t->w + (size_t)x];
}

enum {
    TRI_DRAW_LIT       = 1 << 0,
    TRI_DRAW_BLOOD     = 1 << 1,
    TRI_DRAW_KEYBLACK  = 1 << 2
};

static void fb_draw_tri_tex_core(Framebuffer* fb,
                                 const Texture* tex,
                                 float x0,float y0,float u0,float v0,float z0,
                                 float x1,float y1,float u1,float v1,float z1,
                                 float x2,float y2,float u2,float v2,float z2,
                                 bool wrap, bool ztest,
                                 float light_mul,
                                 float bloodiness,
                                 unsigned flags)
{
    if(!fb || !fb->color || !fb->z || !tex || !tex->pixels) return;
    if(z0 <= 1e-6f || z1 <= 1e-6f || z2 <= 1e-6f) return;

#if SWRAST_USE_FIXED_EDGE
    const int FP = 4;
    const int SUB = 1 << FP;
    const float scale = (float)SUB;
    const int64_t FX_HALF = (int64_t)SUB / 2;

    int32_t fx0 = (int32_t)lroundf(x0 * scale);
    int32_t fy0 = (int32_t)lroundf(y0 * scale);
    int32_t fx1 = (int32_t)lroundf(x1 * scale);
    int32_t fy1 = (int32_t)lroundf(y1 * scale);
    int32_t fx2 = (int32_t)lroundf(x2 * scale);
    int32_t fy2 = (int32_t)lroundf(y2 * scale);

    int minx = i_max((int)floorf(fminf(x0, fminf(x1,x2))), fb->clip_x0);
    int miny = i_max((int)floorf(fminf(y0, fminf(y1,y2))), fb->clip_y0);
    int maxx = i_min((int)ceilf (fmaxf(x0, fmaxf(x1,x2))), fb->clip_x1);
    int maxy = i_min((int)ceilf (fmaxf(y0, fmaxf(y1,y2))), fb->clip_y1);
    if(minx > maxx || miny > maxy) return;

    int64_t area_i = ((int64_t)(fx2 - fx1) * (int64_t)(fy0 - fy1)) - ((int64_t)(fy2 - fy1) * (int64_t)(fx0 - fx1));
    if(area_i == 0) return;
    const int orient = (area_i > 0) ? 1 : -1;
    const float area = (float)area_i / (scale * scale);
    if(fabsf(area) < 1e-12f) return;

    const float invz0 = 1.0f / z0;
    const float invz1 = 1.0f / z1;
    const float invz2 = 1.0f / z2;
    const float uoz0 = u0 * invz0;
    const float voz0 = v0 * invz0;
    const float uoz1 = u1 * invz1;
    const float voz1 = v1 * invz1;
    const float uoz2 = u2 * invz2;
    const float voz2 = v2 * invz2;

    const float inv_area = 1.0f / area;
    const float dinvz_dx = ((invz0 * (y1 - y2)) + (invz1 * (y2 - y0)) + (invz2 * (y0 - y1))) * inv_area;
    const float dinvz_dy = ((invz0 * (x2 - x1)) + (invz1 * (x0 - x2)) + (invz2 * (x1 - x0))) * inv_area;
    const float duoz_dx  = ((uoz0  * (y1 - y2)) + (uoz1  * (y2 - y0)) + (uoz2  * (y0 - y1))) * inv_area;
    const float duoz_dy  = ((uoz0  * (x2 - x1)) + (uoz1  * (x0 - x2)) + (uoz2  * (x1 - x0))) * inv_area;
    const float dvoz_dx  = ((voz0  * (y1 - y2)) + (voz1  * (y2 - y0)) + (voz2  * (y0 - y1))) * inv_area;
    const float dvoz_dy  = ((voz0  * (x2 - x1)) + (voz1  * (x0 - x2)) + (voz2  * (x1 - x0))) * inv_area;

    const float invz_c = invz0 - dinvz_dx * x0 - dinvz_dy * y0;
    const float uoz_c  = uoz0  - duoz_dx  * x0 - duoz_dy  * y0;
    const float voz_c  = voz0  - dvoz_dx  * x0 - dvoz_dy  * y0;

    const int64_t step_w0_x = -(int64_t)(fy2 - fy1) * orient;
    const int64_t step_w0_y =  (int64_t)(fx2 - fx1) * orient;
    const int64_t step_w1_x = -(int64_t)(fy0 - fy2) * orient;
    const int64_t step_w1_y =  (int64_t)(fx0 - fx2) * orient;
    const int64_t step_w2_x = -(int64_t)(fy1 - fy0) * orient;
    const int64_t step_w2_y =  (int64_t)(fx1 - fx0) * orient;

    int64_t px0 = (int64_t)minx * SUB + FX_HALF;
    int64_t py0 = (int64_t)miny * SUB + FX_HALF;
    int64_t row_w0 = ((((int64_t)fx2 - fx1) * (py0 - fy1)) - (((int64_t)fy2 - fy1) * (px0 - fx1))) * orient;
    int64_t row_w1 = ((((int64_t)fx0 - fx2) * (py0 - fy2)) - (((int64_t)fy0 - fy2) * (px0 - fx2))) * orient;
    int64_t row_w2 = ((((int64_t)fx1 - fx0) * (py0 - fy0)) - (((int64_t)fy1 - fy0) * (px0 - fx0))) * orient;

    for(int y=miny; y<=maxy; ++y){
        int64_t w0i = row_w0;
        int64_t w1i = row_w1;
        int64_t w2i = row_w2;

        float py = (float)y + 0.5f;
        float invz_row = dinvz_dx * ((float)minx + 0.5f) + dinvz_dy * py + invz_c;
        float uoz_row  = duoz_dx  * ((float)minx + 0.5f) + duoz_dy  * py + uoz_c;
        float voz_row  = dvoz_dx  * ((float)minx + 0.5f) + dvoz_dy  * py + voz_c;

        float invz = invz_row;
        float uoz = uoz_row;
        float voz = voz_row;

        size_t idx = (size_t)y*(size_t)fb->w + (size_t)minx;
        for(int x=minx; x<=maxx; ++x, ++idx){
            if(w0i >= 0 && w1i >= 0 && w2i >= 0){
                if(invz > 0.0f && (!ztest || invz > fb->z[idx])){
                    float u = uoz / invz;
                    float v = voz / invz;
                    int32_t ufx = (int32_t)lroundf(u * 65536.0f);
                    int32_t vfx = (int32_t)lroundf(v * 65536.0f);
                    uint32_t c = tex_sample_nearest_fixed(tex, ufx, vfx, wrap);
                    if(!((flags & TRI_DRAW_KEYBLACK) && ((c & 0x00FFFFFFu) == 0x000000u))){
                        if(flags & TRI_DRAW_LIT) c = rgb_mul(c, light_mul);
                        if(flags & TRI_DRAW_BLOOD) c = rgb_blood_tint(c, bloodiness);
                        fb->color[idx] = c;
                        if(ztest) fb->z[idx] = invz;
                    }
                }
            }
            w0i += step_w0_x;
            w1i += step_w1_x;
            w2i += step_w2_x;
            invz += dinvz_dx;
            uoz  += duoz_dx;
            voz  += dvoz_dx;
        }
        row_w0 += step_w0_y;
        row_w1 += step_w1_y;
        row_w2 += step_w2_y;
    }
#else
    float invz0 = 1.0f / z0;
    float invz1 = 1.0f / z1;
    float invz2 = 1.0f / z2;

    float uoz0 = u0 * invz0;
    float voz0 = v0 * invz0;
    float uoz1 = u1 * invz1;
    float voz1 = v1 * invz1;
    float uoz2 = u2 * invz2;
    float voz2 = v2 * invz2;

    int minx = (int)floorf(fminf(x0, fminf(x1,x2)));
    int maxx = (int)ceilf (fmaxf(x0, fmaxf(x1,x2)));
    int miny = (int)floorf(fminf(y0, fminf(y1,y2)));
    int maxy = (int)ceilf (fmaxf(y0, fmaxf(y1,y2)));

    minx = i_max(minx, fb->clip_x0);
    miny = i_max(miny, fb->clip_y0);
    maxx = i_min(maxx, fb->clip_x1);
    maxy = i_min(maxy, fb->clip_y1);
    if(minx > maxx || miny > maxy) return;

    float area = edgef(x0,y0, x1,y1, x2,y2);
    if(fabsf(area) < 1e-8f) return;

    for(int y=miny; y<=maxy; ++y){
        for(int x=minx; x<=maxx; ++x){
            float px = (float)x + 0.5f;
            float py = (float)y + 0.5f;
            float w0 = edgef(x1,y1, x2,y2, px,py);
            float w1 = edgef(x2,y2, x0,y0, px,py);
            float w2 = edgef(x0,y0, x1,y1, px,py);
            if((w0>=0 && w1>=0 && w2>=0 && area>0) || (w0<=0 && w1<=0 && w2<=0 && area<0)){
                w0 /= area; w1 /= area; w2 /= area;
                float invz = w0*invz0 + w1*invz1 + w2*invz2;
                if(invz <= 0) continue;
                size_t idx = (size_t)y*(size_t)fb->w + (size_t)x;
                if(ztest && invz <= fb->z[idx]) continue;
                float uoz = w0*uoz0 + w1*uoz1 + w2*uoz2;
                float voz = w0*voz0 + w1*voz1 + w2*voz2;
                float u = uoz / invz;
                float v = voz / invz;
                uint32_t c = tex_sample_nearest(tex, u, v, wrap);
                if((flags & TRI_DRAW_KEYBLACK) && ((c & 0x00FFFFFFu) == 0x000000u)) continue;
                if(flags & TRI_DRAW_LIT) c = rgb_mul(c, light_mul);
                if(flags & TRI_DRAW_BLOOD) c = rgb_blood_tint(c, bloodiness);
                fb->color[idx] = c;
                if(ztest) fb->z[idx] = invz;
            }
        }
    }
#endif
}

void fb_draw_tri_tex(Framebuffer* fb,
                     const Texture* tex,
                     float x0,float y0,float u0,float v0,float z0,
                     float x1,float y1,float u1,float v1,float z1,
                     float x2,float y2,float u2,float v2,float z2,
                     bool wrap, bool ztest)
{
    fb_draw_tri_tex_core(fb, tex,
                         x0,y0,u0,v0,z0,
                         x1,y1,u1,v1,z1,
                         x2,y2,u2,v2,z2,
                         wrap, ztest,
                         1.0f, 0.0f, 0u);
}

void fb_draw_tri_tex_lit(Framebuffer* fb,
                     const Texture* tex,
                     float x0,float y0,float u0,float v0,float z0,
                     float x1,float y1,float u1,float v1,float z1,
                     float x2,float y2,float u2,float v2,float z2,
                     bool wrap, bool ztest,
                     float light_mul)
{
    fb_draw_tri_tex_core(fb, tex,
                         x0,y0,u0,v0,z0,
                         x1,y1,u1,v1,z1,
                         x2,y2,u2,v2,z2,
                         wrap, ztest,
                         light_mul, 0.0f, TRI_DRAW_LIT);
}

void fb_draw_tri_tex_lit_blood(Framebuffer* fb,
                     const Texture* tex,
                     float x0,float y0,float u0,float v0,float z0,
                     float x1,float y1,float u1,float v1,float z1,
                     float x2,float y2,float u2,float v2,float z2,
                     bool wrap, bool ztest,
                     float light_mul,
                     float bloodiness)
{
    fb_draw_tri_tex_core(fb, tex,
                         x0,y0,u0,v0,z0,
                         x1,y1,u1,v1,z1,
                         x2,y2,u2,v2,z2,
                         wrap, ztest,
                         light_mul, bloodiness, TRI_DRAW_LIT | TRI_DRAW_BLOOD);
}

void fb_draw_tri_tex_key_black(Framebuffer* fb,
                              const Texture* tex,
                              float x0,float y0,float u0,float v0,float z0,
                              float x1,float y1,float u1,float v1,float z1,
                              float x2,float y2,float u2,float v2,float z2,
                              bool wrap, bool ztest)
{
    fb_draw_tri_tex_core(fb, tex,
                         x0,y0,u0,v0,z0,
                         x1,y1,u1,v1,z1,
                         x2,y2,u2,v2,z2,
                         wrap, ztest,
                         1.0f, 0.0f, TRI_DRAW_KEYBLACK);
}

void fb_draw_tri_tex_key_black_lit(Framebuffer* fb,
                              const Texture* tex,
                              float x0,float y0,float u0,float v0,float z0,
                              float x1,float y1,float u1,float v1,float z1,
                              float x2,float y2,float u2,float v2,float z2,
                              bool wrap, bool ztest,
                              float light_mul)
{
    fb_draw_tri_tex_core(fb, tex,
                         x0,y0,u0,v0,z0,
                         x1,y1,u1,v1,z1,
                         x2,y2,u2,v2,z2,
                         wrap, ztest,
                         light_mul, 0.0f, TRI_DRAW_LIT | TRI_DRAW_KEYBLACK);
}

void fb_blit_sprite_black_transparent(Framebuffer* fb, const Texture* tex, int dstx, int dsty){
    if(!fb || !fb->color || !tex || !tex->pixels) return;
    for(int y=0; y<tex->h; ++y){
        int py = dsty + y;
        if(py < fb->clip_y0 || py > fb->clip_y1) continue;
        for(int x=0; x<tex->w; ++x){
            int px = dstx + x;
            if(px < fb->clip_x0 || px > fb->clip_x1) continue;
            uint32_t c = tex->pixels[(size_t)y*(size_t)tex->w + (size_t)x];
            if((c & 0x00FFFFFFu) == 0x000000u) continue;
            fb->color[(size_t)py*(size_t)fb->w + (size_t)px] = c;
        }
    }
}

void fb_blit_sprite_scaled_black_transparent(Framebuffer* fb, const Texture* tex,
                                             int dstx, int dsty, int dstw, int dsth)
{
    if(!fb || !fb->color || !tex || !tex->pixels) return;
    if(dstw <= 0 || dsth <= 0) return;

    int x0 = dstx;
    int y0 = dsty;
    int x1 = dstx + dstw - 1;
    int y1 = dsty + dsth - 1;

    if(x0 < fb->clip_x0) x0 = fb->clip_x0;
    if(y0 < fb->clip_y0) y0 = fb->clip_y0;
    if(x1 > fb->clip_x1) x1 = fb->clip_x1;
    if(y1 > fb->clip_y1) y1 = fb->clip_y1;
    if(x0 > x1 || y0 > y1) return;

    for(int py=y0; py<=y1; ++py){
        float ty = (dsth > 1) ? (float)(py - dsty) / (float)(dsth - 1) : 0.0f;
        int sy = (int)(ty * (float)(tex->h - 1) + 0.5f);
        if(sy < 0) sy = 0;
        if(sy >= tex->h) sy = tex->h - 1;
        size_t srow = (size_t)sy*(size_t)tex->w;
        size_t drow = (size_t)py*(size_t)fb->w;

        for(int px=x0; px<=x1; ++px){
            float tx = (dstw > 1) ? (float)(px - dstx) / (float)(dstw - 1) : 0.0f;
            int sx = (int)(tx * (float)(tex->w - 1) + 0.5f);
            if(sx < 0) sx = 0;
            if(sx >= tex->w) sx = tex->w - 1;
            uint32_t c = tex->pixels[srow + (size_t)sx];
            if((c & 0x00FFFFFFu) == 0x000000u) continue;
            fb->color[drow + (size_t)px] = c;
        }
    }
}

void fb_blit_sprite_scaled(Framebuffer* fb, const Texture* tex,
                           int dstx, int dsty, int dstw, int dsth)
{
    if(!fb || !fb->color || !tex || !tex->pixels) return;
    if(dstw <= 0 || dsth <= 0) return;

    int x0 = dstx;
    int y0 = dsty;
    int x1 = dstx + dstw - 1;
    int y1 = dsty + dsth - 1;

    if(x0 < fb->clip_x0) x0 = fb->clip_x0;
    if(y0 < fb->clip_y0) y0 = fb->clip_y0;
    if(x1 > fb->clip_x1) x1 = fb->clip_x1;
    if(y1 > fb->clip_y1) y1 = fb->clip_y1;
    if(x0 > x1 || y0 > y1) return;

    for(int py=y0; py<=y1; ++py){
        float ty = (dsth > 1) ? (float)(py - dsty) / (float)(dsth - 1) : 0.0f;
        int sy = (int)(ty * (float)(tex->h - 1) + 0.5f);
        if(sy < 0) sy = 0;
        if(sy >= tex->h) sy = tex->h - 1;
        size_t srow = (size_t)sy*(size_t)tex->w;
        size_t drow = (size_t)py*(size_t)fb->w;

        for(int px=x0; px<=x1; ++px){
            float tx = (dstw > 1) ? (float)(px - dstx) / (float)(dstw - 1) : 0.0f;
            int sx = (int)(tx * (float)(tex->w - 1) + 0.5f);
            if(sx < 0) sx = 0;
            if(sx >= tex->w) sx = tex->w - 1;
            fb->color[drow + (size_t)px] = tex->pixels[srow + (size_t)sx];
        }
    }
}
