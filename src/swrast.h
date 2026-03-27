/*
  swrast.h
  Software rasterizer: triangles, depth, texture sampling, blood tinting.
*/

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "bmp.h"

typedef struct {
    int w, h;
    uint32_t* color;
    float* z;

    int clip_x0, clip_y0, clip_x1, clip_y1;
} Framebuffer;

bool fb_init(Framebuffer* fb, int w, int h);
void fb_free(Framebuffer* fb);
void fb_clear(Framebuffer* fb, uint32_t rgb);
void fb_clear_z(Framebuffer* fb, float value);

void fb_set_clip(Framebuffer* fb, int x0, int y0, int x1, int y1);

void fb_fill_rect(Framebuffer* fb, int x, int y, int w, int h, uint32_t rgb);

// Lightly brighten the framebuffer to simulate a small camera flash.
// strength in [0,1].
void fb_apply_screen_flash(Framebuffer* fb, float strength);

void fb_draw_tri_tex(Framebuffer* fb,
                     const Texture* tex,
                     float x0,float y0,float u0,float v0,float z0,
                     float x1,float y1,float u1,float v1,float z1,
                     float x2,float y2,float u2,float v2,float z2,
                     bool wrap, bool ztest);

void fb_draw_tri_tex_lit(Framebuffer* fb,
                     const Texture* tex,
                     float x0,float y0,float u0,float v0,float z0,
                     float x1,float y1,float u1,float v1,float z1,
                     float x2,float y2,float u2,float v2,float z2,
                     bool wrap, bool ztest,
                     float light_mul);

// Same as fb_draw_tri_tex_lit, but applies an additional "blood" tint.
// bloodiness: 0..1 (0 = no tint).
void fb_draw_tri_tex_lit_blood(Framebuffer* fb,
                     const Texture* tex,
                     float x0,float y0,float u0,float v0,float z0,
                     float x1,float y1,float u1,float v1,float z1,
                     float x2,float y2,float u2,float v2,float z2,
                     bool wrap, bool ztest,
                     float light_mul,
                     float bloodiness);

void fb_draw_tri_tex_key_black(Framebuffer* fb,
                              const Texture* tex,
                              float x0,float y0,float u0,float v0,float z0,
                              float x1,float y1,float u1,float v1,float z1,
                              float x2,float y2,float u2,float v2,float z2,
                              bool wrap, bool ztest);

void fb_draw_tri_tex_key_black_lit(Framebuffer* fb,
                              const Texture* tex,
                              float x0,float y0,float u0,float v0,float z0,
                              float x1,float y1,float u1,float v1,float z1,
                              float x2,float y2,float u2,float v2,float z2,
                              bool wrap, bool ztest,
                              float light_mul);

void fb_blit_sprite_black_transparent(Framebuffer* fb, const Texture* tex, int dstx, int dsty);

void fb_blit_sprite_scaled_black_transparent(Framebuffer* fb, const Texture* tex,
                                             int dstx, int dsty, int dstw, int dsth);

void fb_blit_sprite_scaled(Framebuffer* fb, const Texture* tex,
                           int dstx, int dsty, int dstw, int dsth);
