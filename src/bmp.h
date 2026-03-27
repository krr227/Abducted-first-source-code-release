/*
  bmp.h
  Simple 24-bit BMP loader (key-color black) used for textures.
*/

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <math.h>

typedef struct {
    int w, h;
    uint32_t* pixels;
} Texture;

#ifdef __cplusplus
extern "C" {
#endif

void tex_free(Texture* t);
bool tex_load_bmp(Texture* out, const char* path);

#ifdef __cplusplus
}
#endif

static inline uint32_t tex_sample_nearest(const Texture* t, float u, float v, bool wrap){
    if(!t || !t->pixels || t->w<=0 || t->h<=0) return 0;
    if(wrap){

        u = u - floorf(u);
        v = v - floorf(v);
    }else{
        if(u < 0) u = 0;
        if(u > 1) u = 1;
        if(v < 0) v = 0;
        if(v > 1) v = 1;
    }
    int x = (int)(u * (t->w - 1) + 0.5f);
    int y = (int)((1.0f - v) * (t->h - 1) + 0.5f);

    if(x < 0) x = 0;
    if(x >= t->w) x = t->w - 1;
    if(y < 0) y = 0;
    if(y >= t->h) y = t->h - 1;
    return t->pixels[y*(size_t)t->w + (size_t)x];
}
