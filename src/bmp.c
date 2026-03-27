/*
  bmp.c
  Simple 24-bit BMP loader (key-color black) used for textures.
*/

#include "bmp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#pragma pack(push,1)
typedef struct {
    uint16_t bfType;
    uint32_t bfSize;
    uint16_t bfReserved1;
    uint16_t bfReserved2;
    uint32_t bfOffBits;
} BMPFileHeader;

typedef struct {
    uint32_t biSize;
    int32_t  biWidth;
    int32_t  biHeight;
    uint16_t biPlanes;
    uint16_t biBitCount;
    uint32_t biCompression;
    uint32_t biSizeImage;
    int32_t  biXPelsPerMeter;
    int32_t  biYPelsPerMeter;
    uint32_t biClrUsed;
    uint32_t biClrImportant;
} BMPInfoHeader;
#pragma pack(pop)

void tex_free(Texture* t){
    if(!t) return;
    free(t->pixels);
    t->pixels = NULL;
    t->w = t->h = 0;
}

static bool read_exact(FILE* f, void* out, size_t n){
    return fread(out,1,n,f) == n;
}

bool tex_load_bmp(Texture* out, const char* path){
    if(!out || !path) return false;
    tex_free(out);

    FILE* f = fopen(path, "rb");
    if(!f) return false;

    BMPFileHeader fh;
    BMPInfoHeader ih;
    if(!read_exact(f, &fh, sizeof(fh)) || !read_exact(f, &ih, sizeof(ih))){
        fclose(f);
        return false;
    }
    if(fh.bfType != 0x4D42u){
        fclose(f);
        return false;
    }
    if(ih.biCompression != 0){
        fclose(f);
        return false;
    }
    if(ih.biBitCount != 24 && ih.biBitCount != 32){
        fclose(f);
        return false;
    }

    int w = ih.biWidth;
    int h = (ih.biHeight < 0) ? -ih.biHeight : ih.biHeight;
    bool top_down = (ih.biHeight < 0);
    if(w <= 0 || h <= 0){
        fclose(f);
        return false;
    }

    if(fseek(f, (long)fh.bfOffBits, SEEK_SET) != 0){
        fclose(f);
        return false;
    }

    uint32_t* pixels = (uint32_t*)malloc((size_t)w * (size_t)h * sizeof(uint32_t));
    if(!pixels){
        fclose(f);
        return false;
    }

    size_t src_row_bytes = ((size_t)w * (ih.biBitCount/8u));
    size_t src_row_padded = (src_row_bytes + 3u) & ~3u;
    uint8_t* row = (uint8_t*)malloc(src_row_padded);
    if(!row){ free(pixels); fclose(f); return false; }

    for(int y=0; y<h; ++y){
        if(!read_exact(f, row, src_row_padded)){
            free(row); free(pixels); fclose(f);
            return false;
        }
        int dst_y = top_down ? y : (h-1-y);
        for(int x=0; x<w; ++x){
            uint8_t b = row[x*(ih.biBitCount/8u) + 0];
            uint8_t g = row[x*(ih.biBitCount/8u) + 1];
            uint8_t r = row[x*(ih.biBitCount/8u) + 2];
            pixels[(size_t)dst_y*(size_t)w + (size_t)x] = ((uint32_t)r<<16) | ((uint32_t)g<<8) | (uint32_t)b;
        }
    }

    free(row);
    fclose(f);

    out->w = w;
    out->h = h;
    out->pixels = pixels;
    return true;
}
