/*
  q1bsp.h
  Tiny Quake1 BSP helper used for legacy/testing (not the main map path).
*/

#pragma once
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    float x,y,z;
} Q1Vec3;

typedef struct {
    Q1Vec3* verts;
    size_t vert_count;

    unsigned short* edges;
    size_t edge_count;

    int* surfedges;
    size_t surfedge_count;

    struct Q1Face* faces;
    size_t face_count;

    struct Q1Texinfo* texinfo;
    size_t texinfo_count;

    struct Q1Miptex* miptex;
    size_t miptex_count;

    char* entities;
    size_t entities_len;
} Q1Bsp;

typedef struct Q1Miptex {
    char name[16];
    int width;
    int height;
} Q1Miptex;

typedef struct Q1Texinfo {
    float s[4];
    float t[4];
    int miptex;
    int flags;
} Q1Texinfo;

typedef struct Q1Face {
    int firstedge;
    int numedges;
    int texinfo;
} Q1Face;

bool q1bsp_load(Q1Bsp* out, const char* path);
void q1bsp_free(Q1Bsp* b);
