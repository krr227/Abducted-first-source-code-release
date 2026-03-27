/*
  math3d.c
  Small vector/matrix math helpers.
*/

#include "math3d.h"
#include <math.h>

Vec3 v3_add(Vec3 a, Vec3 b){ return v3(a.x+b.x, a.y+b.y, a.z+b.z); }
Vec3 v3_sub(Vec3 a, Vec3 b){ return v3(a.x-b.x, a.y-b.y, a.z-b.z); }
Vec3 v3_mul(Vec3 a, float s){ return v3(a.x*s, a.y*s, a.z*s); }
float v3_dot(Vec3 a, Vec3 b){ return a.x*b.x + a.y*b.y + a.z*b.z; }
Vec3 v3_cross(Vec3 a, Vec3 b){
    return v3(a.y*b.z - a.z*b.y,
              a.z*b.x - a.x*b.z,
              a.x*b.y - a.y*b.x);
}
float v3_len(Vec3 a){ return sqrtf(v3_dot(a,a)); }

float v3_len2(Vec3 a){ return v3_dot(a,a); }
Vec3 v3_norm(Vec3 a){
    float L = v3_len(a);
    if(L > 1e-8f) return v3_mul(a, 1.0f/L);
    return v3(0,0,0);
}

float clampf(float x, float a, float b){
    return (x < a) ? a : (x > b) ? b : x;
}
float deg_to_rad(float d){ return d * EI_PI_F / 180.0f; }
float rad_to_deg(float r){ return r * 180.0f / EI_PI_F; }

Vec3 cam_forward(float yaw, float pitch){

    float cy = cosf(yaw), sy = sinf(yaw);
    float cp = cosf(pitch), sp = sinf(pitch);

    return v3(cy * cp, sp, sy * cp);
}

Vec3 yaw_forward(float yaw){
    return v3(cosf(yaw), 0.0f, sinf(yaw));
}
Vec3 yaw_right(float yaw){
    return v3(-sinf(yaw), 0.0f, cosf(yaw));
}
