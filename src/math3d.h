/*
  math3d.h
  Small vector/matrix math helpers.
*/

#pragma once
#include <stdbool.h>

#ifndef EI_PI_F
#define EI_PI_F 3.14159265358979323846f
#endif
#ifndef EI_TAU_F
#define EI_TAU_F (2.0f * EI_PI_F)
#endif

typedef struct { float x, y; } Vec2;
typedef struct { float x, y, z; } Vec3;

static inline Vec2 v2(float x, float y) { Vec2 v = {x,y}; return v; }
static inline Vec3 v3(float x, float y, float z) { Vec3 v = {x,y,z}; return v; }

#ifdef __cplusplus
extern "C" {
#endif

Vec3 v3_add(Vec3 a, Vec3 b);
Vec3 v3_sub(Vec3 a, Vec3 b);
Vec3 v3_mul(Vec3 a, float s);
float v3_dot(Vec3 a, Vec3 b);
Vec3 v3_cross(Vec3 a, Vec3 b);
float v3_len(Vec3 a);
	// Squared length (avoids sqrt).
	float v3_len2(Vec3 a);
Vec3 v3_norm(Vec3 a);

float clampf(float x, float a, float b);
float deg_to_rad(float d);
float rad_to_deg(float r);

Vec3 cam_forward(float yaw, float pitch);

Vec3 yaw_right(float yaw);

Vec3 yaw_forward(float yaw);

#ifdef __cplusplus
}
#endif
