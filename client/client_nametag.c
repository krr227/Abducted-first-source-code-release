#include "client_nametag.h"
#include <math.h>

bool client_nametag_project(const Camera* cam, float fov_deg, int screen_w, int screen_h, Vec3 world_pos, float* out_x, float* out_y, float* out_depth){
    Vec3 rel, fwd, right, up;
    float cy, sy, cp, sp;
    float vx, vy, vz;
    float f;
    if(!cam) return false;
    rel = v3_sub(world_pos, cam->pos);
    cy = cosf(cam->yaw); sy = sinf(cam->yaw);
    cp = cosf(cam->pitch); sp = sinf(cam->pitch);
    fwd = v3(sy * cp, sp, cy * cp);
    right = v3(cy, 0.0f, -sy);
    up = v3_norm(v3_cross(right, fwd));
    vx = v3_dot(rel, right);
    vy = v3_dot(rel, up);
    vz = v3_dot(rel, fwd);
    if(vz <= 0.05f) return false;
    f = (float)screen_w / (2.0f * tanf(deg_to_rad(fov_deg) * 0.5f));
    if(out_x) *out_x = screen_w * 0.5f + (vx * f / vz);
    if(out_y) *out_y = screen_h * 0.5f - (vy * f / vz);
    if(out_depth) *out_depth = vz;
    return true;
}
