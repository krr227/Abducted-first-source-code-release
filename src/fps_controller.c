/*
  fps_controller.c
  First-person movement, collision, camera control.
*/

#include "fps_controller.h"
#include <math.h>

void fps_init(FpsController* c, Vec3 start_pos){
    c->pos = start_pos;
    c->yaw = 0.0f;
    c->pitch = 0.0f;
}

void fps_apply_mouse(FpsController* c, float dx, float dy, float sensitivity){
    if(!c) return;

    c->yaw += dx * sensitivity;

    c->pitch += (-dy) * sensitivity;

    const float limit = deg_to_rad(89.0f);
    c->pitch = clampf(c->pitch, -limit, +limit);

    if(fabsf(c->yaw) > 10000.0f){
        c->yaw = fmodf(c->yaw, EI_TAU_F);
    }
}

Vec3 fps_move_dir_yaw_only(const FpsController* c, bool w, bool a, bool s, bool d){
    if(!c) return v3(0,0,0);

    Vec3 fwd = yaw_forward(c->yaw);
    Vec3 rgt = yaw_right(c->yaw);

    fwd = v3_norm(fwd);
    rgt = v3_norm(rgt);

    float fw = (w ? 1.0f : 0.0f) + (s ? -1.0f : 0.0f);
    float rt = (d ? 1.0f : 0.0f) + (a ? -1.0f : 0.0f);

    Vec3 move = v3_add(v3_mul(fwd, fw), v3_mul(rgt, rt));
    float L = v3_len(move);
    if(L > 1e-6f) move = v3_mul(move, 1.0f / L);
    else move = v3(0,0,0);
    return move;
}
