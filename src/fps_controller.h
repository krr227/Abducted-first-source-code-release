/*
  fps_controller.h
  First-person movement, collision, camera control.
*/

#pragma once
#include <stdbool.h>
#include "math3d.h"

typedef struct {
    Vec3 pos;
    float yaw;
    float pitch;
} FpsController;

void fps_init(FpsController* c, Vec3 start_pos);

void fps_apply_mouse(FpsController* c, float dx, float dy, float sensitivity);

Vec3 fps_move_dir_yaw_only(const FpsController* c, bool w, bool a, bool s, bool d);
