#pragma once
#include <stdbool.h>
#include "../src/renderer.h"

bool client_nametag_project(const Camera* cam, float fov_deg, int screen_w, int screen_h, Vec3 world_pos, float* out_x, float* out_y, float* out_depth);
