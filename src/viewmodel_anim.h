/*
  viewmodel_anim.h
  Viewmodel animation state machine for weapons (shotgun/minigun).
*/

#pragma once
#include <stdbool.h>
#include "math3d.h"

typedef enum {
    VM_READY = 0,
    VM_RECOIL,
    VM_RECOVER_DELAY,
    VM_PUMP_FWD,
    VM_PUMP_BACK
} VMAnimState;

typedef struct {
    VMAnimState state;
    float t;
    float time_since_shot;
    float flash_t;
} VMAnim;

void vm_anim_init(VMAnim* a);

bool vm_anim_update(VMAnim* a, float dt, bool fire_pressed,
                    Vec3* out_pos_offset, Vec3* out_rot_offset_deg,
                    bool* out_flash_visible,
                    bool* out_pump_started);
