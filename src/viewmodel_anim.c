/*
  viewmodel_anim.c
  Viewmodel animation state machine for weapons (shotgun/minigun).
*/

#include "viewmodel_anim.h"
#include "config.h"

static float clamp01(float x){ return x<0?0:(x>1?1:x); }
static float smooth01(float t){ t = clamp01(t); return t*t*(3.0f - 2.0f*t); }
static float ease_in(float t){ t = clamp01(t); return t*t; }
static float ease_out(float t){ t = clamp01(t); float u=1.0f-t; return 1.0f-u*u; }

static const float RECOIL_DUR = 0.085f;
static const float RECOVER_DELAY = 0.300f;
static const float PUMP_FWD_DUR = 0.240f;
static const float PUMP_BACK_DUR = 0.260f;

static const float RECOIL_KICK_Z = -0.18f;

static const float RECOIL_KICK_Y = +0.055f;

static const float RECOIL_PITCH_DEG = +6.0f;

static const float PUMP_MOVE_Z = 0.12f;
static const float PUMP_MOVE_Y = 0.012f;

void vm_anim_init(VMAnim* a){
    a->state = VM_READY;
    a->t = 0.0f;
    a->time_since_shot = 9999.0f;
    a->flash_t = 0.0f;
}

bool vm_anim_update(VMAnim* a, float dt, bool fire_pressed,
                    Vec3* out_pos_offset, Vec3* out_rot_offset_deg,
                    bool* out_flash_visible,
                    bool* out_pump_started){
    if(!a) return false;
    if(out_pump_started) *out_pump_started = false;
    a->time_since_shot += dt;
    if(a->flash_t > 0.0f) a->flash_t -= dt;

    bool shot = false;

    if(fire_pressed && a->state == VM_READY && a->time_since_shot >= SHOT_COOLDOWN){
        a->state = VM_RECOIL;
        a->t = 0.0f;
        a->time_since_shot = 0.0f;
        a->flash_t = FLASH_DURATION;
        shot = true;
    }

    if(a->state != VM_READY) a->t += dt;

    Vec3 pos = v3(0,0,0);
    Vec3 rot = v3(0,0,0);

    if(a->state == VM_RECOIL){
        float t = a->t / RECOIL_DUR;
        float back = 1.0f - smooth01(t);
        pos.z += RECOIL_KICK_Z * back;
        pos.y += RECOIL_KICK_Y * back;
        rot.x += RECOIL_PITCH_DEG * back;
        if(a->t >= RECOIL_DUR){ a->state = VM_RECOVER_DELAY; a->t = 0.0f; }
    }else if(a->state == VM_RECOVER_DELAY){

        if(a->t >= RECOVER_DELAY){
            a->state = VM_PUMP_FWD;
            a->t = 0.0f;
            if(out_pump_started) *out_pump_started = true;
        }
    }else if(a->state == VM_PUMP_FWD){
        float t = a->t / PUMP_FWD_DUR;
        float k = ease_out(t);
        pos.z += PUMP_MOVE_Z * k;
        pos.y += PUMP_MOVE_Y * k;
        rot.x += 1.2f * k;
        if(a->t >= PUMP_FWD_DUR){ a->state = VM_PUMP_BACK; a->t = 0.0f; }
    }else if(a->state == VM_PUMP_BACK){
        float t = a->t / PUMP_BACK_DUR;
        float k = ease_in(t);
        pos.z += PUMP_MOVE_Z * (1.0f - k);
        pos.y += PUMP_MOVE_Y * (1.0f - k);
        rot.x += 1.2f * (1.0f - k);
        if(a->t >= PUMP_BACK_DUR){ a->state = VM_READY; a->t = 0.0f; }
    }

    if(out_pos_offset) *out_pos_offset = pos;
    if(out_rot_offset_deg) *out_rot_offset_deg = rot;
    if(out_flash_visible) *out_flash_visible = (a->flash_t > 0.0f);

    return shot;
}
