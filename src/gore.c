/*
  gore.c
  Gore particle pieces and blood decals used on hits/kills.
*/

#include "gore.h"

#include <string.h>
#include <math.h>

static uint32_t g_rng = 0xA341316Cu;
static uint32_t rng_u32(void){
    uint32_t x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return x;
}
static float rng_f01(void){
    return (float)(rng_u32() & 0x00FFFFFFu) / 16777216.0f;
}
static float rng_range(float a, float b){
    return a + (b - a) * rng_f01();
}

static GorePiece* gore_alloc(EnemySystem* s){
    if(!s) return NULL;
    for(int i=0;i<ENEMY_MAX_GORES;i++){
        if(!s->gores[i].active){
            memset(&s->gores[i], 0, sizeof(GorePiece));
            s->gores[i].active = true;
            return &s->gores[i];
        }
    }
    int idx = (int)(rng_u32() % (uint32_t)ENEMY_MAX_GORES);
    memset(&s->gores[idx], 0, sizeof(GorePiece));
    s->gores[idx].active = true;
    return &s->gores[idx];
}

static BloodParticle* blood_alloc(EnemySystem* s){
    if(!s) return NULL;
    for(int i=0;i<ENEMY_MAX_BLOOD;i++){
        if(!s->blood[i].active){
            memset(&s->blood[i], 0, sizeof(BloodParticle));
            s->blood[i].active = true;
            return &s->blood[i];
        }
    }
    int idx = (int)(rng_u32() % (uint32_t)ENEMY_MAX_BLOOD);
    memset(&s->blood[idx], 0, sizeof(BloodParticle));
    s->blood[idx].active = true;
    return &s->blood[idx];
}

static Vec3 rand_unit_vec3(void){
    for(int tries=0; tries<16; ++tries){
        float x = rng_range(-1.0f, 1.0f);
        float y = rng_range(-1.0f, 1.0f);
        float z = rng_range(-1.0f, 1.0f);
        float l2 = x*x + y*y + z*z;
        if(l2 > 1e-6f && l2 <= 1.0f){
            float inv = 1.0f / sqrtf(l2);
            return v3(x*inv, y*inv, z*inv);
        }
    }
    return v3(0,1,0);
}

static Vec3 rand_cone(Vec3 axis, float cos_angle){
    axis = v3_norm(axis);
    if(v3_len(axis) < 1e-6f) axis = v3(0,1,0);

    Vec3 a = axis;
    Vec3 up = (fabsf(a.y) < 0.95f) ? v3(0,1,0) : v3(1,0,0);
    Vec3 t = v3_norm(v3_cross(up, a));
    Vec3 b = v3_norm(v3_cross(a, t));

    float u = rng_f01();
    float v = rng_f01();

    float cos_t = (1.0f - u) + u * cos_angle;
    float sin_t = sqrtf(fmaxf(0.0f, 1.0f - cos_t*cos_t));
    float phi = 6.2831853f * v;

    Vec3 dir = v3_add(v3_mul(a, cos_t),
                      v3_add(v3_mul(t, cosf(phi)*sin_t),
                             v3_mul(b, sinf(phi)*sin_t)));
    return v3_norm(dir);
}

void gore_update(EnemySystem* s, const World* w, float dt){
    if(!s || !w) return;
    if(dt <= 0.0f) return;

    // --- guts pieces ---
    const float g = 18.0f;
    const float bounce = 0.22f;
    const float damp_xz = 0.60f;
    const float floor_eps = 0.0015f;

    for(int i=0;i<ENEMY_MAX_GORES;i++){
        GorePiece* p = &s->gores[i];
        if(!p->active) continue;

        p->life -= dt;
        if(p->life <= 0.0f){
            p->active = false;
            continue;
        }

        p->vel.y -= g * dt;
        p->pos = v3_add(p->pos, v3_mul(p->vel, dt));

        p->yaw   += p->yaw_v * dt;
        p->pitch += p->pitch_v * dt;
        p->roll  += p->roll_v * dt;

        Vec3 pos = p->pos;
        world_collide(w, &pos, 0.10f);
        p->pos = pos;

        float fy = 0.0f;
        bool has_floor = world_floor_height_at(w, p->pos.x, p->pos.z,
                                              p->pos.y + 3.0f,
                                              w->bounds_valid ? (w->bounds_min.y - 50.0f) : -1.0e9f,
                                              &fy);
        if(has_floor){
            float miny = fy - (s->guts_miny * p->scale);
            if(p->pos.y < miny){
                p->pos.y = miny + floor_eps;
                if(p->vel.y < 0.0f){
                    p->vel.y = -p->vel.y * bounce;
                    p->vel.x *= damp_xz;
                    p->vel.z *= damp_xz;
                    if(fabsf(p->vel.y) < 0.6f) p->vel.y = 0.0f;
                }
            }
        }
    }

    // --- blood particles (fountain -> stick) ---
    if(!s->blood_loaded) return;

    const float bg = 26.0f;
    const float floor_stick_eps = 0.0020f;

    for(int i=0;i<ENEMY_MAX_BLOOD;i++){
        BloodParticle* b = &s->blood[i];
        if(!b->active) continue;

        b->life -= dt;
        if(b->life <= 0.0f){
            b->active = false;
            continue;
        }

        if(b->stuck) continue;

        Vec3 p0 = b->pos;

        b->vel.y -= bg * dt;
        b->pos = v3_add(b->pos, v3_mul(b->vel, dt));

        // Segment raycast against world triangles for a crisp "impact -> stick" result.
        Vec3 delta = v3_sub(b->pos, p0);
        float dist = v3_len(delta);

        bool stuck = false;
        RayHit hit;
        if(dist > 1e-6f){
            Vec3 rd = v3_mul(delta, 1.0f/dist);
            if(world_raycast(w, p0, rd, 0.0f, dist, &hit)){
                b->pos = v3_add(hit.pos, v3_mul(hit.n, floor_stick_eps));
                b->n = hit.n;
                b->stuck = true;
                b->vel = v3(0,0,0);
                b->size *= rng_range(1.35f, 2.2f);
                if(b->life < 10.0f) b->life = 10.0f;
                stuck = true;
            }
        }

        if(stuck) continue;

        // As a fallback, clamp to floor height (helps when ray misses due to coarse tri layout).
        float fy = 0.0f;
        if(world_floor_height_at(w, b->pos.x, b->pos.z,
                                b->pos.y + 3.0f,
                                w->bounds_valid ? (w->bounds_min.y - 50.0f) : -1.0e9f,
                                &fy))
        {
            if(b->pos.y < fy){
                b->pos.y = fy + floor_stick_eps;
                b->n = v3(0,1,0);
                b->stuck = true;
                b->vel = v3(0,0,0);
                b->size *= rng_range(1.35f, 2.2f);
                if(b->life < 10.0f) b->life = 10.0f;
            }
        }
    }
}

void spawn_blood_pool(EnemySystem* s, Vec3 pos, float size){
    // Drastically reduce overall blood amount.
    // (User request: reduce enemy blood a lot)
    size *= 0.18f;

    if(!s || !s->blood_loaded) return;

    BloodParticle* b = blood_alloc(s);
    if(!b) return;

    b->pos = v3(pos.x, pos.y + 0.006f, pos.z);
    b->n = v3(0,1,0);
    b->stuck = true;
    b->vel = v3(0,0,0);
    // Keep pools small and short-lived.
    b->size = fmaxf(0.10f, size);
    b->life = 12.0f;
}

void spawn_blood_fountain(EnemySystem* s, Vec3 pos, Vec3 dir, float intensity){
    if(!s || !s->blood_loaded) return;

    // Drastically reduce overall blood amount.
    intensity *= 0.20f;
    intensity = clampf(intensity, 0.05f, 1.25f);

    // Keep it subtle: a small spray, not a fountain.
    int count = (int)(26.0f * intensity);
    if(count < 6) count = 6;
    if(count > 64) count = 64;

    Vec3 axis = v3_norm(dir);
    if(v3_len(axis) < 1e-6f) axis = v3(0,1,0);

    for(int i=0;i<count;i++){
        BloodParticle* b = blood_alloc(s);
        if(!b) return;

        Vec3 d = rand_cone(axis, 0.35f); // wide cone
        float sp = rng_range(4.0f, 10.0f) * (0.65f + 0.35f*intensity);

        // Slight upward bias
        if(d.y < 0.05f) d.y = 0.05f;
        d = v3_norm(d);

        b->pos = v3_add(pos, v3(rng_range(-0.10f,0.10f), rng_range(0.10f,0.55f), rng_range(-0.10f,0.10f)));
        b->vel = v3_mul(d, sp);
        b->vel.y += rng_range(2.0f, 6.5f) * intensity;

        b->stuck = false;
        b->n = v3(0,1,0);

        b->size = rng_range(0.012f, 0.032f) * (0.85f + 0.15f*intensity);
        b->life = rng_range(0.45f, 1.05f);

        // Some droplets live longer so they can travel farther.
        if((rng_u32() & 15u) == 0u) b->life = rng_range(0.9f, 1.6f);
    }

    // Also place a few immediate splats around (prevents "empty floor" if droplets miss).
    int splats = (int)(3.0f * intensity);
    if(splats > 8) splats = 8;

    for(int i=0;i<splats;i++){
        BloodParticle* b = blood_alloc(s);
        if(!b) return;

        Vec3 d = rand_unit_vec3();
        d.y = -fabsf(d.y); // mostly downward
        d = v3_norm(d);

        b->pos = v3_add(pos, v3(rng_range(-0.25f,0.25f), rng_range(0.3f,0.8f), rng_range(-0.25f,0.25f)));
        b->vel = v3_mul(d, rng_range(3.0f, 8.0f));
        b->stuck = false;
        b->size = rng_range(0.028f, 0.060f);
        b->life = rng_range(0.6f, 1.3f);
    }
}

void spawn_guts_explosion(EnemySystem* s, const World* w, Vec3 pos, float enemy_h){
    if(!s || !w || !s->guts_loaded) return;

    int pieces = 7 + (int)(rng_u32() % 8u);

    float base_scale = 0.28f;
    if(enemy_h > 1e-6f && s->guts_h > 1e-6f){
        base_scale = (enemy_h / s->guts_h) * 0.33f;
    }

    for(int i=0;i<pieces;i++){
        GorePiece* gp = gore_alloc(s);
        if(!gp) return;

        Vec3 dir = rand_unit_vec3();
        if(dir.y < 0.05f) dir.y = 0.05f;
        dir = v3_norm(dir);

        gp->pos = v3(pos.x, pos.y + enemy_h*0.55f + rng_range(-0.10f, 0.10f), pos.z);
        gp->pos = v3_add(gp->pos, v3(rng_range(-0.15f,0.15f), rng_range(-0.05f,0.10f), rng_range(-0.15f,0.15f)));

        float sp = rng_range(3.0f, 7.5f);
        gp->vel = v3_mul(dir, sp);
        gp->vel.y += rng_range(2.0f, 6.5f);

        gp->yaw   = rng_range(-3.14159f, 3.14159f);
        gp->pitch = rng_range(-3.14159f, 3.14159f);
        gp->roll  = rng_range(-3.14159f, 3.14159f);

        gp->yaw_v   = rng_range(-6.0f, 6.0f);
        gp->pitch_v = rng_range(-7.5f, 7.5f);
        gp->roll_v  = rng_range(-7.5f, 7.5f);

        gp->scale = base_scale * rng_range(0.75f, 1.20f);
        gp->life  = rng_range(4.0f, 7.0f);

        float fy = 0.0f;
        if(world_floor_height_at(w, gp->pos.x, gp->pos.z,
                                gp->pos.y + 3.0f,
                                w->bounds_valid ? (w->bounds_min.y - 50.0f) : -1.0e9f,
                                &fy))
        {
            float miny = fy - (s->guts_miny * gp->scale);
            if(gp->pos.y < miny) gp->pos.y = miny + 0.0015f;
        }
    }
}
