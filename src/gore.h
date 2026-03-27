/*
  gore.h
  Gore particle pieces and blood decals used on hits/kills.
*/

#pragma once
#include "enemy_ai.h"

// Update gore pieces physics (gravity, floor bounce, lifetime).
// This updates both guts pieces and flying/stuck blood particles.
void gore_update(EnemySystem* s, const World* w, float dt);

// Blood effects.
// - Fountain: flying droplets that eventually stick to geometry.
// - Pool: a larger stuck splat on the floor.
void spawn_blood_fountain(EnemySystem* s, Vec3 pos, Vec3 dir, float intensity);
void spawn_blood_pool(EnemySystem* s, Vec3 pos, float size);

// Guts explosion: spawns multiple flying gore pieces (requires s->guts_mesh).
void spawn_guts_explosion(EnemySystem* s, const World* w, Vec3 pos, float enemy_h);
