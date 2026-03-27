/*
  enemy_load.h
  Loads enemy animation frames from enemy1.obj objects and shared textures.
*/

#pragma once
#include <stdbool.h>
#include "obj.h"
#include "fbx_anim.h"

typedef enum {
    ENEMY_TYPE_SOLDIER = 0,
    ENEMY_TYPE_DOG = 1,
    ENEMY_TYPE_COUNT = 2
} EnemyType;

typedef struct {
    FbxAnimBaked idle;
    FbxAnimBaked walk;
    FbxAnimBaked attack;
    FbxAnimBaked damage;
    FbxAnimBaked gettingup;

    FbxAnimBaked die;
    FbxAnimBaked corpse;

    float idle_h;
    float walk_h;
    float attack_h;
    float damage_h;
    float gettingup_h;

    float die_h;
    float corpse_h;

    float idle_d;
    float walk_d;
    float attack_d;
    float damage_d;
    float gettingup_d;

    float die_d;
    float corpse_d;
} EnemyRenderAssets;

bool enemy_assets_init(EnemyRenderAssets* a, EnemyType type, const char* exe_dir);
void enemy_assets_free(EnemyRenderAssets* a);
