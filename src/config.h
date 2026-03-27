/*
  config.h
  Build-time configuration constants (resolution, FOV, etc).
*/

#pragma once

#define FB_W 640
#define FB_H 480

#define CAMERA_EYE_HEIGHT 1.6f
#define CAMERA_NEAR_Z 0.10f
#define CAMERA_FOV_DEG 70.0f

// World rendering distance (in world units). Triangles further than this from
// the camera are skipped in the software rasterizer to prevent extreme frame
// drops on large maps.
#define WORLD_RENDER_DISTANCE 55.0f

// Spatial grid cell size for triangle broadphase (XZ). Smaller increases grid
// resolution (more cells), larger increases per-cell triangle counts.
#define WORLD_TRI_GRID_CELL 2.5f

#define CAMERA_STEP_SMOOTH_UPS 2.4f

#define PLAYER_CAMERA_STEP_HEIGHT (CAMERA_EYE_HEIGHT * (1.0f/3.0f))

#define PLAYER_RADIUS 0.25f

#define WORLD_TEX_TILE_SIZE 8.0f

#define PLAYER_HEIGHT (CAMERA_EYE_HEIGHT + 0.15f)
// Movement speed in world units per second.
// Raised significantly per request to make traversal much faster.
#define PLAYER_SPEED 12.0f
#define PLAYER_SENSITIVITY 0.0022f

// Step-up height is based directly on the player camera height.
// User rule: any mesh should step smoothly if the ledge is within 1/3 of the
// camera height. Keep every related path using the same camera-derived value.
#define PLAYER_MAX_STEP_HEIGHT PLAYER_CAMERA_STEP_HEIGHT
#define PLAYER_STEP_HEIGHT PLAYER_CAMERA_STEP_HEIGHT

// Smooth stepping: split the rise across multiple collision solves instead of
// popping the player up in one frame. Tying this to camera height keeps the
// smoothing consistent if the camera height changes later.
#define PLAYER_STEP_SMOOTH_MAX_RISE_PER_SOLVE (PLAYER_CAMERA_STEP_HEIGHT * 0.28f)

// Camera recoil tuning.
#define RECOIL_KICK_PITCH_DEG 6.0f
#define RECOIL_KICK_YAW_DEG   1.8f
#define RECOIL_RETURN_SMOOTH  14.0f

#define PLAYER_GRAVITY 18.0f
#define PLAYER_JUMP_VEL 6.5f

#define CAMERA_STRAFE_ROLL_DEG 9.0f
#define CAMERA_ROLL_SMOOTH 12.0f

#define VM_BOB_FREQ 9.0f
#define VM_BOB_Z 0.075f
#define VM_BOB_Y 0.018f
#define VM_BOB_PITCH_DEG 1.2f
#define VM_BOB_ROLL_DEG 1.0f

#define SHOT_COOLDOWN 0.45f
#define FLASH_DURATION 0.08f

#define ENEMY1_RADIUS 0.30f
#define ENEMY1_HEIGHT 1.70f
#define ENEMY1_STEP_HEIGHT 0.60f

#define ENEMY1_IDLE_FRAME_DT 0.22f
#define ENEMY1_WALK_FRAME_DT 0.12f

// Combat / alert tuning
#define ENEMY_AGGRO_RADIUS 6.0f
#define ENEMY_GUNSHOT_RADIUS 16.0f
#define ENEMY_GUNSHOT_ALERT_TIME 1.25f
#define COMBAT_GRACE_TIME 3.0f
#define COMBAT_MUSIC_GAIN 0.35f

// Enable the faster fixed-edge software raster path for world triangles.
#define SWRAST_USE_FIXED_EDGE 1
