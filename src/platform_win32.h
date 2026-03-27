/*
  platform_win32.h
  Win32 window/input/audio/timing glue and fullscreen handling.
*/

#pragma once
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdbool.h>
#include <stdint.h>
#include "swrast.h"

typedef struct {
    HINSTANCE hinst;
    HWND hwnd;

    bool running;
    bool focused;

    int client_w;
    int client_h;

    int64_t qpc_freq;
    int64_t qpc_last;

    bool key_down[256];
    bool mouse_left_down;
    bool mouse_left_pressed;
    bool mouse_left_released;

    LONG mouse_dx_acc;
    LONG mouse_dy_acc;

    bool fullscreen;
    RECT windowed_rect;
    DWORD windowed_style;
    DWORD windowed_exstyle;

    bool display_mode_set;

    char text_input[64];
    int text_input_len;
    bool key_enter_pressed;
    bool key_backspace_pressed;
} Platform;
bool platform_init(Platform* p, int initial_w, int initial_h);
void platform_shutdown(Platform* p);
float platform_pump(Platform* p);
void platform_present(Platform* p, const Framebuffer* fb);

void platform_get_mouse_delta(Platform* p, float* dx, float* dy);
void platform_text_reset(Platform* p);

static inline bool platform_key(const Platform* p, int vk){ return p->key_down[(unsigned)vk & 255u]; }

void platform_toggle_fullscreen(Platform* p);

bool platform_set_display_mode(Platform* p, int w, int h);

bool platform_get_exe_dir(char* out, int cap);

void platform_play_wav(const char* fullpath);

typedef struct {
    int sample_rate;
    int channels;
    int16_t* samples;
    uint32_t frame_count;
} AudioClip;

bool platform_audio_init(int out_sample_rate);
void platform_audio_shutdown(void);

bool platform_audio_load_wav(AudioClip* out, const char* fullpath);

bool platform_audio_load_ogg(AudioClip* out, const char* fullpath);

void platform_audio_free_clip(AudioClip* c);

static inline void platform_audio_free(AudioClip* c){ platform_audio_free_clip(c); }

void platform_audio_set_loop(const AudioClip* loop_clip, float gain);
void platform_audio_play_sfx(const AudioClip* clip, float gain);
