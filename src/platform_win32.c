/*
  platform_win32.c
  Win32 window/input/audio/timing glue and fullscreen handling.
*/

#include "platform_win32.h"
#include <string.h>
#include <stdlib.h>
#include <stdint.h>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <mmsystem.h>

// OGG/Vorbis decoding.
// We bundle stb_vorbis (public domain) so playback doesn't depend on system codecs.
// stb_vorbis is compiled as a separate translation unit (src/stb_vorbis.c).
extern int stb_vorbis_decode_filename(const char *filename, int *channels, int *sample_rate, short **output);

typedef struct {
    const AudioClip* clip;
    double pos;
    double step;
    float gain;
    bool looping;
    bool active;
} Voice;

enum { AUDIO_MAX_VOICES = 16, AUDIO_NUM_BUFS = 4, AUDIO_BUF_FRAMES = 2048 };

static HWAVEOUT g_wo = NULL;
static HANDLE g_audio_thread = NULL;
static HANDLE g_audio_event = NULL;
static volatile LONG g_audio_running = 0;
static int g_out_rate = 44100;
static Voice g_voices[AUDIO_MAX_VOICES];
static CRITICAL_SECTION g_voice_lock;
static bool g_voice_lock_inited = false;

static WAVEHDR g_hdr[AUDIO_NUM_BUFS];
static int16_t g_buf[AUDIO_NUM_BUFS][AUDIO_BUF_FRAMES * 2];

static void voice_clear(Voice* v){ if(v) *v = (Voice){0}; }

static bool wav_read_u32(const uint8_t* p, size_t n, size_t off, uint32_t* out){
    if(off + 4 > n) return false;
    *out = (uint32_t)p[off] | ((uint32_t)p[off+1]<<8) | ((uint32_t)p[off+2]<<16) | ((uint32_t)p[off+3]<<24);
    return true;
}
static bool wav_read_u16(const uint8_t* p, size_t n, size_t off, uint16_t* out){
    if(off + 2 > n) return false;
    *out = (uint16_t)p[off] | ((uint16_t)p[off+1]<<8);
    return true;
}

static inline float soft_clip(float x){

    float ax = (x < 0.0f) ? -x : x;
    return x / (1.0f + ax);
}

static void mix_block(int16_t* dst, int frames){

    for(int i=0;i<frames*2;++i) dst[i] = 0;

    EnterCriticalSection(&g_voice_lock);
    for(int f=0; f<frames; ++f){
        float L = 0.0f;
        float R = 0.0f;
        for(int vi=0; vi<AUDIO_MAX_VOICES; ++vi){
            Voice* v = &g_voices[vi];
            if(!v->active || !v->clip || !v->clip->samples || v->clip->frame_count==0) continue;

            const AudioClip* c = v->clip;

            double p = v->pos;
            uint32_t i0 = (uint32_t)p;
            double frac = p - (double)i0;
            if(i0 >= c->frame_count){
                if(v->looping){
                    v->pos = 0.0;
                    p = 0.0;
                    i0 = 0;
                    frac = 0.0;
                }else{
                    v->active = false;
                    continue;
                }
            }
            uint32_t i1 = i0 + 1;
            if(i1 >= c->frame_count){
                if(v->looping) i1 = 0;
                else i1 = i0;
            }

            float s0L=0, s0R=0, s1L=0, s1R=0;
            if(c->channels == 1){
                int16_t a0 = c->samples[i0];
                int16_t a1 = c->samples[i1];
                float fa0 = (float)a0 / 32768.0f;
                float fa1 = (float)a1 / 32768.0f;
                s0L = s0R = fa0;
                s1L = s1R = fa1;
            }else{
                const int16_t* s = c->samples;
                int16_t a0L = s[i0*2 + 0];
                int16_t a0R = s[i0*2 + 1];
                int16_t a1L = s[i1*2 + 0];
                int16_t a1R = s[i1*2 + 1];
                s0L = (float)a0L / 32768.0f;
                s0R = (float)a0R / 32768.0f;
                s1L = (float)a1L / 32768.0f;
                s1R = (float)a1R / 32768.0f;
            }

            float sL = s0L + (s1L - s0L) * (float)frac;
            float sR = s0R + (s1R - s0R) * (float)frac;
            L += sL * v->gain;
            R += sR * v->gain;

            v->pos += v->step;
            if(v->looping && v->pos >= (double)c->frame_count) v->pos -= (double)c->frame_count;
        }

        L = soft_clip(L);
        R = soft_clip(R);

        int16_t oL = (int16_t)(L * 32767.0f);
        int16_t oR = (int16_t)(R * 32767.0f);
        dst[f*2 + 0] = oL;
        dst[f*2 + 1] = oR;
    }
    LeaveCriticalSection(&g_voice_lock);
}

static DWORD WINAPI audio_thread_proc(LPVOID param){
    (void)param;

    const DWORD bytes = (DWORD)(AUDIO_BUF_FRAMES * 2 * sizeof(int16_t));

    for(int i=0;i<AUDIO_NUM_BUFS;i++){
        mix_block(g_buf[i], AUDIO_BUF_FRAMES);
        g_hdr[i].dwBufferLength = bytes;
        g_hdr[i].dwFlags &= ~WHDR_DONE;
        waveOutWrite(g_wo, &g_hdr[i], sizeof(WAVEHDR));
    }

    while(InterlockedCompareExchange(&g_audio_running, 0, 0)){
        if(!g_audio_event) break;
        WaitForSingleObject(g_audio_event, INFINITE);
        if(!InterlockedCompareExchange(&g_audio_running, 0, 0)) break;

        for(int i=0;i<AUDIO_NUM_BUFS;i++){
            WAVEHDR* h = &g_hdr[i];
            if(h->dwFlags & WHDR_DONE){

                h->dwFlags &= ~WHDR_DONE;
                mix_block((int16_t*)h->lpData, AUDIO_BUF_FRAMES);
                waveOutWrite(g_wo, h, sizeof(WAVEHDR));
            }
        }
    }
    return 0;
}

static void CALLBACK waveout_cb(HWAVEOUT hwo, UINT msg, DWORD_PTR inst, DWORD_PTR p1, DWORD_PTR p2){
    (void)hwo; (void)inst; (void)p1; (void)p2;
    if(msg == WOM_DONE && g_audio_event){
        SetEvent(g_audio_event);
    }
}

bool platform_audio_init(int out_sample_rate){
    if(g_wo) return true;
    if(out_sample_rate <= 0) out_sample_rate = 44100;
    g_out_rate = out_sample_rate;

    if(!g_voice_lock_inited){
        InitializeCriticalSection(&g_voice_lock);
        g_voice_lock_inited = true;
    }
    for(int i=0;i<AUDIO_MAX_VOICES;++i) voice_clear(&g_voices[i]);

    g_audio_event = CreateEventA(NULL, FALSE, FALSE, NULL);
    if(!g_audio_event) return false;

    WAVEFORMATEX wfx;
    ZeroMemory(&wfx, sizeof(wfx));
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 2;
    wfx.nSamplesPerSec = (DWORD)g_out_rate;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = (wfx.wBitsPerSample/8) * wfx.nChannels;
    wfx.nAvgBytesPerSec = wfx.nSamplesPerSec * wfx.nBlockAlign;

    MMRESULT r = waveOutOpen(&g_wo, WAVE_MAPPER, &wfx, (DWORD_PTR)waveout_cb, 0, CALLBACK_FUNCTION);
    if(r != MMSYSERR_NOERROR){
        CloseHandle(g_audio_event); g_audio_event = NULL;
        g_wo = NULL;
        return false;
    }

    ZeroMemory(g_hdr, sizeof(g_hdr));
    for(int i=0;i<AUDIO_NUM_BUFS;i++){
        g_hdr[i].lpData = (LPSTR)g_buf[i];
        g_hdr[i].dwBufferLength = (DWORD)(AUDIO_BUF_FRAMES * 2 * sizeof(int16_t));
        g_hdr[i].dwFlags = 0;
        g_hdr[i].dwLoops = 0;
        waveOutPrepareHeader(g_wo, &g_hdr[i], sizeof(WAVEHDR));
    }

    InterlockedExchange(&g_audio_running, 1);
    g_audio_thread = CreateThread(NULL, 0, audio_thread_proc, NULL, 0, NULL);
    if(!g_audio_thread){
        InterlockedExchange(&g_audio_running, 0);
        for(int i=0;i<AUDIO_NUM_BUFS;i++) waveOutUnprepareHeader(g_wo, &g_hdr[i], sizeof(WAVEHDR));
        waveOutClose(g_wo); g_wo = NULL;
        CloseHandle(g_audio_event); g_audio_event = NULL;
        return false;
    }

    SetThreadPriority(g_audio_thread, THREAD_PRIORITY_HIGHEST);

    return true;
}

void platform_audio_shutdown(void){
    if(!g_wo) return;
    InterlockedExchange(&g_audio_running, 0);

    if(g_audio_event) SetEvent(g_audio_event);
    if(g_audio_thread){
        WaitForSingleObject(g_audio_thread, 2000);
        CloseHandle(g_audio_thread);
        g_audio_thread = NULL;
    }

    HANDLE ev = g_audio_event;
    g_audio_event = NULL;

    waveOutReset(g_wo);
    for(int i=0;i<AUDIO_NUM_BUFS;i++){
        if(g_hdr[i].dwFlags & WHDR_PREPARED){
            waveOutUnprepareHeader(g_wo, &g_hdr[i], sizeof(WAVEHDR));
        }
    }

    waveOutClose(g_wo);
    g_wo = NULL;

    if(ev){ CloseHandle(ev); }
}

bool platform_audio_load_wav(AudioClip* out, const char* fullpath){
    if(!out) return false;
    *out = (AudioClip){0};
    if(!fullpath || !fullpath[0]) return false;

    HANDLE f = CreateFileA(fullpath, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if(f == INVALID_HANDLE_VALUE) return false;
    DWORD size = GetFileSize(f, NULL);
    if(size < 44){ CloseHandle(f); return false; }

    uint8_t* buf = (uint8_t*)malloc(size);
    if(!buf){ CloseHandle(f); return false; }
    DWORD got = 0;
    if(!ReadFile(f, buf, size, &got, NULL) || got != size){ free(buf); CloseHandle(f); return false; }
    CloseHandle(f);

    if(size < 12 || memcmp(buf, "RIFF", 4) != 0 || memcmp(buf+8, "WAVE", 4) != 0){
        free(buf);
        return false;
    }

    uint16_t audio_fmt = 0;
    uint16_t channels = 0;
    uint32_t sample_rate = 0;
    uint16_t bits = 0;
    const uint8_t* data = NULL;
    uint32_t data_bytes = 0;

    size_t off = 12;
    while(off + 8 <= size){
        const uint8_t* chunk = buf + off;
        uint32_t csize = 0;
        if(!wav_read_u32(buf, size, off + 4, &csize)) break;
        if(off + 8 + (size_t)csize > size) break;

        if(memcmp(chunk, "fmt ", 4) == 0){
            if(csize < 16) { off += 8 + csize; continue; }
            wav_read_u16(buf, size, off + 8 + 0, &audio_fmt);
            wav_read_u16(buf, size, off + 8 + 2, &channels);
            wav_read_u32(buf, size, off + 8 + 4, &sample_rate);
            wav_read_u16(buf, size, off + 8 + 14, &bits);
        }else if(memcmp(chunk, "data", 4) == 0){
            data = buf + off + 8;
            data_bytes = csize;
        }

        off += 8 + (size_t)csize;
        if(off & 1) off++;
    }

    if(!data || data_bytes == 0 || audio_fmt != 1 || (bits != 16) || (channels != 1 && channels != 2) || sample_rate == 0){
        free(buf);
        return false;
    }

    uint32_t bytes_per_frame = (uint32_t)(channels * 2);
    uint32_t frames = data_bytes / bytes_per_frame;
    if(frames == 0){ free(buf); return false; }

    int16_t* pcm = (int16_t*)malloc((size_t)frames * (size_t)channels * sizeof(int16_t));
    if(!pcm){ free(buf); return false; }
    memcpy(pcm, data, (size_t)frames * (size_t)channels * sizeof(int16_t));

    free(buf);

    out->sample_rate = (int)sample_rate;
    out->channels = (int)channels;
    out->samples = pcm;
    out->frame_count = frames;
    return true;
}

bool platform_audio_load_ogg(AudioClip* out, const char* fullpath){
    if(!out) return false;
    *out = (AudioClip){0};
    if(!fullpath || !fullpath[0]) return false;

    int channels = 0;
    int sample_rate = 0;
    short* pcm = NULL;

    // stb_vorbis decodes Vorbis-in-Ogg into interleaved PCM16.
    // Return value is the number of samples per channel (frames).
    int frames = stb_vorbis_decode_filename(fullpath, &channels, &sample_rate, &pcm);
    if(frames <= 0 || !pcm) return false;
    if(sample_rate <= 0 || (channels != 1 && channels != 2)){
        free(pcm);
        return false;
    }

    out->sample_rate = sample_rate;
    out->channels = channels;
    out->samples = (int16_t*)pcm;
    out->frame_count = (uint32_t)frames;
    return true;
}

void platform_audio_free_clip(AudioClip* c){
    if(!c) return;
    free(c->samples);
    *c = (AudioClip){0};
}

void platform_audio_set_loop(const AudioClip* loop_clip, float gain){
    if(!g_wo) return;
    EnterCriticalSection(&g_voice_lock);

    Voice* v = &g_voices[0];
    if(!loop_clip || !loop_clip->samples){
        voice_clear(v);
    }else{
        v->clip = loop_clip;
        v->pos = 0.0;
        v->step = (double)loop_clip->sample_rate / (double)g_out_rate;
        v->gain = gain;
        v->looping = true;
        v->active = true;
    }
    LeaveCriticalSection(&g_voice_lock);
}

void platform_audio_play_sfx(const AudioClip* clip, float gain){
    if(!g_wo || !clip || !clip->samples) return;
    EnterCriticalSection(&g_voice_lock);

    int slot = -1;
    for(int i=1;i<AUDIO_MAX_VOICES;++i){
        if(!g_voices[i].active){ slot = i; break; }
    }
    if(slot < 0){

        slot = 1;
    }
    Voice* v = &g_voices[slot];
    v->clip = clip;
    v->pos = 0.0;
    v->step = (double)clip->sample_rate / (double)g_out_rate;
    v->gain = gain;
    v->looping = false;
    v->active = true;
    LeaveCriticalSection(&g_voice_lock);
}

static void cursor_set_visible(bool visible){
    if(visible){
        while(ShowCursor(TRUE) < 0) {}
    }else{
        while(ShowCursor(FALSE) >= 0) {}
    }
}

static void clip_cursor_to_client(HWND hwnd, bool clip){
    if(!clip){ ClipCursor(NULL); return; }
    RECT rc; GetClientRect(hwnd, &rc);
    POINT tl = {rc.left, rc.top};
    POINT br = {rc.right, rc.bottom};
    ClientToScreen(hwnd, &tl);
    ClientToScreen(hwnd, &br);
    RECT screen = {tl.x, tl.y, br.x, br.y};
    ClipCursor(&screen);
}

static LRESULT CALLBACK wndproc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam){
    Platform* p = (Platform*)GetWindowLongPtr(hwnd, GWLP_USERDATA);
    switch(msg){
        case WM_CREATE:
            return 0;
        case WM_SETFOCUS:
            if(p){
                p->focused = true;
                SetCapture(hwnd);
                clip_cursor_to_client(hwnd, true);
                cursor_set_visible(false);
            }
            return 0;
        case WM_KILLFOCUS:
            if(p){
                p->focused = false;
                ReleaseCapture();
                clip_cursor_to_client(hwnd, false);
                cursor_set_visible(true);
                p->mouse_dx_acc = 0;
                p->mouse_dy_acc = 0;
                memset(p->key_down, 0, sizeof(p->key_down));
            }
            return 0;
        case WM_SIZE:
            if(p){
                p->client_w = LOWORD(lParam);
                p->client_h = HIWORD(lParam);
            }
            return 0;
        case WM_CLOSE:
            if(p) p->running = false;
            DestroyWindow(hwnd);
            return 0;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        case WM_SYSKEYDOWN:

            if(wParam == VK_RETURN && (lParam & (1u<<29))){
                if(p) platform_toggle_fullscreen(p);
                return 0;
            }
            break;
        case WM_KEYDOWN:
        case WM_KEYUP:
        case WM_SYSKEYUP:
            if(p){
                bool down = (msg == WM_KEYDOWN) || (msg == WM_SYSKEYDOWN);
                p->key_down[(unsigned)wParam & 255u] = down;
            }
            break;
        case WM_CHAR:
            if(p){
                unsigned wc = (unsigned)wParam;
                if(wc == 8u){
                    p->key_backspace_pressed = true;
                    return 0;
                }
                if(wc == 13u){
                    p->key_enter_pressed = true;
                    return 0;
                }
                if(wc >= 32u && wc <= 126u){
                    if(p->text_input_len < (int)sizeof(p->text_input) - 1){
                        p->text_input[p->text_input_len++] = (char)wc;
                        p->text_input[p->text_input_len] = 0;
                    }
                    return 0;
                }
            }
            break;
        case WM_LBUTTONDOWN:
            if(p){ p->mouse_left_down = true; p->mouse_left_pressed = true; }
            return 0;
        case WM_LBUTTONUP:
            if(p){ p->mouse_left_down = false; p->mouse_left_released = true; }
            return 0;
        case WM_INPUT:
            if(p && p->focused){
                UINT size = 0;
                GetRawInputData((HRAWINPUT)lParam, RID_INPUT, NULL, &size, sizeof(RAWINPUTHEADER));
                if(size){
                    BYTE buf[256];
                    RAWINPUT* ri = (RAWINPUT*)buf;
                    if(size > sizeof(buf)){
                        BYTE* dyn = (BYTE*)malloc(size);
                        if(!dyn) break;
                        ri = (RAWINPUT*)dyn;
                        if(GetRawInputData((HRAWINPUT)lParam, RID_INPUT, ri, &size, sizeof(RAWINPUTHEADER)) == size){
                            if(ri->header.dwType == RIM_TYPEMOUSE){
                                p->mouse_dx_acc += ri->data.mouse.lLastX;
                                p->mouse_dy_acc += ri->data.mouse.lLastY;
                            }
                        }
                        free(ri);
                    }else{
                        if(GetRawInputData((HRAWINPUT)lParam, RID_INPUT, ri, &size, sizeof(RAWINPUTHEADER)) == size){
                            if(ri->header.dwType == RIM_TYPEMOUSE){
                                p->mouse_dx_acc += ri->data.mouse.lLastX;
                                p->mouse_dy_acc += ri->data.mouse.lLastY;
                            }
                        }
                    }
                }
            }
            return 0;
    }
    return DefWindowProc(hwnd, msg, wParam, lParam);
}

bool platform_get_exe_dir(char* out, int cap){
    if(!out || cap<=0) return false;
    DWORD n = GetModuleFileNameA(NULL, out, (DWORD)cap);
    if(n == 0 || n >= (DWORD)cap) return false;

    for(int i=(int)n-1; i>=0; --i){
        char c = out[i];
        if(c=='\\' || c=='/'){ out[i+1] = 0; return true; }
    }
    out[0] = 0;
    return false;
}

bool platform_init(Platform* p, int initial_w, int initial_h){
    if(!p) return false;
    memset(p, 0, sizeof(*p));
    p->hinst = GetModuleHandle(NULL);
    p->running = true;
    p->focused = false;

    LARGE_INTEGER fq; QueryPerformanceFrequency(&fq);
    p->qpc_freq = (int64_t)fq.QuadPart;
    LARGE_INTEGER c; QueryPerformanceCounter(&c);
    p->qpc_last = (int64_t)c.QuadPart;

    WNDCLASSEXA wc; memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = wndproc;
    wc.hInstance = p->hinst;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.lpszClassName = "ZZ_Win32";
    if(!RegisterClassExA(&wc)) return false;

    DWORD style = WS_OVERLAPPEDWINDOW;
    RECT rc = {0,0, initial_w, initial_h};
    AdjustWindowRect(&rc, style, FALSE);
    int w = rc.right - rc.left;
    int h = rc.bottom - rc.top;

    p->hwnd = CreateWindowExA(0, wc.lpszClassName, "abducted(alpha 1)", style,
                              CW_USEDEFAULT, CW_USEDEFAULT, w, h,
                              NULL, NULL, p->hinst, NULL);
    if(!p->hwnd) return false;
    SetWindowLongPtr(p->hwnd, GWLP_USERDATA, (LONG_PTR)p);

    ShowWindow(p->hwnd, SW_SHOW);
    UpdateWindow(p->hwnd);

    RAWINPUTDEVICE rid;
    rid.usUsagePage = 0x01;
    rid.usUsage = 0x02;
    rid.dwFlags = 0;
    rid.hwndTarget = p->hwnd;
    RegisterRawInputDevices(&rid, 1, sizeof(rid));

    RECT crc; GetClientRect(p->hwnd, &crc);
    p->client_w = crc.right - crc.left;
    p->client_h = crc.bottom - crc.top;

    return true;
}

void platform_shutdown(Platform* p){
    if(!p) return;
    if(p->display_mode_set){
        ChangeDisplaySettingsA(NULL, 0);
        p->display_mode_set = false;
    }
    if(p->hwnd){
        DestroyWindow(p->hwnd);
        p->hwnd = NULL;
    }
}

void platform_get_mouse_delta(Platform* p, float* dx, float* dy){
    if(dx) *dx = 0;
    if(dy) *dy = 0;
    if(!p) return;
    if(dx) *dx = (float)p->mouse_dx_acc;
    if(dy) *dy = (float)p->mouse_dy_acc;
    p->mouse_dx_acc = 0;
    p->mouse_dy_acc = 0;
}

void platform_text_reset(Platform* p){
    if(!p) return;
    p->text_input_len = 0;
    p->text_input[0] = 0;
    p->key_enter_pressed = false;
    p->key_backspace_pressed = false;
}

float platform_pump(Platform* p){
    if(!p) return 0.0f;
    p->mouse_left_pressed = false;
    p->mouse_left_released = false;
    platform_text_reset(p);

    MSG msg;
    while(PeekMessage(&msg, NULL, 0, 0, PM_REMOVE)){
        if(msg.message == WM_QUIT){
            p->running = false;
        }
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }

    LARGE_INTEGER c; QueryPerformanceCounter(&c);
    int64_t now = (int64_t)c.QuadPart;
    int64_t delta = now - p->qpc_last;
    p->qpc_last = now;

    float dt = (p->qpc_freq > 0) ? (float)((double)delta / (double)p->qpc_freq) : 0.016f;
    if(dt < 0) dt = 0;
    if(dt > 0.05f) dt = 0.05f;

    if(p->focused){
        clip_cursor_to_client(p->hwnd, true);
    }

    return dt;
}

void platform_present(Platform* p, const Framebuffer* fb){
    if(!p || !p->hwnd || !fb || !fb->color) return;

    HDC dc = GetDC(p->hwnd);

    BITMAPINFO bmi;
    ZeroMemory(&bmi, sizeof(bmi));
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = fb->w;
    bmi.bmiHeader.biHeight = -fb->h;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;

    int dstw = p->client_w;
    int dsth = p->client_h;

    SetStretchBltMode(dc, COLORONCOLOR);
    StretchDIBits(dc, 0,0,dstw,dsth, 0,0, fb->w, fb->h, fb->color, &bmi, DIB_RGB_COLORS, SRCCOPY);

    ReleaseDC(p->hwnd, dc);
}

bool platform_set_display_mode(Platform* p, int w, int h){
    if(!p) return false;

    DEVMODEA dm;
    ZeroMemory(&dm, sizeof(dm));
    dm.dmSize = sizeof(dm);
    dm.dmPelsWidth = (DWORD)w;
    dm.dmPelsHeight = (DWORD)h;
    dm.dmBitsPerPel = 32;
    dm.dmFields = DM_PELSWIDTH | DM_PELSHEIGHT | DM_BITSPERPEL;

    LONG r = ChangeDisplaySettingsA(&dm, CDS_FULLSCREEN);
    if(r != DISP_CHANGE_SUCCESSFUL){
        return false;
    }
    p->display_mode_set = true;
    return true;
}

void platform_toggle_fullscreen(Platform* p){
    if(!p || !p->hwnd) return;
    HWND hwnd = p->hwnd;
    if(!p->fullscreen){
        p->fullscreen = true;
        p->windowed_style = (DWORD)GetWindowLong(hwnd, GWL_STYLE);
        p->windowed_exstyle = (DWORD)GetWindowLong(hwnd, GWL_EXSTYLE);
        GetWindowRect(hwnd, &p->windowed_rect);

        MONITORINFO mi; mi.cbSize = sizeof(mi);
        HMONITOR mon = MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST);
        GetMonitorInfo(mon, &mi);

        // Switch display mode for true exclusive fullscreen.
        // Use the monitor's current resolution.
        int mw = (int)(mi.rcMonitor.right - mi.rcMonitor.left);
        int mh = (int)(mi.rcMonitor.bottom - mi.rcMonitor.top);
        (void)platform_set_display_mode(p, mw, mh);

        SetWindowLong(hwnd, GWL_STYLE, WS_POPUP | WS_VISIBLE);
        SetWindowLong(hwnd, GWL_EXSTYLE, 0);
        SetWindowPos(hwnd, HWND_TOPMOST,
                     mi.rcMonitor.left, mi.rcMonitor.top,
                     mi.rcMonitor.right - mi.rcMonitor.left,
                     mi.rcMonitor.bottom - mi.rcMonitor.top,
                     SWP_FRAMECHANGED | SWP_SHOWWINDOW);
    }else{
        p->fullscreen = false;

        // Restore display mode when leaving exclusive fullscreen.
        if(p->display_mode_set){
            ChangeDisplaySettingsA(NULL, 0);
            p->display_mode_set = false;
        }

        SetWindowLong(hwnd, GWL_STYLE, p->windowed_style);
        SetWindowLong(hwnd, GWL_EXSTYLE, p->windowed_exstyle);
        SetWindowPos(hwnd, HWND_NOTOPMOST,
                     p->windowed_rect.left, p->windowed_rect.top,
                     p->windowed_rect.right - p->windowed_rect.left,
                     p->windowed_rect.bottom - p->windowed_rect.top,
                     SWP_FRAMECHANGED | SWP_SHOWWINDOW | SWP_NOOWNERZORDER);
    }
}

void platform_play_wav(const char* fullpath){
    if(!fullpath || !fullpath[0]) return;

    PlaySoundA(fullpath, NULL, SND_FILENAME | SND_ASYNC | SND_NODEFAULT);
}
