#pragma once
#include <stdint.h>

#define FX16_SHIFT 16
#define FX16_ONE   (1 << FX16_SHIFT)

typedef int32_t fx16;

static inline fx16 fx16_from_float(float v){
    const float scaled = v * (float)FX16_ONE;
    return (fx16)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static inline float fx16_to_float(fx16 v){
    return (float)v / (float)FX16_ONE;
}

static inline fx16 fx16_mul(fx16 a, fx16 b){
    return (fx16)(((int64_t)a * (int64_t)b) >> FX16_SHIFT);
}

static inline fx16 fx16_div(fx16 a, fx16 b){
    if(b == 0) return 0;
    return (fx16)(((int64_t)a << FX16_SHIFT) / (int64_t)b);
}

static inline fx16 fx16_abs(fx16 v){ return (v < 0) ? -v : v; }
static inline fx16 fx16_min(fx16 a, fx16 b){ return (a < b) ? a : b; }
static inline fx16 fx16_max(fx16 a, fx16 b){ return (a > b) ? a : b; }
