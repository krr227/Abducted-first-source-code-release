/*
  pathutil.h
  Small path helpers (exe dir / data paths).
*/

#pragma once
#include <stddef.h>
#include <stdio.h>

static inline void path_build(char* out, size_t cap, const char* exe_dir, const char* rel){
    if(!out || cap == 0) return;
    if(!exe_dir) exe_dir = "";
    if(!rel) rel = "";
    (void)snprintf(out, cap, "%s%s", exe_dir, rel);
}
