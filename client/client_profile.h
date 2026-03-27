#pragma once
#include <stdbool.h>

bool client_profile_load_name(const char* exe_dir, char* out_name, int out_name_sz);
bool client_profile_save_name(const char* exe_dir, const char* name);
