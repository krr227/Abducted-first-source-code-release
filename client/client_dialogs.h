#pragma once
#include <windows.h>
#include <stdbool.h>

bool client_dialog_input_box(HINSTANCE hInstance, const char* title, const char* prompt, char* out_text, int out_text_sz, int numbers_only);
