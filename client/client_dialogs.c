#include "client_dialogs.h"
#include <string.h>

#define CID_EDIT 1001
#define CID_PROMPT 1002

typedef struct DialogState {
    const char* prompt;
    char* out_text;
    int out_text_sz;
    int numbers_only;
    int done;
    int ok;
    HWND edit;
} DialogState;

static LRESULT CALLBACK input_wndproc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam){
    DialogState* st = (DialogState*)GetWindowLongPtr(hwnd, GWLP_USERDATA);
    switch(msg){
        case WM_CREATE:{
            CREATESTRUCTA* cs = (CREATESTRUCTA*)lParam;
            st = (DialogState*)cs->lpCreateParams;
            SetWindowLongPtr(hwnd, GWLP_USERDATA, (LONG_PTR)st);
            CreateWindowA("STATIC", st->prompt, WS_CHILD | WS_VISIBLE, 12, 12, 360, 36, hwnd, (HMENU)(INT_PTR)CID_PROMPT, cs->hInstance, NULL);
            st->edit = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", "", WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL | (st->numbers_only ? ES_NUMBER : 0),
                                       12, 52, 360, 24, hwnd, (HMENU)(INT_PTR)CID_EDIT, cs->hInstance, NULL);
            CreateWindowA("BUTTON", "OK", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_DEFPUSHBUTTON, 214, 92, 76, 26, hwnd, (HMENU)(INT_PTR)IDOK, cs->hInstance, NULL);
            CreateWindowA("BUTTON", "Cancel", WS_CHILD | WS_VISIBLE | WS_TABSTOP, 296, 92, 76, 26, hwnd, (HMENU)(INT_PTR)IDCANCEL, cs->hInstance, NULL);
            SetFocus(st->edit);
            return 0;
        }
        case WM_COMMAND:
            if(LOWORD(wParam) == IDOK){
                GetWindowTextA(st->edit, st->out_text, st->out_text_sz);
                st->ok = 1;
                st->done = 1;
                DestroyWindow(hwnd);
                return 0;
            }
            if(LOWORD(wParam) == IDCANCEL){
                if(st->out_text && st->out_text_sz > 0) st->out_text[0] = 0;
                st->ok = 0;
                st->done = 1;
                DestroyWindow(hwnd);
                return 0;
            }
            break;
        case WM_CLOSE:
            if(st){ st->ok = 0; st->done = 1; if(st->out_text && st->out_text_sz > 0) st->out_text[0] = 0; }
            DestroyWindow(hwnd);
            return 0;
        case WM_DESTROY:
            return 0;
    }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

bool client_dialog_input_box(HINSTANCE hInstance, const char* title, const char* prompt, char* out_text, int out_text_sz, int numbers_only){
    WNDCLASSA wc;
    HWND hwnd;
    MSG msg;
    DialogState st;
    RECT rc = {0,0,388,132};
    if(!out_text || out_text_sz <= 0) return false;
    out_text[0] = 0;
    memset(&wc, 0, sizeof(wc));
    memset(&st, 0, sizeof(st));
    st.prompt = prompt; st.out_text = out_text; st.out_text_sz = out_text_sz; st.numbers_only = numbers_only;
    wc.lpfnWndProc = input_wndproc;
    wc.hInstance = hInstance;
    wc.lpszClassName = "KRRInputDialogClass";
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
    RegisterClassA(&wc);
    AdjustWindowRect(&rc, WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU, FALSE);
    hwnd = CreateWindowA(wc.lpszClassName, title, WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU,
                         CW_USEDEFAULT, CW_USEDEFAULT, rc.right - rc.left, rc.bottom - rc.top,
                         NULL, NULL, hInstance, &st);
    if(!hwnd) return false;
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);
    while(!st.done && GetMessage(&msg, NULL, 0, 0) > 0){
        if(!IsDialogMessage(hwnd, &msg)){
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }
    }
    return st.ok ? true : false;
}
