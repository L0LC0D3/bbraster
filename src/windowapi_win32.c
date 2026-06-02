#include "windowapi.h"

#if BBR_PLATFORM_WINDOWS
#if BBR_COMPILER_MSVC
#pragma comment(lib, "user32.lib")
#pragma comment(lib, "gdi32.lib")
#endif

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <windowsx.h>

enum {
    WINDOW_EVENT_QUEUE_CAPACITY = 256,
    WINDOW_DEBUG_TEXT_CAPACITY = 256,
    WINDOW_DEBUG_TEXT_MAX_CHARS = 255
};

typedef struct DebugTextEntry {
    s32 x;
    s32 y;
    u32 color_rgb;
    int text_len;
    char text[WINDOW_DEBUG_TEXT_MAX_CHARS + 1];
} DebugTextEntry;

struct Window {
    HWND hwnd;
    HDC window_dc;
    bool should_close;
    void *backbuffer_pixels;
    HDC backbuffer_dc;
    HBITMAP backbuffer_bitmap;
    HGDIOBJ backbuffer_old_object;
    s32 backbuffer_width;
    s32 backbuffer_height;
    s32 backbuffer_pitch_bytes;
    BITMAPINFO backbuffer_info;
    WindowEvent queue[WINDOW_EVENT_QUEUE_CAPACITY];
    u32 queue_read;
    u32 queue_write;
    DebugTextEntry debug_text_entries[WINDOW_DEBUG_TEXT_CAPACITY];
    u32 debug_text_count;
    HFONT debug_font;
    bool cursor_locked;
    bool cursor_hidden;
};

static const wchar_t *window_class_name(void);
static LRESULT CALLBACK window_proc(HWND hwnd, UINT message, WPARAM wparam, LPARAM lparam);
static bool window_register_class(void);
static KeyCode map_key_code(WPARAM key);
static MouseButton map_mouse_button(UINT message, WPARAM wparam);
static bool push_event(Window *window, const WindowEvent *event);
static bool poll_messages(Window *window);
static bool utf8_to_wide(const char *src, wchar_t *dst, int dst_count);
static bool ensure_backbuffer(Window *window, s32 width, s32 height);
static COLORREF colorref_from_rgb(u32 color_rgb);
static void cursor_hide(Window *window);
static void cursor_show(Window *window);
static bool cursor_clip_to_client(Window *window);

static const wchar_t *window_class_name(void) {
    return L"bbraster_window_class";
}

static LRESULT CALLBACK window_proc(HWND hwnd, UINT message, WPARAM wparam, LPARAM lparam) {
    Window *window = (Window *)GetWindowLongPtrW(hwnd, GWLP_USERDATA);

    if (message == WM_NCCREATE) {
        const CREATESTRUCTW *create = (const CREATESTRUCTW *)lparam;
        window = (Window *)create->lpCreateParams;
        if (window != NULL) {
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, (LONG_PTR)window);
            window->hwnd = hwnd;
        }
    }

    if (window == NULL) {
        return DefWindowProcW(hwnd, message, wparam, lparam);
    }

    switch (message) {
        case WM_ERASEBKGND:
            return 1;
        case WM_CLOSE: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_CLOSE;
            window->should_close = true;
            push_event(window, &event);
            return 0;
        }
        case WM_SIZE: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_RESIZE;
            event.data.resize.width = (s32)(u16)LOWORD(lparam);
            event.data.resize.height = (s32)(u16)HIWORD(lparam);
            push_event(window, &event);
            if (window->cursor_locked) {
                (void)cursor_clip_to_client(window);
            }
            return 0;
        }
        case WM_MOVE:
        case WM_MOVING:
        case WM_SETFOCUS: {
            if (window->cursor_locked) {
                (void)cursor_clip_to_client(window);
            }
            return 0;
        }
        case WM_KEYDOWN:
        case WM_SYSKEYDOWN: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_KEY_DOWN;
            event.data.key.key = map_key_code(wparam);
            push_event(window, &event);
            return 0;
        }
        case WM_KEYUP:
        case WM_SYSKEYUP: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_KEY_UP;
            event.data.key.key = map_key_code(wparam);
            push_event(window, &event);
            return 0;
        }
        case WM_MOUSEMOVE: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_MOUSE_MOVE;
            event.data.mouse_move.x = (s32)(short)LOWORD(lparam);
            event.data.mouse_move.y = (s32)(short)HIWORD(lparam);
            push_event(window, &event);
            return 0;
        }
        case WM_LBUTTONDOWN:
        case WM_RBUTTONDOWN:
        case WM_MBUTTONDOWN:
        case WM_XBUTTONDOWN: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_MOUSE_BUTTON_DOWN;
            event.data.mouse_button.button = map_mouse_button(message, wparam);
            event.data.mouse_button.x = (s32)(short)LOWORD(lparam);
            event.data.mouse_button.y = (s32)(short)HIWORD(lparam);
            push_event(window, &event);
            return 0;
        }
        case WM_LBUTTONUP:
        case WM_RBUTTONUP:
        case WM_MBUTTONUP:
        case WM_XBUTTONUP: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_MOUSE_BUTTON_UP;
            event.data.mouse_button.button = map_mouse_button(message, wparam);
            event.data.mouse_button.x = (s32)(short)LOWORD(lparam);
            event.data.mouse_button.y = (s32)(short)HIWORD(lparam);
            push_event(window, &event);
            return 0;
        }
        case WM_MOUSEWHEEL: {
            POINT point = {0};
            point.x = GET_X_LPARAM(lparam);
            point.y = GET_Y_LPARAM(lparam);
            ScreenToClient(hwnd, &point);

            WindowEvent event = {0};
            event.type = WINDOW_EVENT_MOUSE_WHEEL;
            event.data.mouse_wheel.delta = (s32)GET_WHEEL_DELTA_WPARAM(wparam);
            event.data.mouse_wheel.x = (s32)point.x;
            event.data.mouse_wheel.y = (s32)point.y;
            push_event(window, &event);
            return 0;
        }
        case WM_DESTROY:
            window->should_close = true;
            return 0;
        default:
            break;
    }

    return DefWindowProcW(hwnd, message, wparam, lparam);
}

static bool window_register_class(void) {
    static bool initialized = false;
    static bool ok = false;
    if (initialized) {
        return ok;
    }
    initialized = true;

    WNDCLASSEXW wc = {0};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = window_proc;
    wc.hInstance = GetModuleHandleW(NULL);
    wc.lpszClassName = window_class_name();
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.style = CS_HREDRAW | CS_VREDRAW;

    ATOM atom = RegisterClassExW(&wc);
    if (atom == 0) {
        DWORD err = GetLastError();
        if (err == ERROR_CLASS_ALREADY_EXISTS) {
            ok = true;
            return ok;
        }
        ok = false;
        return ok;
    }
    ok = true;
    return ok;
}

static KeyCode map_key_code(WPARAM key) {
    switch (key) {
    case VK_ESCAPE:
        return KEY_ESCAPE;
    case VK_RETURN:
        return KEY_ENTER;
    case VK_SPACE:
        return KEY_SPACE;
    case VK_LEFT:
        return KEY_LEFT;
    case VK_RIGHT:
        return KEY_RIGHT;
    case VK_UP:
        return KEY_UP;
    case VK_DOWN:
        return KEY_DOWN;
    case 'A':
        return KEY_A;
    case 'D':
        return KEY_D;
    case 'S':
        return KEY_S;
    case 'W':
        return KEY_W;
    case 'Q':
        return KEY_Q;
    case 'E':
        return KEY_E;
    case '0':
        return KEY_0;
    case '1':
        return KEY_1;
    case '2':
        return KEY_2;
    case '3':
        return KEY_3;
    case '4':
        return KEY_4;
    case '5':
        return KEY_5;
    case '6':
        return KEY_6;
    case '7':
        return KEY_7;
    case '8':
        return KEY_8;
    case '9':
        return KEY_9;
    default:
        return KEY_UNKNOWN;
    }
}

static MouseButton map_mouse_button(UINT message, WPARAM wparam) {
    switch (message) {
    case WM_LBUTTONDOWN:
    case WM_LBUTTONUP:
        return MOUSE_BUTTON_LEFT;
    case WM_RBUTTONDOWN:
    case WM_RBUTTONUP:
        return MOUSE_BUTTON_RIGHT;
    case WM_MBUTTONDOWN:
    case WM_MBUTTONUP:
        return MOUSE_BUTTON_MIDDLE;
    case WM_XBUTTONDOWN:
    case WM_XBUTTONUP:
        return (HIWORD(wparam) == XBUTTON1) ? MOUSE_BUTTON_X1 : MOUSE_BUTTON_X2;
    default:
        return MOUSE_BUTTON_UNKNOWN;
    }
}

static bool push_event(Window *window, const WindowEvent *event) {
    const u32 next = (window->queue_write + 1u) % WINDOW_EVENT_QUEUE_CAPACITY;
    if (next == window->queue_read) {
        return false;
    }
    window->queue[window->queue_write] = *event;
    window->queue_write = next;
    return true;
}

static bool poll_messages(Window *window) {
    BBR_UNUSED(window);
    MSG msg;
    while (PeekMessageW(&msg, NULL, 0u, 0u, PM_REMOVE) != 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return true;
}

static bool utf8_to_wide(const char *src, wchar_t *dst, int dst_count) {
    BBR_ASSERT(dst_count > 0);
    if (src == NULL) {
        dst[0] = L'\0';
        return true;
    }

    int chars = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, src, -1, dst, dst_count);
    if (chars == 0) {
        dst[0] = L'\0';
        return false;
    }
    return true;
}

static bool ensure_backbuffer(Window *window, s32 width, s32 height) {
    if (width <= 0 || height <= 0) {
        return false;
    }
    if (window->backbuffer_pixels != NULL &&
        window->backbuffer_width == width &&
        window->backbuffer_height == height) {
        return true;
    }

    if (window->backbuffer_dc == NULL) {
        window->backbuffer_dc = CreateCompatibleDC(NULL);
        if (window->backbuffer_dc == NULL) {
            return false;
        }
    }

    if (window->backbuffer_bitmap != NULL) {
        SelectObject(window->backbuffer_dc, window->backbuffer_old_object);
        DeleteObject(window->backbuffer_bitmap);
        window->backbuffer_bitmap = NULL;
        window->backbuffer_old_object = NULL;
        window->backbuffer_pixels = NULL;
    }

    ZeroMemory(&window->backbuffer_info, sizeof(window->backbuffer_info));
    window->backbuffer_info.bmiHeader.biSize = sizeof(window->backbuffer_info.bmiHeader);
    window->backbuffer_info.bmiHeader.biWidth = width;
    window->backbuffer_info.bmiHeader.biHeight = -height;
    window->backbuffer_info.bmiHeader.biPlanes = 1;
    window->backbuffer_info.bmiHeader.biBitCount = 32;
    window->backbuffer_info.bmiHeader.biCompression = BI_RGB;

    void *pixels = NULL;
    HBITMAP bitmap = CreateDIBSection(window->backbuffer_dc,
                                      &window->backbuffer_info,
                                      DIB_RGB_COLORS,
                                      &pixels,
                                      NULL,
                                      0);
    if (bitmap == NULL || pixels == NULL) {
        if (bitmap != NULL) {
            DeleteObject(bitmap);
        }
        window->backbuffer_width = 0;
        window->backbuffer_height = 0;
        window->backbuffer_pitch_bytes = 0;
        return false;
    }

    HGDIOBJ old_object = SelectObject(window->backbuffer_dc, bitmap);
    if (old_object == NULL || old_object == HGDI_ERROR) {
        DeleteObject(bitmap);
        window->backbuffer_width = 0;
        window->backbuffer_height = 0;
        window->backbuffer_pitch_bytes = 0;
        window->backbuffer_pixels = NULL;
        return false;
    }

    window->backbuffer_pixels = pixels;
    window->backbuffer_bitmap = bitmap;
    window->backbuffer_old_object = old_object;
    window->backbuffer_width = width;
    window->backbuffer_height = height;
    window->backbuffer_pitch_bytes = width * 4;
    return true;
}

static COLORREF colorref_from_rgb(u32 color_rgb) {
    const u8 r = (u8)((color_rgb >> 16) & 0xffu);
    const u8 g = (u8)((color_rgb >> 8) & 0xffu);
    const u8 b = (u8)(color_rgb & 0xffu);
    return RGB(r, g, b);
}

static void cursor_hide(Window *window) {
    if (window == NULL || window->cursor_hidden) {
        return;
    }
    while (ShowCursor(FALSE) >= 0) {
    }
    window->cursor_hidden = true;
}

static void cursor_show(Window *window) {
    if (window == NULL || !window->cursor_hidden) {
        return;
    }
    while (ShowCursor(TRUE) < 0) {
    }
    window->cursor_hidden = false;
}

static bool cursor_clip_to_client(Window *window) {
    if (window == NULL || window->hwnd == NULL) {
        return false;
    }
    RECT rect = {0};
    if (GetClientRect(window->hwnd, &rect) == 0) {
        return false;
    }
    POINT p0 = {rect.left, rect.top};
    POINT p1 = {rect.right, rect.bottom};
    if (ClientToScreen(window->hwnd, &p0) == 0 || ClientToScreen(window->hwnd, &p1) == 0) {
        return false;
    }
    rect.left = p0.x;
    rect.top = p0.y;
    rect.right = p1.x;
    rect.bottom = p1.y;
    return ClipCursor(&rect) != 0;
}

bool window_create(Window **out_window, const WindowDesc *desc) {
    if (out_window == NULL || desc == NULL || desc->width <= 0 || desc->height <= 0) {
        return false;
    }

    *out_window = NULL;
    if (!window_register_class()) {
        return false;
    }

    Window *window = (Window *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(*window));
    if (window == NULL) {
        return false;
    }

    RECT rect = {0, 0, (LONG)desc->width, (LONG)desc->height};
    DWORD style = WS_OVERLAPPEDWINDOW;
    if (AdjustWindowRectEx(&rect, style, FALSE, 0) == 0) {
        HeapFree(GetProcessHeap(), 0, window);
        return false;
    }

    wchar_t title[256];
    if (!utf8_to_wide(desc->title, title, (int)BBR_ARRAY_COUNT(title))) {
        HeapFree(GetProcessHeap(), 0, window);
        return false;
    }

    HWND hwnd = CreateWindowExW(
        0,
        window_class_name(),
        title[0] == L'\0' ? L"bbraster" : title,
        style,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        rect.right - rect.left,
        rect.bottom - rect.top,
        NULL,
        NULL,
        GetModuleHandleW(NULL),
        window);

    if (hwnd == NULL) {
        HeapFree(GetProcessHeap(), 0, window);
        return false;
    }
    window->window_dc = GetDC(hwnd);
    if (window->window_dc == NULL) {
        DestroyWindow(hwnd);
        HeapFree(GetProcessHeap(), 0, window);
        return false;
    }

    window->debug_font = CreateFontW(-WINDOW_DEBUG_FONT_HEIGHT,
                                     0,
                                     0,
                                     0,
                                     FW_NORMAL,
                                     FALSE,
                                     FALSE,
                                     FALSE,
                                     ANSI_CHARSET,
                                     OUT_DEFAULT_PRECIS,
                                     CLIP_DEFAULT_PRECIS,
                                     CLEARTYPE_QUALITY,
                                     FIXED_PITCH | FF_DONTCARE,
                                     L"Consolas");
    ShowWindow(hwnd, SW_SHOW);
    *out_window = window;
    return true;
}

void window_destroy(Window *window) {
    if (window == NULL) {
        return;
    }
    (void)window_set_cursor_lock(window, false);

    if (window->hwnd != NULL) {
        if (window->window_dc != NULL) {
            ReleaseDC(window->hwnd, window->window_dc);
            window->window_dc = NULL;
        }
        DestroyWindow(window->hwnd);
        window->hwnd = NULL;
    }
    if (window->backbuffer_pixels != NULL) {
        window->backbuffer_pixels = NULL;
    }
    if (window->backbuffer_bitmap != NULL && window->backbuffer_dc != NULL) {
        SelectObject(window->backbuffer_dc, window->backbuffer_old_object);
        DeleteObject(window->backbuffer_bitmap);
        window->backbuffer_bitmap = NULL;
        window->backbuffer_old_object = NULL;
    }
    if (window->backbuffer_dc != NULL) {
        DeleteDC(window->backbuffer_dc);
        window->backbuffer_dc = NULL;
    }
    if (window->debug_font != NULL) {
        DeleteObject(window->debug_font);
        window->debug_font = NULL;
    }
    HeapFree(GetProcessHeap(), 0, window);
}

void window_request_close(Window *window) {
    if (window == NULL) {
        return;
    }
    window->should_close = true;
}

bool window_should_close(const Window *window) {
    if (window == NULL) {
        return true;
    }
    return window->should_close;
}

bool window_poll_event(Window *window, WindowEvent *out_event) {
    if (window == NULL || out_event == NULL) {
        return false;
    }

    poll_messages(window);

    if (window->queue_read == window->queue_write) {
        return false;
    }

    *out_event = window->queue[window->queue_read];
    window->queue_read = (window->queue_read + 1u) % WINDOW_EVENT_QUEUE_CAPACITY;
    return true;
}

bool window_backbuffer_begin(Window *window, WindowBackbuffer *out_backbuffer) {
    if (window == NULL || out_backbuffer == NULL || window->hwnd == NULL) {
        return false;
    }

    RECT client_rect = {0};
    if (GetClientRect(window->hwnd, &client_rect) == 0) {
        return false;
    }

    const s32 width = (s32)(client_rect.right - client_rect.left);
    const s32 height = (s32)(client_rect.bottom - client_rect.top);
    if (!ensure_backbuffer(window, width, height)) {
        return false;
    }

    out_backbuffer->pixels = (u8 *)window->backbuffer_pixels;
    out_backbuffer->width = window->backbuffer_width;
    out_backbuffer->height = window->backbuffer_height;
    out_backbuffer->pitch_bytes = window->backbuffer_pitch_bytes;
    return true;
}

bool window_backbuffer_present(Window *window) {
    if (window == NULL || window->hwnd == NULL || window->backbuffer_pixels == NULL) {
        return false;
    }
    if (window->backbuffer_dc == NULL) {
        return false;
    }
    if (window->window_dc == NULL) {
        return false;
    }
    if (window->cursor_locked) {
        (void)cursor_clip_to_client(window);
    }

    if (window->debug_text_count > 0u) {
        const int old_bk_mode = SetBkMode(window->backbuffer_dc, TRANSPARENT);
        HFONT old_font = NULL;
        if (window->debug_font != NULL) {
            old_font = (HFONT)SelectObject(window->backbuffer_dc, window->debug_font);
        }
        u32 prev_color_rgb = 0u;
        bool has_prev_color = false;

        for (u32 i = 0; i < window->debug_text_count; ++i) {
            const DebugTextEntry *entry = &window->debug_text_entries[i];
            if (!has_prev_color || prev_color_rgb != entry->color_rgb) {
                SetTextColor(window->backbuffer_dc, colorref_from_rgb(entry->color_rgb));
                prev_color_rgb = entry->color_rgb;
                has_prev_color = true;
            }
            TextOutA(window->backbuffer_dc, entry->x, entry->y, entry->text, entry->text_len);
        }

        if (window->debug_font != NULL) {
            SelectObject(window->backbuffer_dc, old_font);
        }
        SetBkMode(window->backbuffer_dc, old_bk_mode);
    }
    window->debug_text_count = 0;

    const BOOL ok = BitBlt(window->window_dc,
                           0,
                           0,
                           window->backbuffer_width,
                           window->backbuffer_height,
                           window->backbuffer_dc,
                           0,
                           0,
                           SRCCOPY);
    return ok != 0;
}

bool window_present_canvas(Window *window, const u8 *pixels, s32 width, s32 height, s32 pitch_bytes) {
    if (window == NULL || window->hwnd == NULL || pixels == NULL || width <= 0 || height <= 0 || pitch_bytes <= 0) {
        return false;
    }
    if (window->window_dc == NULL) {
        return false;
    }
    if (window->cursor_locked) {
        (void)cursor_clip_to_client(window);
    }

    RECT rect = {0};
    if (GetClientRect(window->hwnd, &rect) == 0) {
        return false;
    }
    const s32 dst_w = (s32)(rect.right - rect.left);
    const s32 dst_h = (s32)(rect.bottom - rect.top);
    if (dst_w <= 0 || dst_h <= 0) {
        return false;
    }
    if (pitch_bytes < width * (s32)sizeof(u32)) {
        return false;
    }

    BITMAPINFO bmi = {0};
    bmi.bmiHeader.biSize = sizeof(bmi.bmiHeader);
    bmi.bmiHeader.biWidth = width;
    bmi.bmiHeader.biHeight = -height;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;
    SetStretchBltMode(window->window_dc, COLORONCOLOR);
    const int copied = StretchDIBits(window->window_dc,
                                     0,
                                     0,
                                     dst_w,
                                     dst_h,
                                     0,
                                     0,
                                     width,
                                     height,
                                     pixels,
                                     &bmi,
                                     DIB_RGB_COLORS,
                                     SRCCOPY);
    if (copied == 0 || copied == GDI_ERROR) {
        return false;
    }

    if (window->debug_text_count > 0u) {
        const int old_bk_mode = SetBkMode(window->window_dc, TRANSPARENT);
        HFONT old_font = NULL;
        if (window->debug_font != NULL) {
            old_font = (HFONT)SelectObject(window->window_dc, window->debug_font);
        }
        u32 prev_color_rgb = 0u;
        bool has_prev_color = false;
        for (u32 i = 0; i < window->debug_text_count; ++i) {
            const DebugTextEntry *entry = &window->debug_text_entries[i];
            if (!has_prev_color || prev_color_rgb != entry->color_rgb) {
                SetTextColor(window->window_dc, colorref_from_rgb(entry->color_rgb));
                prev_color_rgb = entry->color_rgb;
                has_prev_color = true;
            }
            TextOutA(window->window_dc, entry->x, entry->y, entry->text, entry->text_len);
        }
        if (window->debug_font != NULL) {
            SelectObject(window->window_dc, old_font);
        }
        SetBkMode(window->window_dc, old_bk_mode);
    }
    window->debug_text_count = 0;
    return true;
}

bool window_set_cursor_lock(Window *window, bool locked) {
    if (window == NULL || window->hwnd == NULL) {
        return false;
    }
    if (window->cursor_locked == locked) {
        return true;
    }

    if (locked) {
        if (!cursor_clip_to_client(window)) {
            return false;
        }
        SetCapture(window->hwnd);
        cursor_hide(window);
        window->cursor_locked = true;
        (void)window_center_cursor(window);
        return true;
    }

    const BOOL unclipped = ClipCursor(NULL);
    ReleaseCapture();
    cursor_show(window);
    window->cursor_locked = false;
    return unclipped != 0;
}

bool window_is_cursor_locked(const Window *window) {
    if (window == NULL) {
        return false;
    }
    return window->cursor_locked;
}

bool window_center_cursor(Window *window) {
    if (window == NULL || window->hwnd == NULL) {
        return false;
    }
    RECT rect = {0};
    if (GetClientRect(window->hwnd, &rect) == 0) {
        return false;
    }
    POINT center = {(rect.left + rect.right) / 2, (rect.top + rect.bottom) / 2};
    if (ClientToScreen(window->hwnd, &center) == 0) {
        return false;
    }
    return SetCursorPos(center.x, center.y) != 0;
}

void window_debug_text_clear(Window *window) {
    if (window == NULL) {
        return;
    }
    window->debug_text_count = 0;
}

bool window_debug_text_printf(Window *window, s32 x, s32 y, u32 color_rgb, const char *fmt, ...) {
    if (window == NULL || fmt == NULL) {
        return false;
    }
    if (window->debug_text_count >= WINDOW_DEBUG_TEXT_CAPACITY) {
        return false;
    }

    DebugTextEntry *entry = &window->debug_text_entries[window->debug_text_count];
    entry->x = x;
    entry->y = y;
    entry->color_rgb = color_rgb;

    va_list args;
    va_start(args, fmt);
    const int written = vsnprintf(entry->text, (size_t)BBR_ARRAY_COUNT(entry->text), fmt, args);
    va_end(args);
    if (written < 0) {
        entry->text[0] = '\0';
        return false;
    }
    entry->text[WINDOW_DEBUG_TEXT_MAX_CHARS] = '\0';
    entry->text_len = (written > WINDOW_DEBUG_TEXT_MAX_CHARS) ? WINDOW_DEBUG_TEXT_MAX_CHARS : written;
    window->debug_text_count += 1u;
    return true;
}

#elif !BBR_PLATFORM_LINUX && !BBR_PLATFORM_MACOS

/* Non-Windows scaffolding: portable API surface exists, backend is pending. */
bool window_create(Window **out_window, const WindowDesc *desc) {
    BBR_UNUSED(desc);
    if (out_window != NULL) {
        *out_window = NULL;
    }
    return false;
}

void window_destroy(Window *window) {
    BBR_UNUSED(window);
}

void window_request_close(Window *window) {
    BBR_UNUSED(window);
}

bool window_should_close(const Window *window) {
    BBR_UNUSED(window);
    return true;
}

bool window_poll_event(Window *window, WindowEvent *out_event) {
    BBR_UNUSED(window);
    BBR_UNUSED(out_event);
    return false;
}

bool window_backbuffer_begin(Window *window, WindowBackbuffer *out_backbuffer) {
    BBR_UNUSED(window);
    BBR_UNUSED(out_backbuffer);
    return false;
}

bool window_backbuffer_present(Window *window) {
    BBR_UNUSED(window);
    return false;
}

bool window_present_canvas(Window *window, const u8 *pixels, s32 width, s32 height, s32 pitch_bytes) {
    BBR_UNUSED(window);
    BBR_UNUSED(pixels);
    BBR_UNUSED(width);
    BBR_UNUSED(height);
    BBR_UNUSED(pitch_bytes);
    return false;
}

bool window_set_cursor_lock(Window *window, bool locked) {
    BBR_UNUSED(window);
    BBR_UNUSED(locked);
    return false;
}

bool window_is_cursor_locked(const Window *window) {
    BBR_UNUSED(window);
    return false;
}

bool window_center_cursor(Window *window) {
    BBR_UNUSED(window);
    return false;
}

void window_debug_text_clear(Window *window) {
    BBR_UNUSED(window);
}

bool window_debug_text_printf(Window *window, s32 x, s32 y, u32 color_rgb, const char *fmt, ...) {
    BBR_UNUSED(window);
    BBR_UNUSED(x);
    BBR_UNUSED(y);
    BBR_UNUSED(color_rgb);
    BBR_UNUSED(fmt);
    return false;
}

#endif
