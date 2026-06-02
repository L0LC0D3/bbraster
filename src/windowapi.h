#ifndef BBR_WINDOWAPI_H
#define BBR_WINDOWAPI_H

#include "common.h"

typedef struct Window Window;

typedef struct WindowDesc {
    const char *title;
    s32 width;
    s32 height;
} WindowDesc;

typedef struct WindowBackbuffer {
    u8 *pixels;
    s32 width;
    s32 height;
    s32 pitch_bytes;
} WindowBackbuffer;

typedef enum KeyCode {
    KEY_UNKNOWN = 0,
    KEY_ESCAPE,
    KEY_ENTER,
    KEY_SPACE,
    KEY_LEFT,
    KEY_RIGHT,
    KEY_UP,
    KEY_DOWN,
    KEY_A,
    KEY_D,
    KEY_S,
    KEY_W,
    KEY_Q,
    KEY_E,
    KEY_0,
    KEY_1,
    KEY_2,
    KEY_3,
    KEY_4,
    KEY_5,
    KEY_6,
    KEY_7,
    KEY_8,
    KEY_9,
} KeyCode;

typedef enum MouseButton {
    MOUSE_BUTTON_UNKNOWN = 0,
    MOUSE_BUTTON_LEFT,
    MOUSE_BUTTON_RIGHT,
    MOUSE_BUTTON_MIDDLE,
    MOUSE_BUTTON_X1,
    MOUSE_BUTTON_X2,
} MouseButton;

typedef enum WindowEventType {
    WINDOW_EVENT_NONE = 0,
    WINDOW_EVENT_CLOSE,
    WINDOW_EVENT_RESIZE,
    WINDOW_EVENT_KEY_DOWN,
    WINDOW_EVENT_KEY_UP,
    WINDOW_EVENT_MOUSE_MOVE,
    WINDOW_EVENT_MOUSE_BUTTON_DOWN,
    WINDOW_EVENT_MOUSE_BUTTON_UP,
    WINDOW_EVENT_MOUSE_WHEEL,
} WindowEventType;

typedef struct WindowEvent {
    WindowEventType type;
    union {
        struct {
            s32 width;
            s32 height;
        } resize;
        struct {
            KeyCode key;
        } key;
        struct {
            s32 x;
            s32 y;
        } mouse_move;
        struct {
            MouseButton button;
            s32 x;
            s32 y;
        } mouse_button;
        struct {
            s32 delta;
            s32 x;
            s32 y;
        } mouse_wheel;
    } data;
} WindowEvent;

bool window_create(Window **out_window, const WindowDesc *desc);
void window_destroy(Window *window);
void window_request_close(Window *window);
bool window_should_close(const Window *window);
bool window_poll_event(Window *window, WindowEvent *out_event);
bool window_backbuffer_begin(Window *window, WindowBackbuffer *out_backbuffer);
bool window_backbuffer_present(Window *window);
bool window_present_canvas(Window *window, const u8 *pixels, s32 width, s32 height, s32 pitch_bytes);
bool window_set_cursor_lock(Window *window, bool locked);
bool window_is_cursor_locked(const Window *window);
bool window_center_cursor(Window *window);
#define WINDOW_DEBUG_FONT_HEIGHT 12
#define WINDOW_DEBUG_TEXT_FIRST_Y 8
#define WINDOW_DEBUG_TEXT_LINE_HEIGHT 14
#define WINDOW_DEBUG_TEXT_Y(line_index) \
    (WINDOW_DEBUG_TEXT_FIRST_Y + (line_index) * WINDOW_DEBUG_TEXT_LINE_HEIGHT)

void window_debug_text_clear(Window *window);
bool window_debug_text_printf(Window *window, s32 x, s32 y, u32 color_rgb, const char *fmt, ...) BBR_ATTRIBUTE_FORMAT_PRINTF(5, 6);

#endif
