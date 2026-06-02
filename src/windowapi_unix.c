#include "windowapi.h"

#if !BBR_PLATFORM_WINDOWS && !BBR_PLATFORM_MACOS

#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>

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

#define Window X11Window
#define KeyCode X11KeyCode
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#undef KeyCode
#undef Window

struct Window {
    Display *display;
    int screen;
    XID xwindow;
    Pixmap present_pixmap;
    GC present_gc;
    Atom wm_delete_window;
    s32 client_width;
    s32 client_height;
    u8 *backbuffer_pixels;
    s32 backbuffer_width;
    s32 backbuffer_height;
    s32 backbuffer_pitch_bytes;
    bool should_close;
    WindowEvent queue[WINDOW_EVENT_QUEUE_CAPACITY];
    u32 queue_read;
    u32 queue_write;
    DebugTextEntry debug_text_entries[WINDOW_DEBUG_TEXT_CAPACITY];
    u32 debug_text_count;
    Font debug_font;
    bool debug_font_loaded;
    bool cursor_locked;
};

static bool push_event(Window *window, const WindowEvent *event);
static bool poll_messages(Window *window);
static KeyCode map_key_code(KeySym sym);
static MouseButton map_mouse_button(u32 button);
static bool ensure_backbuffer(Window *window, s32 width, s32 height);
static unsigned long x11_color_from_rgb(Window *window, u32 color_rgb);
static bool ensure_present_target(Window *window);

static bool push_event(Window *window, const WindowEvent *event) {
    const u32 next = (window->queue_write + 1u) % WINDOW_EVENT_QUEUE_CAPACITY;
    if (next == window->queue_read) {
        return false;
    }
    window->queue[window->queue_write] = *event;
    window->queue_write = next;
    return true;
}

static KeyCode map_key_code(KeySym sym) {
    switch (sym) {
    case XK_Escape:
        return KEY_ESCAPE;
    case XK_Return:
    case XK_KP_Enter:
        return KEY_ENTER;
    case XK_space:
        return KEY_SPACE;
    case XK_Left:
        return KEY_LEFT;
    case XK_Right:
        return KEY_RIGHT;
    case XK_Up:
        return KEY_UP;
    case XK_Down:
        return KEY_DOWN;
    case XK_a:
    case XK_A:
        return KEY_A;
    case XK_d:
    case XK_D:
        return KEY_D;
    case XK_s:
    case XK_S:
        return KEY_S;
    case XK_w:
    case XK_W:
        return KEY_W;
    case XK_q:
    case XK_Q:
        return KEY_Q;
    case XK_e:
    case XK_E:
        return KEY_E;
    case XK_0:
    case XK_KP_0:
        return KEY_0;
    case XK_1:
    case XK_KP_1:
        return KEY_1;
    case XK_2:
    case XK_KP_2:
        return KEY_2;
    case XK_3:
    case XK_KP_3:
        return KEY_3;
    case XK_4:
    case XK_KP_4:
        return KEY_4;
    case XK_5:
    case XK_KP_5:
        return KEY_5;
    case XK_6:
    case XK_KP_6:
        return KEY_6;
    case XK_7:
    case XK_KP_7:
        return KEY_7;
    case XK_8:
    case XK_KP_8:
        return KEY_8;
    case XK_9:
    case XK_KP_9:
        return KEY_9;
    default:
        return KEY_UNKNOWN;
    }
}

static MouseButton map_mouse_button(u32 button) {
    switch (button) {
    case Button1:
        return MOUSE_BUTTON_LEFT;
    case Button2:
        return MOUSE_BUTTON_MIDDLE;
    case Button3:
        return MOUSE_BUTTON_RIGHT;
    case 8:
        return MOUSE_BUTTON_X1;
    case 9:
        return MOUSE_BUTTON_X2;
    default:
        return MOUSE_BUTTON_UNKNOWN;
    }
}

static bool poll_messages(Window *window) {
    while (XPending(window->display) > 0) {
        XEvent xevent;
        XNextEvent(window->display, &xevent);

        switch (xevent.type) {
        case ClientMessage:
            if ((Atom)xevent.xclient.data.l[0] == window->wm_delete_window) {
                WindowEvent event = {0};
                event.type = WINDOW_EVENT_CLOSE;
                window->should_close = true;
                push_event(window, &event);
            }
            break;
        case ConfigureNotify: {
            const s32 width = (s32)xevent.xconfigure.width;
            const s32 height = (s32)xevent.xconfigure.height;
            if (window->client_width == width && window->client_height == height) {
                break;
            }
            window->client_width = width;
            window->client_height = height;
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_RESIZE;
            event.data.resize.width = width;
            event.data.resize.height = height;
            push_event(window, &event);
            break;
        }
        case KeyPress:
        case KeyRelease: {
            KeySym sym = XLookupKeysym(&xevent.xkey, 0);
            WindowEvent event = {0};
            event.type = (xevent.type == KeyPress) ? WINDOW_EVENT_KEY_DOWN : WINDOW_EVENT_KEY_UP;
            event.data.key.key = map_key_code(sym);
            push_event(window, &event);
            break;
        }
        case MotionNotify: {
            WindowEvent event = {0};
            event.type = WINDOW_EVENT_MOUSE_MOVE;
            event.data.mouse_move.x = (s32)xevent.xmotion.x;
            event.data.mouse_move.y = (s32)xevent.xmotion.y;
            push_event(window, &event);
            break;
        }
        case ButtonPress:
        case ButtonRelease: {
            const u32 button = (u32)xevent.xbutton.button;
            if (button == Button4 || button == Button5) {
                if (xevent.type == ButtonPress) {
                    WindowEvent event = {0};
                    event.type = WINDOW_EVENT_MOUSE_WHEEL;
                    event.data.mouse_wheel.delta = (button == Button4) ? 120 : -120;
                    event.data.mouse_wheel.x = (s32)xevent.xbutton.x;
                    event.data.mouse_wheel.y = (s32)xevent.xbutton.y;
                    push_event(window, &event);
                }
            } else {
                WindowEvent event = {0};
                event.type = (xevent.type == ButtonPress) ? WINDOW_EVENT_MOUSE_BUTTON_DOWN : WINDOW_EVENT_MOUSE_BUTTON_UP;
                event.data.mouse_button.button = map_mouse_button(button);
                event.data.mouse_button.x = (s32)xevent.xbutton.x;
                event.data.mouse_button.y = (s32)xevent.xbutton.y;
                push_event(window, &event);
            }
            break;
        }
        case DestroyNotify:
            window->should_close = true;
            break;
        default:
            break;
        }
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

    free(window->backbuffer_pixels);
    window->backbuffer_pixels = NULL;

    const s32 pitch = width * 4;
    const size_t size_bytes = (size_t)pitch * (size_t)height;
    u8 *pixels = (u8 *)calloc(1u, size_bytes);
    if (pixels == NULL) {
        window->backbuffer_width = 0;
        window->backbuffer_height = 0;
        window->backbuffer_pitch_bytes = 0;
        return false;
    }

    window->backbuffer_pixels = pixels;
    window->backbuffer_width = width;
    window->backbuffer_height = height;
    window->backbuffer_pitch_bytes = pitch;
    if (window->present_pixmap != 0) {
        XFreePixmap(window->display, window->present_pixmap);
        window->present_pixmap = 0;
    }
    return true;
}

static unsigned long x11_color_from_rgb(Window *window, u32 color_rgb) {
    BBR_UNUSED(window);
    return (unsigned long)(color_rgb & 0x00ffffffu);
}

static bool ensure_present_target(Window *window) {
    if (window->present_gc == NULL) {
        window->present_gc = XCreateGC(window->display, window->xwindow, 0u, NULL);
        if (window->present_gc == NULL) {
            return false;
        }
    }

    if (window->present_pixmap != 0 &&
        window->backbuffer_width > 0 &&
        window->backbuffer_height > 0) {
        return true;
    }

    if (window->present_pixmap != 0) {
        XFreePixmap(window->display, window->present_pixmap);
        window->present_pixmap = 0;
    }

    window->present_pixmap = XCreatePixmap(window->display,
                                           window->xwindow,
                                           (unsigned int)window->backbuffer_width,
                                           (unsigned int)window->backbuffer_height,
                                           (unsigned int)DefaultDepth(window->display, window->screen));
    return window->present_pixmap != 0;
}

bool window_create(Window **out_window, const WindowDesc *desc) {
    if (out_window == NULL || desc == NULL || desc->width <= 0 || desc->height <= 0) {
        return false;
    }
    *out_window = NULL;

    Display *display = XOpenDisplay(NULL);
    if (display == NULL) {
        return false;
    }

    Window *window = (Window *)calloc(1u, sizeof(*window));
    if (window == NULL) {
        XCloseDisplay(display);
        return false;
    }

    window->display = display;
    window->screen = DefaultScreen(display);
    window->client_width = desc->width;
    window->client_height = desc->height;

    const unsigned long black = BlackPixel(display, window->screen);
    const unsigned long white = WhitePixel(display, window->screen);
    window->xwindow = XCreateSimpleWindow(
        display,
        RootWindow(display, window->screen),
        0,
        0,
        (unsigned int)desc->width,
        (unsigned int)desc->height,
        0u,
        black,
        white);
    if (window->xwindow == 0) {
        XCloseDisplay(display);
        free(window);
        return false;
    }

    long mask = ExposureMask | StructureNotifyMask | KeyPressMask | KeyReleaseMask |
                PointerMotionMask | ButtonPressMask | ButtonReleaseMask;
    XSelectInput(display, window->xwindow, mask);

    if (desc->title != NULL && desc->title[0] != '\0') {
        XStoreName(display, window->xwindow, desc->title);
    } else {
        XStoreName(display, window->xwindow, "bbraster");
    }

    window->wm_delete_window = XInternAtom(display, "WM_DELETE_WINDOW", False);
    if (window->wm_delete_window != None) {
        XSetWMProtocols(display, window->xwindow, &window->wm_delete_window, 1);
    }

    XMapWindow(display, window->xwindow);
    XFlush(display);

    window->debug_font = XLoadFont(display, "6x10");
    window->debug_font_loaded = (window->debug_font != None);
    if (!window->debug_font_loaded) {
        window->debug_font = XLoadFont(display, "fixed");
        window->debug_font_loaded = (window->debug_font != None);
    }

    *out_window = window;
    return true;
}

void window_destroy(Window *window) {
    if (window == NULL) {
        return;
    }
    (void)window_set_cursor_lock(window, false);

    if (window->display != NULL) {
        if (window->present_pixmap != 0) {
            XFreePixmap(window->display, window->present_pixmap);
            window->present_pixmap = 0;
        }
        if (window->present_gc != NULL) {
            XFreeGC(window->display, window->present_gc);
            window->present_gc = NULL;
        }
        if (window->debug_font_loaded) {
            XUnloadFont(window->display, window->debug_font);
            window->debug_font_loaded = false;
        }
        if (window->xwindow != 0) {
            XDestroyWindow(window->display, window->xwindow);
            window->xwindow = 0;
        }
        XCloseDisplay(window->display);
        window->display = NULL;
    }
    free(window->backbuffer_pixels);
    window->backbuffer_pixels = NULL;

    free(window);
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
    if (window == NULL || out_backbuffer == NULL || window->display == NULL || window->xwindow == 0) {
        return false;
    }

    if (window->client_width <= 0 || window->client_height <= 0) {
        return false;
    }
    if (!ensure_backbuffer(window, window->client_width, window->client_height)) {
        return false;
    }

    out_backbuffer->pixels = window->backbuffer_pixels;
    out_backbuffer->width = window->backbuffer_width;
    out_backbuffer->height = window->backbuffer_height;
    out_backbuffer->pitch_bytes = window->backbuffer_pitch_bytes;
    return true;
}

bool window_backbuffer_present(Window *window) {
    if (window == NULL || window->display == NULL || window->xwindow == 0 || window->backbuffer_pixels == NULL) {
        return false;
    }

    XImage image = {0};
    image.width = window->backbuffer_width;
    image.height = window->backbuffer_height;
    image.format = ZPixmap;
    image.data = (char *)window->backbuffer_pixels;
    image.byte_order = LSBFirst;
    image.bitmap_unit = 32;
    image.bitmap_bit_order = LSBFirst;
    image.bitmap_pad = 32;
    image.depth = 24;
    image.bits_per_pixel = 32;
    image.bytes_per_line = window->backbuffer_pitch_bytes;
    image.red_mask = 0x00ff0000u;
    image.green_mask = 0x0000ff00u;
    image.blue_mask = 0x000000ffu;
    image.xoffset = 0;
    image.obdata = NULL;
    if (XInitImage(&image) == 0) {
        return false;
    }
    if (!ensure_present_target(window)) {
        return false;
    }

    GC gc = window->present_gc;
    XPutImage(window->display,
              window->present_pixmap,
              gc,
              &image,
              0,
              0,
              0,
              0,
              (unsigned int)window->backbuffer_width,
              (unsigned int)window->backbuffer_height);

    if (window->debug_font_loaded) {
        XSetFont(window->display, gc, window->debug_font);
    }
    for (u32 i = 0; i < window->debug_text_count; ++i) {
        const DebugTextEntry *entry = &window->debug_text_entries[i];
        const unsigned long color_pixel = x11_color_from_rgb(window, entry->color_rgb);
        XSetForeground(window->display, gc, color_pixel);
        XDrawString(window->display,
                    window->present_pixmap,
                    gc,
                    entry->x,
                    entry->y,
                    entry->text,
                    entry->text_len);
    }
    window->debug_text_count = 0;

    XCopyArea(window->display,
              window->present_pixmap,
              window->xwindow,
              gc,
              0,
              0,
              (unsigned int)window->backbuffer_width,
              (unsigned int)window->backbuffer_height,
              0,
              0);

    XFlush(window->display);
    return true;
}

bool window_present_canvas(Window *window, const u8 *pixels, s32 width, s32 height, s32 pitch_bytes) {
    if (window == NULL || pixels == NULL || width <= 0 || height <= 0 || pitch_bytes <= 0) {
        return false;
    }
    WindowBackbuffer backbuffer;
    if (!window_backbuffer_begin(window, &backbuffer)) {
        return false;
    }

    for (s32 y = 0; y < backbuffer.height; ++y) {
        const s32 src_y = (s32)(((s64)y * (s64)height) / (s64)backbuffer.height);
        u8 *dst_row = backbuffer.pixels + (size_t)y * (size_t)backbuffer.pitch_bytes;
        u32 *dst = (u32 *)dst_row;
        const u8 *src_row = pixels + (size_t)src_y * (size_t)pitch_bytes;
        const u32 *src = (const u32 *)src_row;
        for (s32 x = 0; x < backbuffer.width; ++x) {
            const s32 src_x = (s32)(((s64)x * (s64)width) / (s64)backbuffer.width);
            dst[x] = src[src_x];
        }
    }
    return window_backbuffer_present(window);
}

bool window_set_cursor_lock(Window *window, bool locked) {
    if (window == NULL || window->display == NULL || window->xwindow == 0) {
        return false;
    }
    if (window->cursor_locked == locked) {
        return true;
    }
    if (locked) {
        const int grab = XGrabPointer(window->display,
                                      window->xwindow,
                                      True,
                                      PointerMotionMask | ButtonPressMask | ButtonReleaseMask,
                                      GrabModeAsync,
                                      GrabModeAsync,
                                      window->xwindow,
                                      None,
                                      CurrentTime);
        if (grab != GrabSuccess) {
            return false;
        }
        window->cursor_locked = true;
    } else {
        XUngrabPointer(window->display, CurrentTime);
        window->cursor_locked = false;
    }
    XFlush(window->display);
    return true;
}

bool window_is_cursor_locked(const Window *window) {
    if (window == NULL) {
        return false;
    }
    return window->cursor_locked;
}

bool window_center_cursor(Window *window) {
    if (window == NULL || window->display == NULL || window->xwindow == 0) {
        return false;
    }
    const s32 cx = window->client_width / 2;
    const s32 cy = window->client_height / 2;
    XWarpPointer(window->display, None, window->xwindow, 0, 0, 0u, 0u, cx, cy);
    XFlush(window->display);
    return true;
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

#endif
