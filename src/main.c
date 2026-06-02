#include "windowapi.h"
#include "helpers.h"

#include <stdio.h>

static void fill_checkerboard(const WindowBackbuffer *backbuffer);

int main(void) {
    Window *window = NULL;
    WindowDesc desc = {
        .title = "bbraster",
        .width = 1024,
        .height = 768,
    };

    if (!window_create(&window, &desc)) {
        fprintf(stderr, "failed to create window\n");
        return 1;
    }

    f64 frame_begin_seconds = helpers_time_now_seconds();
    f64 frame_time_avg_ms = 0.0;
    bool frame_time_avg_initialized = false;
    while (!window_should_close(window)) {
        WindowEvent event;
        while (window_poll_event(window, &event)) {
            if (event.type == WINDOW_EVENT_CLOSE) {
                window_request_close(window);
            }
            if (event.type == WINDOW_EVENT_KEY_DOWN && event.data.key.key == KEY_ESCAPE) {
                window_request_close(window);
            }
        }

        WindowBackbuffer backbuffer;
        if (window_backbuffer_begin(window, &backbuffer)) {
            const f64 frame_end_seconds = helpers_time_now_seconds();
            const f64 frame_time_ms = (frame_end_seconds - frame_begin_seconds) * 1000.0;
            frame_begin_seconds = frame_end_seconds;
            if (!frame_time_avg_initialized) {
                frame_time_avg_ms = frame_time_ms;
                frame_time_avg_initialized = true;
            } else {
                const f64 alpha = 0.005;
                frame_time_avg_ms = frame_time_avg_ms + alpha * (frame_time_ms - frame_time_avg_ms);
            }

            fill_checkerboard(&backbuffer);
            window_debug_text_clear(window);
            window_debug_text_printf(window, 8, 8, 0x00ffffffu, "ESC to quit");
            window_debug_text_printf(window,
                                     8,
                                     28,
                                     0x00ffd060u,
                                     "Backbuffer: %d x %d",
                                     backbuffer.width,
                                     backbuffer.height);
            window_debug_text_printf(window, 8, 48, 0x00a0ff80u, "Frame time: %.3f ms", frame_time_avg_ms);
            window_backbuffer_present(window);
        }
    }

    window_destroy(window);
    return 0;
}

static void fill_checkerboard(const WindowBackbuffer *backbuffer) {
    const s32 tile_size = 32;
    const u32 color_black = 0x00000000u;
    const u32 color_purple = 0x00a000a0u;

    for (s32 tile_y = 0, tile_y_index = 0; tile_y < backbuffer->height; tile_y += tile_size, ++tile_y_index) {
        const s32 y_end = (tile_y + tile_size < backbuffer->height) ? (tile_y + tile_size) : backbuffer->height;
        for (s32 tile_x = 0, tile_x_index = 0; tile_x < backbuffer->width; tile_x += tile_size, ++tile_x_index) {
            const s32 x_end = (tile_x + tile_size < backbuffer->width) ? (tile_x + tile_size) : backbuffer->width;
            const bool is_purple = ((tile_x_index + tile_y_index) & 1) != 0;
            const u32 color = is_purple ? color_purple : color_black;

            for (s32 y = tile_y; y < y_end; ++y) {
                u8 *row = backbuffer->pixels + (size_t)y * (size_t)backbuffer->pitch_bytes;
                u32 *pixel = (u32 *)row;
                for (s32 x = tile_x; x < x_end; ++x) {
                    pixel[x] = color;
                }
            }
        }
    }
}
