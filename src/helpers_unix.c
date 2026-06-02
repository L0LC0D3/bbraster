#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "helpers.h"

#if BBR_PLATFORM_LINUX || BBR_PLATFORM_MACOS

#include <time.h>

f64 helpers_time_now_seconds(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0.0;
    }

    return (f64)ts.tv_sec + (f64)ts.tv_nsec * 1e-9;
}

#endif
