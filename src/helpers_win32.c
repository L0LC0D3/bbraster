#include "helpers.h"

#if BBR_PLATFORM_WINDOWS

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

f64 helpers_time_now_seconds(void) {
    static LARGE_INTEGER frequency = {0};
    if (frequency.QuadPart == 0) {
        if (QueryPerformanceFrequency(&frequency) == 0 || frequency.QuadPart <= 0) {
            return 0.0;
        }
    }

    LARGE_INTEGER counter;
    if (QueryPerformanceCounter(&counter) == 0) {
        return 0.0;
    }
    return (f64)counter.QuadPart / (f64)frequency.QuadPart;
}

#endif
