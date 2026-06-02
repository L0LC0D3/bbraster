#include "helpers.h"

void helpers_ema_update(f64 *avg, f64 sample, bool *initialized, f64 alpha) {
    if (!*initialized) {
        *avg = sample;
        *initialized = true;
    } else {
        *avg = *avg + alpha * (sample - *avg);
    }
}
