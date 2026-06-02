#ifndef BBR_HELPERS_H
#define BBR_HELPERS_H

#include "common.h"

/* Monotonic, high-resolution timestamp in seconds. */
f64 helpers_time_now_seconds(void);

void helpers_ema_update(f64 *avg, f64 sample, bool *initialized, f64 alpha);

#endif
