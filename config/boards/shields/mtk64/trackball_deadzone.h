/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

struct trackball_deadzone {
    int64_t window_start_ms;
    int64_t last_intent_ms;
    int64_t sum_x;
    int64_t sum_y;
    bool window_valid;
    bool active;
};

static inline void trackball_deadzone_reset(struct trackball_deadzone *gate) {
    *gate = (struct trackball_deadzone){0};
}

/* Return true to forward the current complete XY frame, not the discarded history. */
static inline bool trackball_deadzone_allow(struct trackball_deadzone *gate,
                                            int32_t dx, int32_t dy, int64_t now_ms,
                                            uint32_t threshold, uint32_t window_ms,
                                            uint32_t active_ms) {
    if (!threshold || threshold > INT16_MAX || !window_ms || !active_ms) {
        trackball_deadzone_reset(gate);
        return true;
    }

    /* Only intentional net movement renews the active period. */
    if (gate->active && now_ms - gate->last_intent_ms >= active_ms) {
        trackball_deadzone_reset(gate);
    }
    if (!gate->window_valid || now_ms - gate->window_start_ms >= window_ms) {
        gate->window_valid = true;
        gate->window_start_ms = now_ms;
        gate->sum_x = 0;
        gate->sum_y = 0;
    }

    /* Signed accumulation cancels oscillation. Use an integer radial threshold. */
    gate->sum_x += dx;
    gate->sum_y += dy;
    const int64_t x = gate->sum_x;
    const int64_t y = gate->sum_y;
    const int64_t t = threshold;
    /* Check components first to keep the squared terms bounded. */
    if (x >= t || x <= -t || y >= t || y <= -t ||
        (uint64_t)(x * x) + (uint64_t)(y * y) >= (uint64_t)t * (uint64_t)t) {
        gate->active = true;
        gate->last_intent_ms = now_ms;
        gate->window_valid = false;
        gate->sum_x = 0;
        gate->sum_y = 0;
    }
    return gate->active;
}
