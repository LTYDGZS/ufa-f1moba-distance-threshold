/*
 * Speed driven asymmetric zoom factor state machine
 *
 * SPDX-License-Identifier: MIT
 *
 * Sits right after the PAW3395 driver.  It NEVER touches INPUT_REL_X/Y: those
 * events pass through untouched.  It only maintains a global scalar
 *
 *     int32_t zoom_factor_q16     // "screen zoom", Q16, 1.0 = 65536
 *
 * from the physical speed of each report and turns its change into an integer
 * step on a separate channel (the CDC telemetry line "ZSTEP"), with remainder
 * accumulation so sub-unit changes are never lost.
 *
 *     v_raw = sqrt(dx^2 + dy^2) / dt_ms        dt_ms clamped to >= 1
 *     v     = ALPHA * v_raw + (1 - ALPHA) * v_prev
 *
 * Explicit state machine (enum + switch):
 *
 *   ZOOM_IDLE     v inside [V_LOW, V_HIGH]: factor frozen
 *   ZOOM_IN       v > V_HIGH held T_ENTER_IN ms (or one frame > 2*V_HIGH)
 *                 dZ = +K_IN * (v - V_HIGH) * dt, capped by MAX_RATE_IN
 *   ZOOM_OUT      v < V_LOW and moving held T_ENTER_OUT ms
 *                 dZ = -K_OUT * (V_LOW - v) * dt * (1 + ACCUM_FACTOR * t)
 *   ZOOM_LOCKOUT  after leaving either zoom state, frozen for T_COOL ms
 *
 * Transitions use HYSTERESIS (> 0) and a cooldown so a speed hovering around a
 * threshold cannot flap the state machine.
 *
 * All thresholds/coefficients are Kconfig values in "milli" units so decimals
 * survive; defaults are documented next to each option in the module Kconfig.
 */

#define DT_DRV_COMPAT zmk_input_processor_zoom_state

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <drivers/input_processor.h>

#include <stdbool.h>
#include <stdint.h>

#define ZOOM_UNIT_Q16 (1 << 16)
#define ZOOM_ALPHA (CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_ALPHA_MILLI)
#define ZOOM_MILLI_TO_Q16(v) ((int32_t)(((int64_t)(v) * 65536) / 1000))
#define ZOOM_V_LOW ZOOM_MILLI_TO_Q16(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_V_LOW_MILLI)
#define ZOOM_V_HIGH ZOOM_MILLI_TO_Q16(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_V_HIGH_MILLI)
#define ZOOM_HYST ZOOM_MILLI_TO_Q16(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_HYSTERESIS_MILLI)

enum zoom_state {
    ZOOM_IDLE = 0,
    ZOOM_IN,
    ZOOM_OUT,
    ZOOM_LOCKOUT,
};

struct zoom_ctx {
    enum zoom_state state;
    int32_t zoom_factor_q16;
    int32_t zoom_accum_q16; /* remainder accumulator, low 16 bits are the fraction */
    int32_t v_prev_q16;
    int64_t last_us;
    uint32_t enter_ms;   /* time spent satisfying an entry condition */
    uint32_t out_ms;     /* time spent inside ZOOM_OUT */
    uint32_t lockout_ms; /* time spent in ZOOM_LOCKOUT */
    bool have_x;
    bool have_y;
    int32_t dx;
    int32_t dy;
};

static struct zoom_ctx zoom_ctxs[CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_MAX_LISTENERS];
static volatile int32_t zoom_published_q16 = ZOOM_UNIT_Q16;
static volatile int32_t zoom_published_step;

int32_t zoom_state_factor(void) { return zoom_published_q16; }
int32_t zoom_state_step(void) { return zoom_published_step; }

static uint32_t zoom_isqrt(uint64_t value) {
    uint64_t root = 0;
    uint64_t bit = 1ULL << 62;

    while (bit > value) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (value >= root + bit) {
            value -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)root;
}

static void zoom_set_factor(struct zoom_ctx *ctx, int32_t value) {
    int32_t lo = ZOOM_MILLI_TO_Q16(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_ZF_MIN_MILLI);
    int32_t hi = ZOOM_MILLI_TO_Q16(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_ZF_MAX_MILLI);

    if (value < lo) {
        value = lo;
    }
    if (value > hi) {
        value = hi;
    }
    ctx->zoom_factor_q16 = value;
}

/* Add dZ (Q16) to the factor, return the integer step produced for output. */
static int32_t zoom_apply_delta(struct zoom_ctx *ctx, int32_t dz_q16) {
    ctx->zoom_accum_q16 += dz_q16;

    int32_t step = ctx->zoom_accum_q16 >> 16;

    ctx->zoom_accum_q16 -= step << 16;
    if (step != 0) {
        zoom_set_factor(ctx, ctx->zoom_factor_q16 + step);
    }
    return step;
}

static void zoom_reset_ctx(struct zoom_ctx *ctx) {
    ctx->state = ZOOM_IDLE;
    ctx->zoom_factor_q16 = ZOOM_UNIT_Q16;
    ctx->zoom_accum_q16 = 0;
    ctx->v_prev_q16 = 0;
    ctx->enter_ms = 0;
    ctx->out_ms = 0;
    ctx->lockout_ms = 0;
}

static void zoom_step(struct zoom_ctx *ctx, uint32_t v_raw_q16, bool moving, uint32_t dt_ms) {
    int32_t dz = 0;

    /* low pass */
    int32_t v = ((int64_t)ZOOM_ALPHA * v_raw_q16 + (int64_t)(1000 - ZOOM_ALPHA) * ctx->v_prev_q16) /
                1000;

    ctx->v_prev_q16 = v;

    /* ---- transitions only; the rate is computed after them so the very frame
     * that enters a zoom state already produces dZ proportional to v ---- */
    switch (ctx->state) {
    case ZOOM_IDLE:
        if (v > ZOOM_V_HIGH) {
            ctx->enter_ms += dt_ms;
            ctx->out_ms = 0;
            /* a single-frame spike skips the timer entirely */
            if (v > (ZOOM_V_HIGH * 3) / 2 ||
                ctx->enter_ms >= CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_T_ENTER_IN_MS) {
                ctx->state = ZOOM_IN;
                ctx->enter_ms = 0;
            }
        } else if (v < ZOOM_V_LOW && moving) {
            ctx->out_ms += dt_ms;
            ctx->enter_ms = 0;
            if (ctx->out_ms >= CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_T_ENTER_OUT_MS) {
                ctx->state = ZOOM_OUT;
                ctx->out_ms = 0;
            }
        } else {
            ctx->enter_ms = 0;
            ctx->out_ms = 0;
        }
        break;

    case ZOOM_IN:
        if (v < ZOOM_V_HIGH - ZOOM_HYST) {
            ctx->state = ZOOM_LOCKOUT;
            ctx->lockout_ms = 0;
        }
        break;

    case ZOOM_OUT:
        if (v > ZOOM_V_LOW + ZOOM_HYST || !moving) {
            ctx->state = ZOOM_LOCKOUT;
            ctx->lockout_ms = 0;
        }
        break;

    case ZOOM_LOCKOUT:
        ctx->lockout_ms += dt_ms;
        if (ctx->lockout_ms >= CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_T_COOL_MS) {
            ctx->state = ZOOM_IDLE;
            ctx->lockout_ms = 0;
            ctx->enter_ms = 0;
            ctx->out_ms = 0;
        }
        break;
    }

    /* ---- rate: instantaneous v, amplified by ZOOM_GAIN ---- */
    const int64_t zoom_gain = CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_ZOOM_GAIN_MILLI;

    if (ctx->state == ZOOM_IN) {
        int64_t d = ((int64_t)CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_K_IN_MILLI * zoom_gain *
                     (v - ZOOM_V_HIGH) * dt_ms) /
                    (1000LL * 1000000LL);
        int64_t cap = ((int64_t)CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_MAX_RATE_IN_MILLI * 65536 *
                       dt_ms) /
                      (1000LL * 1000LL);

        if (d > cap) {
            d = cap;
        }
        if (d <= 0) {
            d = 1;
        }
        dz = (int32_t)d;
    } else if (ctx->state == ZOOM_OUT) {
        uint64_t accel = 1000 +
                         (uint64_t)CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_ACCUM_FACTOR_MILLI *
                             ctx->out_ms / 1000;
        int64_t d = ((int64_t)CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_K_OUT_MILLI * zoom_gain *
                     (ZOOM_V_LOW - v) * dt_ms * (int64_t)accel) /
                    (1000LL * 1000LL * 1000000LL);
        int64_t cap = ((int64_t)CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_MAX_RATE_OUT_MILLI * 65536 *
                       dt_ms) /
                      (1000LL * 1000LL);

        if (d > cap) {
            d = cap;
        }
        if (d <= 0) {
            d = 1;
        }
        dz = (int32_t)-d;
        ctx->out_ms += dt_ms;
    }

    if (dz != 0) {
        zoom_published_step = zoom_apply_delta(ctx, dz);
    } else {
        zoom_published_step = 0;
    }
    zoom_published_q16 = ctx->zoom_factor_q16;
}

static int zoom_handle(const struct device *dev, struct input_event *event, uint32_t p1,
                       uint32_t p2, struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    struct zoom_ctx *ctx = &zoom_ctxs[(state ? state->input_device_index : 0) %
                                      ARRAY_SIZE(zoom_ctxs)];

    if (event->code == INPUT_REL_X) {
        ctx->dx = event->value;
        ctx->have_x = true;
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code == INPUT_REL_Y) {
        ctx->dy = event->value;
        ctx->have_y = true;
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (!event->sync) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t dx = ctx->have_x ? ctx->dx : 0;
    int32_t dy = ctx->have_y ? ctx->dy : 0;

    ctx->have_x = false;
    ctx->have_y = false;

    uint64_t now_us = k_ticks_to_us_floor64(k_uptime_ticks());
    uint64_t dt_us = (ctx->last_us && now_us > ctx->last_us) ? now_us - ctx->last_us : 1000;

    ctx->last_us = now_us;

    uint32_t dt_ms = (uint32_t)MAX(1ULL, dt_us / 1000);

    /* long gaps must not produce a single huge dZ */
    if (dt_ms > 10) {
        dt_ms = 10;
    }
    uint32_t mag = zoom_isqrt((int64_t)dx * dx + (int64_t)dy * dy);

    /* v in Q16 counts/ms */
    uint32_t v_q16 = (uint32_t)(((uint64_t)mag << 16) / dt_ms);

    zoom_step(ctx, v_q16, (dx != 0 || dy != 0), dt_ms);
    return ZMK_INPUT_PROC_CONTINUE;
}

static int zoom_init(const struct device *dev) {
    ARG_UNUSED(dev);

    for (size_t i = 0; i < ARRAY_SIZE(zoom_ctxs); i++) {
        zoom_reset_ctx(&zoom_ctxs[i]);
    }
    return 0;
}

static const struct zmk_input_processor_driver_api zoom_api = {.handle_event = zoom_handle};

#define ZOOM_INST(n)                                                                               \
    DEVICE_DT_INST_DEFINE(n, zoom_init, NULL, NULL, NULL, POST_KERNEL,                             \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &zoom_api);

DT_INST_FOREACH_STATUS_OKAY(ZOOM_INST)
