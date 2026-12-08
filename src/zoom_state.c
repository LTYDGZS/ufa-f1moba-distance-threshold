/*
 * Curve driven zoom factor state machine
 *
 * SPDX-License-Identifier: MIT
 *
 * One input processor after the PAW3395 driver.  It never touches
 * INPUT_REL_X/Y; it only keeps a global "screen zoom" scalar:
 *
 *   int32_t zoom_factor_q16     1.0 = 65536
 *
 * The target zoom is a five point curve of physical speed:
 *
 *   target = curve(v)            v = sqrt(dx^2+dy^2)/dt_ms
 *
 * The curve replaces all the old threshold/rate coefficients: one draggable
 * shape defines when zoom grows and how fast it settles.  A single built-in
 * smoothing time constant (30 ms) keeps the change continuous; the integer
 * part of dZ is emitted as a step with remainder accumulation, so sub-unit
 * changes are never lost.
 *
 *   x/y points come from the config tool (ZGET / ZC), no Kconfig knobs.
 */

#define DT_DRV_COMPAT zmk_input_processor_zoom_state

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <drivers/input_processor.h>

#include <stdbool.h>
#include <stdint.h>

#include "ufa_zoom.h"

#define ZOOM_UNIT (1 << 16)
#define ZOOM_POINTS 5
#define ZOOM_TAU_MS 30

struct zoom_ctx {
    int32_t zoom_factor_q16;
    int32_t zoom_accum_q16;
    uint64_t last_us;
    bool have_x;
    bool have_y;
    int32_t dx;
    int32_t dy;
};

static struct zoom_ctx zoom_ctxs[CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_MAX_LISTENERS];
static volatile int32_t zoom_published_q16 = ZOOM_UNIT;
static volatile int32_t zoom_published_step;

int32_t zoom_state_factor(void) { return zoom_published_q16; }
int32_t zoom_state_step(void) { return zoom_published_step; }

volatile struct ufa_zoom_params ufa_zoom_cfg = {
    .enabled = 1,
    .grow_x = {0, 6 << 16, 10 << 16, 20 << 16, 40 << 16},
    .grow_y = {1 << 16, 1 << 16, 2 << 16, 4 << 16, 6 << 16},
    .shrink_x = {0, 6 << 16, 10 << 16, 20 << 16, 40 << 16},
    .shrink_y = {1 << 16, 1 << 16, 3 << 15, 5 << 15, 4 << 16},
};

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

static int64_t zoom_tangent(const uint32_t *x, const uint32_t *y, int i) {
    int64_t dy;
    int64_t dx;

    if (i <= 0) {
        dy = (int64_t)y[1] - (int64_t)y[0];
        dx = (int64_t)x[1] - (int64_t)x[0];
    } else if (i >= ZOOM_POINTS - 1) {
        dy = (int64_t)y[ZOOM_POINTS - 1] - (int64_t)y[ZOOM_POINTS - 2];
        dx = (int64_t)x[ZOOM_POINTS - 1] - (int64_t)x[ZOOM_POINTS - 2];
    } else {
        dy = (int64_t)y[i + 1] - (int64_t)y[i - 1];
        dx = (int64_t)x[i + 1] - (int64_t)x[i - 1];
    }
    return dx > 0 ? (dy << 16) / dx : 0;
}

static int32_t zoom_curve(const uint32_t *x, const uint32_t *y, uint32_t v_q16) {
    if (v_q16 <= x[0]) {
        return (int32_t)y[0];
    }
    if (v_q16 >= x[ZOOM_POINTS - 1]) {
        return (int32_t)y[ZOOM_POINTS - 1];
    }

    int i = 0;

    while (i < ZOOM_POINTS - 2 && v_q16 >= x[i + 1]) {
        i++;
    }

    int64_t x0 = x[i];
    int64_t x1 = x[i + 1];
    int64_t y0 = y[i];
    int64_t y1 = y[i + 1];
    int64_t span = x1 - x0;
    int64_t t = ((int64_t)(v_q16 - x0) << 16) / span;
    int64_t t2 = (t * t) >> 16;
    int64_t t3 = (t2 * t) >> 16;
    int64_t h00 = (2 * t3) - (3 * t2) + 65536;
    int64_t h10 = t3 - (2 * t2) + t;
    int64_t h01 = (-2 * t3) + (3 * t2);
    int64_t h11 = t3 - t2;
    int64_t m0 = zoom_tangent(x, y, i);
    int64_t m1 = zoom_tangent(x, y, i + 1);
    int64_t out = (y0 * h00) >> 16;

    out += (y1 * h01) >> 16;
    out += (((span * m0) >> 16) * h10) >> 16;
    out += (((span * m1) >> 16) * h11) >> 16;

    if (out < MIN(y0, y1)) {
        out = MIN(y0, y1);
    }
    if (out > MAX(y0, y1)) {
        out = MAX(y0, y1);
    }
    return (int32_t)MAX(out, 1);
}

static int32_t zoom_apply(struct zoom_ctx *ctx, int32_t dz_q16) {
    ctx->zoom_accum_q16 += dz_q16;

    int32_t step = ctx->zoom_accum_q16 >> 16;

    ctx->zoom_accum_q16 -= step << 16;
    if (step != 0) {
        ctx->zoom_factor_q16 = MAX(1, ctx->zoom_factor_q16 + step);
    }
    return step;
}

static void zoom_track(struct zoom_ctx *ctx, uint32_t v_q16, uint32_t dt_ms) {
    const struct ufa_zoom_params *cfg = (const struct ufa_zoom_params *)&ufa_zoom_cfg;

    if (!cfg->enabled) {
        return;
    }

    int32_t grow = zoom_curve(cfg->grow_x, cfg->grow_y, v_q16);
    int32_t shrink = zoom_curve(cfg->shrink_x, cfg->shrink_y, v_q16);
    int32_t target = ctx->zoom_factor_q16;

    if (ctx->zoom_factor_q16 < grow) {
        target = grow; /* zoom in follows the grow curve */
    } else if (ctx->zoom_factor_q16 > shrink) {
        target = shrink; /* zoom out follows the shrink curve */
    }

    int32_t diff = target - ctx->zoom_factor_q16;

    if (diff == 0) {
        zoom_published_step = 0;
        zoom_published_q16 = ctx->zoom_factor_q16;
        return;
    }

    /* one built-in time constant, no user knobs */
    int64_t dz = ((int64_t)diff * dt_ms) / ZOOM_TAU_MS;

    if (dz == 0) {
        dz = diff > 0 ? 1 : -1;
    }
    zoom_published_step = zoom_apply(ctx, (int32_t)dz);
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

    if (dt_ms > 10) {
        dt_ms = 10;
    }

    uint32_t mag = zoom_isqrt((int64_t)dx * dx + (int64_t)dy * dy);
    uint32_t v_q16 = (uint32_t)(((uint64_t)mag << 16) / dt_ms);

    zoom_track(ctx, v_q16, dt_ms);
    return ZMK_INPUT_PROC_CONTINUE;
}

static int zoom_init(const struct device *dev) {
    ARG_UNUSED(dev);

    for (size_t i = 0; i < ARRAY_SIZE(zoom_ctxs); i++) {
        zoom_ctxs[i].zoom_factor_q16 = ZOOM_UNIT;
    }
    return 0;
}

static const struct zmk_input_processor_driver_api zoom_api = {.handle_event = zoom_handle};

#define ZOOM_INST(n)                                                                               \
    DEVICE_DT_INST_DEFINE(n, zoom_init, NULL, NULL, NULL, POST_KERNEL,                             \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &zoom_api);

DT_INST_FOREACH_STATUS_OKAY(ZOOM_INST)
