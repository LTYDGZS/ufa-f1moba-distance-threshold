/*
 * Lookup-table zoom mapping
 *
 * SPDX-License-Identifier: MIT
 *
 * No state machine: the zoom factor is a direct table lookup of the physical
 * speed.  Two lookup tables are built from the two five-point curves:
 *
 *   grow table    used when the speed is rising   (加速曲线)
 *   shrink table  used when the speed is falling  (减速曲线)
 *
 *   v = sqrt(dx^2+dy^2)/dt_ms
 *   zoom_factor = table[dir](v)        linear interpolation between entries
 *
 * The table is rebuilt only when the curve config changes, so per report the
 * cost is one interpolation.  The integer part of the change is emitted as a
 * step with remainder accumulation, so sub-unit changes are never lost.
 *
 * It never touches INPUT_REL_X/Y.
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
#define ZOOM_LUT_N 65

struct zoom_ctx {
    int32_t zoom_factor_q16;
    int32_t zoom_accum_q16;
    int32_t v_prev_q16;
    uint64_t last_us;
    bool have_x;
    bool have_y;
    int32_t dx;
    int32_t dy;
};

static struct zoom_ctx zoom_ctxs[CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE_MAX_LISTENERS];
static volatile int32_t zoom_published_q16 = ZOOM_UNIT;
static volatile int32_t zoom_published_step;

static int32_t lut_grow[ZOOM_LUT_N];
static int32_t lut_shrink[ZOOM_LUT_N];
static uint32_t lut_xmax_q16 = 1 << 16;
static uint32_t lut_signature;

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

static uint32_t zoom_signature(const struct ufa_zoom_params *cfg) {
    uint32_t s = cfg->enabled;

    for (int i = 0; i < 5; i++) {
        s = s * 31 + cfg->grow_x[i];
        s = s * 31 + cfg->grow_y[i];
        s = s * 31 + cfg->shrink_x[i];
        s = s * 31 + cfg->shrink_y[i];
    }
    return s;
}

/* Build the two lookup tables from the current curves. */
static void zoom_build_tables(void) {
    const struct ufa_zoom_params *cfg = (const struct ufa_zoom_params *)&ufa_zoom_cfg;

    uint32_t xmax = cfg->grow_x[4];

    if (cfg->shrink_x[4] > xmax) {
        xmax = cfg->shrink_x[4];
    }
    if (xmax < (1 << 16)) {
        xmax = 1 << 16;
    }
    lut_xmax_q16 = xmax;

    for (int i = 0; i < ZOOM_LUT_N; i++) {
        uint32_t v = (uint32_t)(((uint64_t)xmax * i) / (ZOOM_LUT_N - 1));

        lut_grow[i] = zoom_curve(cfg->grow_x, cfg->grow_y, v);
        lut_shrink[i] = zoom_curve(cfg->shrink_x, cfg->shrink_y, v);
    }
    lut_signature = zoom_signature(cfg);
}

/* Linear interpolation between the nearest table entries. */
static int32_t zoom_lookup(const int32_t *table, uint32_t v_q16) {
    uint64_t pos = ((uint64_t)v_q16 * (ZOOM_LUT_N - 1)) << 16;
    uint32_t idx;
    int32_t frac;

    pos /= lut_xmax_q16;
    idx = (uint32_t)(pos >> 16);
    if (idx >= ZOOM_LUT_N - 1) {
        return table[ZOOM_LUT_N - 1];
    }
    frac = (int32_t)(pos & 0xFFFF);

    return table[idx] + (int32_t)(((int64_t)(table[idx + 1] - table[idx]) * frac) >> 16);
}

/* Curve value for a given speed: used below the threshold by win_accel. */
int32_t zoom_state_map(uint32_t v_q16) {
    const struct ufa_zoom_params *cfg = (const struct ufa_zoom_params *)&ufa_zoom_cfg;

    if (zoom_signature(cfg) != lut_signature) {
        zoom_build_tables();
    }
    return zoom_lookup(lut_grow, v_q16);
}

static int32_t zoom_apply(struct zoom_ctx *ctx, int32_t new_factor) {
    int32_t dz = new_factor - ctx->zoom_factor_q16;

    if (dz == 0) {
        return 0;
    }
    ctx->zoom_factor_q16 = new_factor;
    ctx->zoom_accum_q16 += dz;

    int32_t step = ctx->zoom_accum_q16 >> 16;

    ctx->zoom_accum_q16 -= step << 16;
    return step;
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

    if (!ufa_zoom_cfg.enabled) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (zoom_signature((const struct ufa_zoom_params *)&ufa_zoom_cfg) != lut_signature) {
        zoom_build_tables();
    }

    uint64_t now_us = k_ticks_to_us_floor64(k_uptime_ticks());
    uint64_t dt_us = (ctx->last_us && now_us > ctx->last_us) ? now_us - ctx->last_us : 1000;

    ctx->last_us = now_us;

    uint32_t dt_ms = (uint32_t)MAX(1ULL, dt_us / 1000);

    if (dt_ms > 10) {
        dt_ms = 10;
    }

    uint32_t mag = zoom_isqrt((int64_t)dx * dx + (int64_t)dy * dy);
    uint32_t v_q16 = (uint32_t)(((uint64_t)mag << 16) / dt_ms);

    /* rising speed uses the grow table, falling speed uses the shrink table */
    const int32_t *table = (v_q16 >= (uint32_t)ctx->v_prev_q16) ? lut_grow : lut_shrink;
    int32_t new_factor = zoom_lookup(table, v_q16);

    ctx->v_prev_q16 = (int32_t)v_q16;
    zoom_published_step = zoom_apply(ctx, new_factor);
    zoom_published_q16 = ctx->zoom_factor_q16;

    return ZMK_INPUT_PROC_CONTINUE;
}

static int zoom_init(const struct device *dev) {
    ARG_UNUSED(dev);

    zoom_build_tables();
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
