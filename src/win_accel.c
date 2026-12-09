/*
 * UFA one-curve mouse scaling
 *
 * SPDX-License-Identifier: MIT
 *
 * Single input processor.  There is exactly one draggable curve:
 *
 *      speed (counts/ms) -> gain
 *
 * The left part of the curve can be curved (non-linear) and the right part is
 * a straight segment (linear), so both behaviours are fused into one curve.
 * The config tool lets the user drag the points and edit the right segment's
 * slope numerically.
 *
 *     v = sqrt(dx^2 + dy^2) / dt_ms
 *     gain = curve(v)              cubic Hermite through 5 points
 *     out  = clamp(dx*gain), clamp(dy*gain)
 *
 * The same gain scales both axes, so any direction shares the mechanism.
 *
 * CDC protocol:
 *   PING
 *   INFO    -> UFA-WINACCEL 41 1 2000000000
 *   GET     -> CFG 27 <enabled> <cap> <x0> <y0> ... <x4> <y4>
 *   CONF <enabled> <cap> <x0> <y0> ... <x4> <y4>   -> OK / ERR range
 *   SAVE / RESET / BOOT / HELP
 */

#define DT_DRV_COMPAT zmk_input_processor_win_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#if IS_ENABLED(CONFIG_RETENTION_BOOT_MODE)
#include <zephyr/retention/bootmode.h>
#endif

#include <drivers/input_processor.h>
#include <zmk/endpoints.h>
#include <zmk/hid.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define WA_MAGIC 0x57414438u /* "WAD8" */
#define WA_VERSION 41
#define WA_MAX_LINE 200
#define WA_POINTS 5
#define WA_MAX_VALUE 2000000000
#define WA_UNIT (1 << 16)

struct wa_config {
    uint32_t magic;
    uint16_t version;
    uint8_t enabled;
    uint8_t reserved;
    uint32_t mode; /* 0 = curve mode, 1 = classic XP mode */
    uint32_t cap_q16;
    uint32_t split_q16; /* speed where the region changes */
    uint32_t slope_q16; /* gain per counts/ms in the linear region */
    uint32_t reverse;   /* 0: curve then linear, 1: linear then curve */
    uint32_t sens_q16;  /* global sensitivity multiplier */
    int32_t rate_q16;   /* rise rate, may be negative (slower) */
    uint32_t max_gain_q16; /* 0 = no cap, otherwise gain ceiling */
    uint32_t decay_q16;    /* gain decay per ms, 0 = instant */
    uint32_t decay_mode;   /* 0 linear, 1 non-linear */
    uint32_t decay_thr1_q16; /* decay window start speed, 0 = none */
    uint32_t decay_thr2_q16; /* decay window end speed, 0 = none */
    uint32_t step_q16;     /* gain staircase step, 0 = smooth */
    uint32_t xp_t1_q16;    /* XP mode threshold 1 */
    uint32_t xp_t2_q16;    /* XP mode threshold 2 */
    uint32_t xp_accel_q16; /* XP mode acceleration at/after threshold 2 */
    uint32_t xp_speed_q16; /* XP mode multiplier above threshold 2 */
    uint32_t xp_maccel_q16; /* mouseaccel */
    uint32_t xp_mspeed_q16; /* mousespeed */
    uint32_t x[WA_POINTS];
    uint32_t y[WA_POINTS];
    uint32_t dx[WA_POINTS]; /* decay curve: speed */
    uint32_t dy[WA_POINTS]; /* decay curve: rate multiplier */
    uint32_t crc;
};

struct wa_state {
    uint32_t cfg_gen;
    uint64_t last_us;
    int32_t rem_x;
    int32_t rem_y;
    int32_t prev_gain;
    int32_t prev_gain_x;
    int32_t prev_gain_y;
    bool have_x;
    bool have_y;
    int32_t dx;
    int32_t dy;
    struct wa_config cfg;
};

static struct wa_config g_cfg;
static volatile uint32_t g_cfg_seq;
static struct wa_state wa_states[CONFIG_ZMK_INPUT_PROCESSOR_WIN_ACCEL_MAX_LISTENERS];

static volatile uint32_t g_tel_v;
static volatile uint32_t g_tel_gain = 1 << 16;

K_MUTEX_DEFINE(wa_tx_mutex);

/* ------------------------------------------------------------------------- */
/* config                                                                    */
/* ------------------------------------------------------------------------- */

static uint32_t wa_crc(const struct wa_config *cfg) {
    return crc32_ieee((const uint8_t *)cfg, offsetof(struct wa_config, crc));
}

static void wa_finish(struct wa_config *cfg) {
    cfg->magic = WA_MAGIC;
    cfg->version = WA_VERSION;
    cfg->reserved = 0;
    cfg->crc = wa_crc(cfg);
}

static bool wa_valid(const struct wa_config *cfg) {
    if (cfg->enabled > 1 || cfg->mode > 1 || cfg->reverse > 1 || cfg->decay_mode > 1 ||
        cfg->sens_q16 == 0) {
        return false;
    }
    if (cfg->split_q16 < cfg->x[0] || cfg->split_q16 > cfg->x[WA_POINTS - 1]) {
        return false;
    }
    for (int i = 0; i < WA_POINTS; i++) {
        if (cfg->dy[i] < 1) {
            return false;
        }
        if (i > 0 && cfg->dx[i] <= cfg->dx[i - 1]) {
            return false;
        }
    }
    for (int i = 0; i < WA_POINTS; i++) {
        if (cfg->y[i] < 1) {
            return false;
        }
        if (i > 0 && cfg->x[i] <= cfg->x[i - 1]) {
            return false;
        }
    }
    return true;
}

static void wa_defaults(struct wa_config *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->enabled = 1;
    cfg->cap_q16 = 0;
    cfg->split_q16 = 10 << 16;
    cfg->slope_q16 = (2 << 16) / 10; /* 0.2 gain per counts/ms */
    cfg->reverse = 0;
    cfg->sens_q16 = 1 << 16;
    cfg->rate_q16 = 0;

    cfg->max_gain_q16 = 0;
    cfg->decay_q16 = 0;
    cfg->decay_mode = 0;
    cfg->decay_thr1_q16 = 0;
    cfg->decay_thr2_q16 = 0;
    cfg->step_q16 = 0;
    cfg->xp_t1_q16 = 2 << 16;
    cfg->xp_t2_q16 = 6 << 16;
    cfg->xp_accel_q16 = 1 << 16;
    cfg->xp_speed_q16 = 2 << 16;
    cfg->xp_maccel_q16 = 2 << 16;
    cfg->xp_mspeed_q16 = 1 << 16;
    cfg->x[0] = 0;
    cfg->y[0] = 1 << 16;
    cfg->x[1] = 6 << 16;
    cfg->y[1] = 1 << 16;
    cfg->x[2] = 10 << 16;
    cfg->y[2] = 2 << 16;
    cfg->x[3] = 20 << 16;
    cfg->y[3] = 4 << 16;
    cfg->x[4] = 40 << 16;
    cfg->y[4] = 6 << 16;
    for (int i = 0; i < WA_POINTS; i++) {
        cfg->dx[i] = cfg->x[i];
        cfg->dy[i] = 1 << 16;
    }
    wa_finish(cfg);
}

static void wa_publish(const struct wa_config *cfg) {
    g_cfg_seq++;
    barrier_dmem_fence_full();
    memcpy(&g_cfg, cfg, sizeof(g_cfg));
    barrier_dmem_fence_full();
    g_cfg_seq++;
}

static bool wa_snapshot(struct wa_config *out) {
    uint32_t before = g_cfg_seq;

    if (before & 1U) {
        return false;
    }
    barrier_dmem_fence_full();
    memcpy(out, &g_cfg, sizeof(*out));
    barrier_dmem_fence_full();
    return before == g_cfg_seq;
}

static int wa_save(const struct wa_config *cfg) {
#if IS_ENABLED(CONFIG_SETTINGS)
    return settings_save_one("wa/cfg", cfg, sizeof(*cfg));
#else
    ARG_UNUSED(cfg);
    return 0;
#endif
}

static int wa_load_cb(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg) {
    const char *next;
    struct wa_config cfg;

    if (!settings_name_steq(name, "cfg", &next) || next) {
        return -ENOENT;
    }
    if (len != sizeof(cfg) || read_cb(cb_arg, &cfg, sizeof(cfg)) < 0) {
        return -EINVAL;
    }
    if (cfg.magic != WA_MAGIC || cfg.version != WA_VERSION || cfg.crc != wa_crc(&cfg) ||
        !wa_valid(&cfg)) {
        return -EINVAL;
    }
    wa_publish(&cfg);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(wa_cfg, "wa", NULL, wa_load_cb, NULL, NULL);

/* ------------------------------------------------------------------------- */
/* curve                                                                     */
/* ------------------------------------------------------------------------- */

static uint32_t wa_isqrt(uint64_t value) {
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

static int64_t wa_tangent(const struct wa_config *cfg, int i) {
    int64_t dy;
    int64_t dx;

    if (i <= 0) {
        dy = (int64_t)cfg->y[1] - (int64_t)cfg->y[0];
        dx = (int64_t)cfg->x[1] - (int64_t)cfg->x[0];
    } else if (i >= WA_POINTS - 1) {
        dy = (int64_t)cfg->y[WA_POINTS - 1] - (int64_t)cfg->y[WA_POINTS - 2];
        dx = (int64_t)cfg->x[WA_POINTS - 1] - (int64_t)cfg->x[WA_POINTS - 2];
    } else {
        dy = (int64_t)cfg->y[i + 1] - (int64_t)cfg->y[i - 1];
        dx = (int64_t)cfg->x[i + 1] - (int64_t)cfg->x[i - 1];
    }
    return dx > 0 ? (dy << 16) / dx : 0;
}

static int32_t wa_curve_pts(const uint32_t *xs, const uint32_t *ys, uint32_t v_q16) {
    if (v_q16 <= xs[0]) {
        return (int32_t)ys[0];
    }
    if (v_q16 >= xs[WA_POINTS - 1]) {
        return (int32_t)ys[WA_POINTS - 1];
    }
    int i = 0;
    while (i < WA_POINTS - 2 && v_q16 >= xs[i + 1]) {
        i++;
    }
    int64_t x0 = xs[i], x1 = xs[i + 1];
    int64_t y0 = ys[i], y1 = ys[i + 1];
    int64_t span = x1 - x0;
    int64_t t = ((int64_t)(v_q16 - x0) << 16) / span;
    int64_t t2 = (t * t) >> 16;
    int64_t t3 = (t2 * t) >> 16;
    int64_t h00 = (2 * t3) - (3 * t2) + 65536;
    int64_t h10 = t3 - (2 * t2) + t;
    int64_t h01 = (-2 * t3) + (3 * t2);
    int64_t h11 = t3 - t2;
    int64_t m0 = (y1 - y0) << 16;
    int64_t out = ((y0 * h00) + (y1 * h01)) >> 16;
    out += ((span * m0) >> 16) * h10 >> 16;
    out += ((span * m0) >> 16) * h11 >> 16;
    if (out < MIN(y0, y1)) out = MIN(y0, y1);
    if (out > MAX(y0, y1)) out = MAX(y0, y1);
    return (int32_t)MAX(out, 0);
}

static int32_t wa_curve(const struct wa_config *cfg, uint32_t v_q16) {
    if (v_q16 <= cfg->x[0]) {
        return (int32_t)cfg->y[0];
    }
    if (v_q16 >= cfg->x[WA_POINTS - 1]) {
        return (int32_t)cfg->y[WA_POINTS - 1];
    }

    int i = 0;

    while (i < WA_POINTS - 2 && v_q16 >= cfg->x[i + 1]) {
        i++;
    }

    int64_t x0 = cfg->x[i];
    int64_t x1 = cfg->x[i + 1];
    int64_t y0 = cfg->y[i];
    int64_t y1 = cfg->y[i + 1];
    int64_t span = x1 - x0;
    int64_t t = ((int64_t)(v_q16 - x0) << 16) / span;
    int64_t t2 = (t * t) >> 16;
    int64_t t3 = (t2 * t) >> 16;
    int64_t h00 = (2 * t3) - (3 * t2) + 65536;
    int64_t h10 = t3 - (2 * t2) + t;
    int64_t h01 = (-2 * t3) + (3 * t2);
    int64_t h11 = t3 - t2;
    int64_t m0 = wa_tangent(cfg, i);
    int64_t m1 = wa_tangent(cfg, i + 1);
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

/* ------------------------------------------------------------------------- */
/* input processor                                                           */
/* ------------------------------------------------------------------------- */

static int32_t wa_scale(int32_t value, int32_t gain_q16, int32_t *carry) {
    int64_t scaled = (int64_t)value * gain_q16 + *carry;
    int64_t out;

    if (scaled >= 0) {
        out = (scaled + 32768) >> 16;
    } else {
        out = -(((-scaled) + 32768) >> 16);
    }
    if (out > 32767) {
        out = 32767;
    }
    if (out < -32767) {
        out = -32767;
    }
    *carry = (int32_t)(scaled - (out << 16));
    if (*carry > 32768) {
        *carry = 32768;
    }
    if (*carry < -32768) {
        *carry = -32768;
    }
    return (int32_t)out;
}

static void wa_refresh(struct wa_state *st) {
    uint32_t seq = g_cfg_seq;

    if (st->cfg_gen == seq) {
        return;
    }
    struct wa_config cfg;

    if (!wa_snapshot(&cfg)) {
        return;
    }
    st->cfg = cfg;
    st->cfg_gen = seq;
    st->rem_x = 0;
    st->rem_y = 0;
}


/* XP mode: piecewise threshold gain for one axis */
static int32_t wa_xp_gain(const struct wa_config *cfg, uint32_t speed_q16) {
    int32_t t1 = (int32_t)cfg->xp_t1_q16;
    int32_t t2 = (int32_t)cfg->xp_t2_q16;
    int32_t g1 = (int32_t)cfg->xp_accel_q16;
    int32_t g2 = (int32_t)cfg->xp_speed_q16;
    int32_t ma = (int32_t)cfg->xp_maccel_q16;
    int32_t ms = (int32_t)cfg->xp_mspeed_q16;
    int64_t base;

    if ((int32_t)speed_q16 <= t1) {
        base = g1;
    } else if (t2 <= t1 || (int32_t)speed_q16 >= t2) {
        base = (int64_t)g2 * ma >> 16;
    } else {
        base = g1 + (int32_t)(((int64_t)(g2 - g1) *
                              ((int32_t)speed_q16 - t1)) / (t2 - t1));
    }
    return (int32_t)((base * ms) >> 16);
}

/* shared post-processing: sensitivity, max rate, decay, staircase */
static int32_t wa_finish_gain(const struct wa_config *cfg, uint32_t v_q16, int32_t gain,
                              int32_t *prev, uint32_t dt_ms, bool use_decay) {
    gain = (int32_t)(((int64_t)gain * cfg->sens_q16) >> 16);

    if (cfg->max_gain_q16 > 0 && gain > (int32_t)cfg->max_gain_q16) {
        gain = (int32_t)cfg->max_gain_q16;
    }

    if (use_decay && cfg->decay_q16 > 0) {
        bool active = true;

        if (cfg->decay_thr1_q16 > 0 && v_q16 < cfg->decay_thr1_q16) {
            active = false;
        }
        if (cfg->decay_thr2_q16 > 0 && v_q16 > cfg->decay_thr2_q16) {
            active = false;
        }
        if (active) {
            int64_t step = ((int64_t)cfg->decay_q16 * (int32_t)dt_ms) >> 16;
            int32_t floor_gain;

            if (cfg->decay_mode == 0) {
                floor_gain = *prev - (int32_t)step;
            } else {
                floor_gain = (int32_t)(((int64_t)(*prev) * (65536 - step)) >> 16);
            }
            if (floor_gain < 65536) {
                floor_gain = 65536;
            }
            if (gain < floor_gain) {
                gain = floor_gain;
            }
        }
    }
    *prev = gain;

    if (cfg->step_q16 > 0) {
        gain = (gain / (int32_t)cfg->step_q16) * (int32_t)cfg->step_q16;
        if (gain < 65536) {
            gain = 65536;
        }
    }
    return gain;
}

static int wa_handle(const struct device *dev, struct input_event *event, uint32_t p1,
                     uint32_t p2, struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code != INPUT_REL_X && event->code != INPUT_REL_Y) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    struct wa_state *st = &wa_states[(state ? state->input_device_index : 0) %
                                     ARRAY_SIZE(wa_states)];

    wa_refresh(st);

    if (!st->cfg.enabled) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_X) {
        st->dx = CLAMP(event->value, -32767, 32767);
        st->have_x = true;
    } else {
        st->dy = CLAMP(event->value, -32767, 32767);
        st->have_y = true;
    }
    event->value = 0;

    if (!event->sync) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t dx = st->have_x ? st->dx : 0;
    int32_t dy = st->have_y ? st->dy : 0;

    st->have_x = false;
    st->have_y = false;

    uint64_t now_us = k_ticks_to_us_floor64(k_uptime_ticks());
    uint64_t dt_us = (st->last_us && now_us > st->last_us) ? now_us - st->last_us : 1000;

    st->last_us = now_us;

    uint32_t dt_ms = (uint32_t)MAX(1ULL, dt_us / 1000);

    if (dt_ms > 10) {
        dt_ms = 10;
    }

    if (st->cfg.mode) {
        /* XP mode: each axis is accelerated on its own, using its own speed */
        uint32_t vx = (uint32_t)(((uint64_t)(dx < 0 ? -dx : dx) << 16) / dt_ms);
        uint32_t vy = (uint32_t)(((uint64_t)(dy < 0 ? -dy : dy) << 16) / dt_ms);
        int32_t gx = wa_finish_gain(&st->cfg, vx, wa_xp_gain(&st->cfg, vx),
                                    &st->prev_gain_x, dt_ms, false);
        int32_t gy = wa_finish_gain(&st->cfg, vy, wa_xp_gain(&st->cfg, vy),
                                    &st->prev_gain_y, dt_ms, false);
        int32_t ox = wa_scale(dx, gx, &st->rem_x);
        int32_t oy = wa_scale(dy, gy, &st->rem_y);

        if (st->cfg.cap_q16 > 0) {
            int32_t cap = (int32_t)(st->cfg.cap_q16 >> 16);

            if (cap < 1) {
                cap = 1;
            }
            ox = CLAMP(ox, -cap, cap);
            oy = CLAMP(oy, -cap, cap);
        }
        if (ox != 0 || oy != 0) {
            zmk_hid_mouse_movement_set((int16_t)ox, (int16_t)oy);
            zmk_endpoint_send_mouse_report();
            zmk_hid_mouse_movement_set(0, 0);
        }
        return ZMK_INPUT_PROC_STOP;
    }

    uint32_t mag = wa_isqrt((int64_t)dx * dx + (int64_t)dy * dy);
    uint32_t v_q16 = (uint32_t)(((uint64_t)mag << 16) / dt_ms);
    int32_t gain;

    if (st->cfg.mode) {
        /* classic XP mode: segmented threshold acceleration */
        int32_t t1 = (int32_t)st->cfg.xp_t1_q16;
        int32_t t2 = (int32_t)st->cfg.xp_t2_q16;
        int32_t accel = (int32_t)st->cfg.xp_accel_q16;
        int32_t speed = (int32_t)st->cfg.xp_speed_q16;

        if ((int32_t)v_q16 <= t1) {
            gain = 65536;
        } else if (t2 <= t1 || (int32_t)v_q16 >= t2) {
            gain = speed;
        } else {
            gain = accel + (int32_t)(((int64_t)(speed - accel) *
                                      ((int32_t)v_q16 - t1)) / (t2 - t1));
        }
    } else if (!st->cfg.reverse) {
        /* forward: non-linear curve first, then the linear ramp */
        if (v_q16 < st->cfg.split_q16) {
            gain = wa_curve(&st->cfg, v_q16);
        } else {
            int32_t base = wa_curve(&st->cfg, st->cfg.split_q16);
            int64_t lin = base + (((int64_t)st->cfg.slope_q16 *
                                   (int32_t)(v_q16 - st->cfg.split_q16)) >> 16);

            if (lin > (int64_t)st->cfg.y[WA_POINTS - 1]) {
                lin = st->cfg.y[WA_POINTS - 1];
            }
            gain = (int32_t)lin;
        }
    } else {
        /* reverse: linear ramp first, then the non-linear curve */
        if (v_q16 < st->cfg.split_q16) {
            int32_t base = wa_curve(&st->cfg, st->cfg.split_q16);
            int64_t span = st->cfg.split_q16;

            if (span < 1) {
                span = 1;
            }
            gain = (int32_t)(65536 + ((int64_t)(base - 65536) * v_q16) / span);
        } else {
            gain = wa_curve(&st->cfg, v_q16);
        }
    }

    g_tel_v = v_q16 >> 16;
    g_tel_gain = (uint32_t)gain;

    /* rise rate: linear or non-linear, negative means slower */
    {
        int64_t extra = 0;
        const int32_t rate = st->cfg.rate_q16;

        if (rate != 0) {
            int64_t v2 = ((int64_t)v_q16 * (int32_t)v_q16) >> 16;
            extra = ((int64_t)rate * v2) / ((int64_t)40 << 16);
            gain = (int32_t)((int64_t)gain + extra);
        }
        /* global sensitivity */
        gain = (int32_t)(((int64_t)gain * st->cfg.sens_q16) >> 16);
        /* maximum rate: plain ceiling on the gain */
        if (st->cfg.max_gain_q16 > 0 && gain > (int32_t)st->cfg.max_gain_q16) {
            gain = (int32_t)st->cfg.max_gain_q16;
        }
        /* decay rate: when the requested gain drops, let it fall at a limited
         * speed instead of snapping.  0 = no smoothing. */
        if (st->cfg.decay_q16 > 0) {
            bool active = true;

            if (st->cfg.decay_thr1_q16 > 0 && v_q16 < st->cfg.decay_thr1_q16) {
                active = false;
            }
            if (st->cfg.decay_thr2_q16 > 0 && v_q16 > st->cfg.decay_thr2_q16) {
                active = false;
            }
            if (active) {
                int32_t mult = wa_curve_pts(st->cfg.dx, st->cfg.dy, v_q16);
                int64_t step = ((int64_t)st->cfg.decay_q16 * mult >> 16) *
                               (int32_t)dt_ms >> 16;
                int32_t floor_gain;

                if (st->cfg.decay_mode == 0) {
                    floor_gain = st->prev_gain - (int32_t)step;
                } else {
                    floor_gain = (int32_t)(((int64_t)st->prev_gain * (65536 - step)) >> 16);
                }
                if (floor_gain < 65536) {
                    floor_gain = 65536;
                }
                if (gain < floor_gain) {
                    gain = floor_gain;
                }
            }
        }
        st->prev_gain = gain;

    /* staircase: quantise the gain to discrete levels */
    if (st->cfg.step_q16 > 0) {
        gain = (gain / (int32_t)st->cfg.step_q16) * (int32_t)st->cfg.step_q16;
        if (gain < 65536) {
            gain = 65536;
        }
    }
        if (gain < (int32_t)((5 << 16) / 100)) {
            gain = (int32_t)((5 << 16) / 100);
        }
    }

    int32_t out_x = wa_scale(dx, gain, &st->rem_x);
    int32_t out_y = wa_scale(dy, gain, &st->rem_y);

    if (st->cfg.cap_q16 > 0) {
        int32_t cap = (int32_t)(st->cfg.cap_q16 >> 16);

        if (cap < 1) {
            cap = 1;
        }
        out_x = CLAMP(out_x, -cap, cap);
        out_y = CLAMP(out_y, -cap, cap);
    }

    if (out_x != 0 || out_y != 0) {
        zmk_hid_mouse_movement_set((int16_t)out_x, (int16_t)out_y);
        zmk_endpoint_send_mouse_report();
        zmk_hid_mouse_movement_set(0, 0);
    }

    return ZMK_INPUT_PROC_STOP;
}

static int wa_init(const struct device *dev) {
    ARG_UNUSED(dev);

    struct wa_config cfg;

    wa_defaults(&cfg);
    wa_publish(&cfg);
    return 0;
}

static const struct zmk_input_processor_driver_api wa_api = {.handle_event = wa_handle};

#define WA_INST(n)                                                                                 \
    DEVICE_DT_INST_DEFINE(n, wa_init, NULL, NULL, NULL, POST_KERNEL,                               \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &wa_api);

DT_INST_FOREACH_STATUS_OKAY(WA_INST)


/* ------------------------------------------------------------------------- */
/* HID feature-report config channel                                         */
/* ------------------------------------------------------------------------- */

#include "wa_hid.h"

static uint8_t wa_wire_buf[WA_WIRE_BYTES];

static void wa_to_wire(const struct wa_config *c, uint32_t *w) {
    int i = 0;

    w[i++] = c->mode;
    w[i++] = c->enabled;
    w[i++] = c->cap_q16;
    w[i++] = c->split_q16;
    w[i++] = c->slope_q16;
    w[i++] = c->reverse;
    w[i++] = c->sens_q16;
    w[i++] = (uint32_t)c->rate_q16;
    w[i++] = c->max_gain_q16;
    w[i++] = c->decay_q16;
    w[i++] = c->decay_mode;
    w[i++] = c->decay_thr1_q16;
    w[i++] = c->decay_thr2_q16;
    w[i++] = c->step_q16;
    w[i++] = c->xp_t1_q16;
    w[i++] = c->xp_t2_q16;
    w[i++] = c->xp_accel_q16;
    w[i++] = c->xp_speed_q16;
    w[i++] = c->xp_maccel_q16;
    w[i++] = c->xp_mspeed_q16;
    for (int k = 0; k < WA_POINTS; k++) {
        w[i++] = c->x[k];
    }
    for (int k = 0; k < WA_POINTS; k++) {
        w[i++] = c->y[k];
    }
    for (int k = 0; k < WA_POINTS; k++) {
        w[i++] = c->dx[k];
    }
    for (int k = 0; k < WA_POINTS; k++) {
        w[i++] = c->dy[k];
    }
}

static void wa_from_wire(const uint32_t *w, struct wa_config *c) {
    int i = 0;

    c->mode = w[i++];
    c->enabled = (uint8_t)w[i++];
    c->cap_q16 = w[i++];
    c->split_q16 = w[i++];
    c->slope_q16 = w[i++];
    c->reverse = w[i++];
    c->sens_q16 = w[i++];
    c->rate_q16 = (int32_t)w[i++];
    c->max_gain_q16 = w[i++];
    c->decay_q16 = w[i++];
    c->decay_mode = w[i++];
    c->decay_thr1_q16 = w[i++];
    c->decay_thr2_q16 = w[i++];
    c->step_q16 = w[i++];
    c->xp_t1_q16 = w[i++];
    c->xp_t2_q16 = w[i++];
    c->xp_accel_q16 = w[i++];
    c->xp_speed_q16 = w[i++];
    c->xp_maccel_q16 = w[i++];
    c->xp_mspeed_q16 = w[i++];
    for (int k = 0; k < WA_POINTS; k++) {
        c->x[k] = w[i++];
    }
    for (int k = 0; k < WA_POINTS; k++) {
        c->y[k] = w[i++];
    }
    for (int k = 0; k < WA_POINTS; k++) {
        c->dx[k] = w[i++];
    }
    for (int k = 0; k < WA_POINTS; k++) {
        c->dy[k] = w[i++];
    }
}

static void wa_apply_wire(struct k_work *work) {
    struct wa_config cfg;

    wa_defaults(&cfg);
    wa_from_wire((const uint32_t *)wa_wire_buf, &cfg);
    wa_finish(&cfg);
    if (!wa_valid(&cfg)) {
        return;
    }
    wa_save(&cfg);
    wa_publish(&cfg);
}

static void wa_boot_work(struct k_work *work) {
    k_msleep(50);
#if IS_ENABLED(CONFIG_RETENTION_BOOT_MODE)
    bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
#endif
    sys_reboot(SYS_REBOOT_WARM);
}

static K_WORK_DEFINE(wa_apply_job, wa_apply_wire);
static K_WORK_DEFINE(wa_boot_job, wa_boot_work);

int wa_hid_cmd(const uint8_t *in, size_t len, uint8_t *out, size_t out_len) {
    if (len >= 1 && in[0] == WA_HID_REPORT_ID) {
        in++;
        len--;
    }
    if (len < 3 || out_len < WA_HID_REPORT_SIZE) {
        return -1;
    }
    memset(out, 0, WA_HID_REPORT_SIZE);

    const uint8_t op = in[0];
    const uint8_t idx = in[1];
    const uint8_t total = in[2];

    switch (op) {
    case WA_HID_OP_PING:
        out[0] = WA_HID_OK;
        out[1] = (uint8_t)(WA_VERSION & 0xFF);
        out[2] = (uint8_t)((WA_VERSION >> 8) & 0xFF);
        out[3] = WA_HID_CHUNKS;
        out[4] = WA_HID_CHUNK;
        return 0;
    case WA_HID_OP_GET: {
        struct wa_config cfg;
        uint32_t wire[WA_WIRE_WORDS];

        if (!wa_snapshot(&cfg)) {
            out[0] = WA_HID_ERR;
            return 0;
        }
        wa_to_wire(&cfg, wire);
        size_t off = (size_t)idx * WA_HID_CHUNK;
        if (off >= WA_WIRE_BYTES) {
            out[0] = WA_HID_ERR;
            return 0;
        }
        size_t n = MIN(WA_HID_CHUNK, WA_WIRE_BYTES - off);
        memcpy(&out[3], ((const uint8_t *)wire) + off, n);
        out[0] = WA_HID_OK;
        out[1] = idx;
        out[2] = total;
        return 0;
    }
    case WA_HID_OP_SET: {
        size_t off = (size_t)idx * WA_HID_CHUNK;
        if (off >= WA_WIRE_BYTES) {
            out[0] = WA_HID_ERR;
            return 0;
        }
        size_t n = MIN(WA_HID_CHUNK, WA_WIRE_BYTES - off);
        memcpy(wa_wire_buf + off, &in[3], n);
        if (idx + 1 >= total) {
            k_work_submit(&wa_apply_job);
        }
        out[0] = WA_HID_OK;
        out[1] = idx;
        return 0;
    }
    case WA_HID_OP_SAVE: {
        struct wa_config cfg;

        if (!wa_snapshot(&cfg) || wa_save(&cfg) < 0) {
            out[0] = WA_HID_ERR;
            return 0;
        }
        out[0] = WA_HID_OK;
        return 0;
    }
    case WA_HID_OP_RESET: {
        struct wa_config cfg;

        wa_defaults(&cfg);
        if (wa_save(&cfg) < 0) {
            out[0] = WA_HID_ERR;
            return 0;
        }
        wa_publish(&cfg);
        out[0] = WA_HID_OK;
        return 0;
    }
    case WA_HID_OP_BOOT:
        k_work_submit(&wa_boot_job);
        out[0] = WA_HID_OK;
        return 0;
    default:
        out[0] = WA_HID_ERR;
        return 0;
    }
}

/* ------------------------------------------------------------------------- */
/* CDC config channel                                                        */
/* ------------------------------------------------------------------------- */

#if DT_NODE_EXISTS(DT_NODELABEL(ufa_cfg_uart))
#define WA_HAS_CDC 1
static const struct device *const wa_uart = DEVICE_DT_GET(DT_NODELABEL(ufa_cfg_uart));

static void wa_puts(const char *text) {
    while (*text) {
        uart_poll_out(wa_uart, *text++);
    }
}

static void wa_put_int(int64_t value) {
    char buf[24];
    int pos = 0;
    bool neg = value < 0;

    if (neg) {
        value = -value;
    }
    do {
        buf[pos++] = (char)('0' + value % 10);
        value /= 10;
    } while (value != 0 && pos < (int)sizeof(buf));
    if (neg) {
        wa_puts("-");
    }
    while (pos > 0) {
        uart_poll_out(wa_uart, buf[--pos]);
    }
}

static void wa_put_q16(uint32_t q16) {
    static const uint32_t pow10[4] = {1000, 100, 10, 1};
    char digits[4];
    uint64_t whole = q16 >> 16;
    uint64_t frac = ((uint64_t)(q16 & 0xFFFF) * 10000 + 32768) >> 16;
    int len = 4;

    if (frac >= 10000) {
        whole++;
        frac = 0;
    }
    wa_put_int((int64_t)whole);
    if (frac == 0) {
        return;
    }
    for (int i = 0; i < 4; i++) {
        digits[i] = (char)('0' + (uint8_t)((frac / pow10[i]) % 10));
    }
    while (len > 1 && digits[len - 1] == '0') {
        len--;
    }
    uart_poll_out(wa_uart, '.');
    for (int i = 0; i < len; i++) {
        uart_poll_out(wa_uart, digits[i]);
    }
}

static void wa_print_cfg(void) {
    struct wa_config cfg;

    if (!wa_snapshot(&cfg)) {
        wa_puts("ERR busy\r\n");
        return;
    }
    wa_puts("CFG ");
    wa_put_int(WA_VERSION);
    wa_puts(" ");
    wa_put_int(cfg.mode);
    wa_puts(" ");
    wa_put_int(cfg.enabled);
    wa_puts(" ");
    wa_put_q16(cfg.cap_q16);
    wa_puts(" ");
    wa_put_q16(cfg.split_q16);
    wa_puts(" ");
    wa_put_q16(cfg.slope_q16);
    wa_puts(" ");
    wa_put_int(cfg.reverse);
    wa_puts(" ");
    wa_put_q16(cfg.sens_q16);
    wa_puts(" ");
    if (cfg.rate_q16 < 0) {
        wa_puts("-");
        wa_put_q16((uint32_t)(-cfg.rate_q16));
    } else {
        wa_put_q16((uint32_t)cfg.rate_q16);
    }
    wa_puts(" ");

    wa_put_q16(cfg.max_gain_q16);
    wa_puts(" ");
    wa_put_q16(cfg.decay_q16);
    wa_puts(" ");
    wa_put_int(cfg.decay_mode);
    wa_puts(" ");
    wa_put_q16(cfg.decay_thr1_q16);
    wa_puts(" ");
    wa_put_q16(cfg.decay_thr2_q16);
    wa_puts(" ");
    wa_put_q16(cfg.step_q16);
    wa_puts(" ");
    wa_put_q16(cfg.xp_t1_q16);
    wa_puts(" ");
    wa_put_q16(cfg.xp_t2_q16);
    wa_puts(" ");
    wa_put_q16(cfg.xp_accel_q16);
    wa_puts(" ");
    wa_put_q16(cfg.xp_speed_q16);
    wa_puts(" ");
    wa_put_q16(cfg.xp_maccel_q16);
    wa_puts(" ");
    wa_put_q16(cfg.xp_mspeed_q16);
    for (int i = 0; i < WA_POINTS; i++) {
        wa_puts(" ");
        wa_put_q16(cfg.dx[i]);
        wa_puts(" ");
        wa_put_q16(cfg.dy[i]);
    }
    for (int i = 0; i < WA_POINTS; i++) {
        wa_puts(" ");
        wa_put_q16(cfg.x[i]);
        wa_puts(" ");
        wa_put_q16(cfg.y[i]);
    }
    wa_puts("\r\n");
}

static void wa_skip(const char **p) {
    while (**p == ' ' || **p == '\t') {
        (*p)++;
    }
}

static bool wa_parse_num(const char **p, uint32_t *out) {
    const char *q = *p;
    uint64_t integer = 0;
    uint64_t frac = 0;
    uint64_t scale = 1;

    wa_skip(&q);
    if (*q == '+') {
        q++;
    }
    if (*q < '0' || *q > '9') {
        return false;
    }
    while (*q >= '0' && *q <= '9') {
        integer = integer * 10 + (uint64_t)(*q - '0');
        if (integer > (uint64_t)(WA_MAX_VALUE >> 16)) {
            return false;
        }
        q++;
    }
    if (*q == '.') {
        int digits = 0;
        q++;
        while (*q >= '0' && *q <= '9' && digits < 6) {
            frac = frac * 10 + (uint64_t)(*q - '0');
            scale *= 10;
            digits++;
            q++;
        }
        while (*q >= '0' && *q <= '9') {
            q++;
        }
    }
    uint64_t value = (integer << 16) + (frac << 16) / scale;
    if (value > (uint64_t)WA_MAX_VALUE) {
        return false;
    }
    *out = (uint32_t)value;
    *p = q;
    return true;
}

static bool wa_parse_conf(const char *line, struct wa_config *cfg) {
    const char *p = line + 4;
    uint32_t mode, enabled, cap, split, slope, rev, sens, max_gain, decay, dmod, dthr1, dthr2, stp;
    uint32_t xp_t1, xp_t2, xp_accel, xp_speed, xp_ma, xp_ms;
    uint32_t rate_raw;
    bool rate_neg = false;
    uint32_t xs[WA_POINTS], ys[WA_POINTS];
    uint32_t dxs[WA_POINTS], dys[WA_POINTS];

    if (!wa_parse_num(&p, &mode) || !wa_parse_num(&p, &enabled) || !wa_parse_num(&p, &cap) ||
        !wa_parse_num(&p, &split) || !wa_parse_num(&p, &slope) ||
        !wa_parse_num(&p, &rev) || !wa_parse_num(&p, &sens)) {
        return false;
    }
    if ((rev & 0xFFFF) != 0) {
        return false;
    }
    wa_skip(&p);
    if (*p == '-') {
        rate_neg = true;
        p++;
    }
    if (!wa_parse_num(&p, &rate_raw) || !wa_parse_num(&p, &max_gain) ||
        !wa_parse_num(&p, &decay) || !wa_parse_num(&p, &dmod) ||
        !wa_parse_num(&p, &dthr1) || !wa_parse_num(&p, &dthr2) ||
        !wa_parse_num(&p, &stp) || !wa_parse_num(&p, &xp_t1) ||
        !wa_parse_num(&p, &xp_t2) || !wa_parse_num(&p, &xp_accel) ||
        !wa_parse_num(&p, &xp_speed) || !wa_parse_num(&p, &xp_ma) ||
        !wa_parse_num(&p, &xp_ms)) {
        return false;
    }
    if ((mode & 0xFFFF) != 0) {
        return false;
    }
    if ((dmod & 0xFFFF) != 0) {
        return false;
    }
    if ((enabled & 0xFFFF) != 0) {
        return false;
    }
    for (int i = 0; i < WA_POINTS; i++) {
        if (!wa_parse_num(&p, &dxs[i]) || !wa_parse_num(&p, &dys[i])) {
            return false;
        }
    }
    for (int i = 0; i < WA_POINTS; i++) {
        if (!wa_parse_num(&p, &xs[i]) || !wa_parse_num(&p, &ys[i])) {
            return false;
        }
    }
    wa_skip(&p);
    if (*p != '\0') {
        return false;
    }
    cfg->mode = mode >> 16;
    cfg->enabled = (uint8_t)(enabled >> 16);
    cfg->cap_q16 = cap;
    cfg->split_q16 = split;
    cfg->slope_q16 = slope;
    cfg->reverse = rev >> 16;
    cfg->sens_q16 = sens;
    cfg->rate_q16 = rate_neg ? -(int32_t)rate_raw : (int32_t)rate_raw;

    cfg->max_gain_q16 = max_gain;
    cfg->decay_q16 = decay;
    cfg->decay_mode = dmod >> 16;
    cfg->decay_thr1_q16 = dthr1;
    cfg->decay_thr2_q16 = dthr2;
    cfg->step_q16 = stp;
    cfg->xp_t1_q16 = xp_t1;
    cfg->xp_t2_q16 = xp_t2;
    cfg->xp_accel_q16 = xp_accel;
    cfg->xp_speed_q16 = xp_speed;
    cfg->xp_maccel_q16 = xp_ma;
    cfg->xp_mspeed_q16 = xp_ms;
    for (int i = 0; i < WA_POINTS; i++) {
        cfg->x[i] = xs[i];
        cfg->y[i] = ys[i];
        cfg->dx[i] = dxs[i];
        cfg->dy[i] = dys[i];
    }
    wa_finish(cfg);
    return wa_valid(cfg);
}

static void wa_commit(struct wa_config *cfg) {
    wa_finish(cfg);
    if (!wa_valid(cfg)) {
        wa_puts("ERR range\r\n");
        return;
    }
    if (wa_save(cfg) < 0) {
        wa_puts("ERR save\r\n");
        return;
    }
    wa_publish(cfg);
    wa_puts("OK\r\n");
}

static void wa_line(char *line) {
    while (*line == ' ') {
        line++;
    }
    if (!strcmp(line, "PING")) {
        wa_puts("PONG\r\n");
    } else if (!strcmp(line, "INFO")) {
        wa_puts("UFA-WINACCEL 41 1 2000000000\r\n");
    } else if (!strcmp(line, "GET")) {
        wa_print_cfg();
    } else if (!strcmp(line, "SAVE")) {
        struct wa_config cfg;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
        } else if (wa_save(&cfg) < 0) {
            wa_puts("ERR save\r\n");
        } else {
            wa_puts("OK\r\n");
        }
    } else if (!strcmp(line, "RESET")) {
        struct wa_config cfg;

        wa_defaults(&cfg);
        if (wa_save(&cfg) < 0) {
            wa_puts("ERR save\r\n");
        } else {
            wa_publish(&cfg);
            wa_puts("OK\r\n");
        }
    } else if (!strncmp(line, "CONF ", 5)) {
        struct wa_config cfg;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
            return;
        }
        if (!wa_parse_conf(line, &cfg)) {
            wa_puts("ERR range\r\n");
        } else {
            wa_commit(&cfg);
        }
    } else if (!strcmp(line, "BOOT")) {
        wa_puts("OK\r\n");
        k_msleep(80);
#if IS_ENABLED(CONFIG_RETENTION_BOOT_MODE)
        bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
#endif
        sys_reboot(SYS_REBOOT_WARM);
    } else if (!strcmp(line, "HELP")) {
        wa_puts("PING | INFO | GET | CONF <enabled> <cap> <x0> <y0> ... | SAVE | RESET | BOOT\r\n");
    } else {
        wa_puts("ERR cmd\r\n");
    }
}

static void wa_cmd_thread(void *a, void *b, void *c) {
    char line[WA_MAX_LINE];
    int len = 0;

    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    while (!device_is_ready(wa_uart)) {
        k_msleep(100);
    }
    wa_puts("UFA-WINACCEL 41 ready\r\n");

    while (1) {
        uint8_t ch;

        if (uart_poll_in(wa_uart, &ch) != 0) {
            k_msleep(5);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (len > 0) {
                line[len] = '\0';
                k_mutex_lock(&wa_tx_mutex, K_FOREVER);
                wa_line(line);
                k_mutex_unlock(&wa_tx_mutex);
                len = 0;
            }
        } else if (len < (int)sizeof(line) - 1) {
            line[len++] = (char)ch;
        } else {
            len = 0;
        }
    }
}

static void wa_tel_thread(void *a, void *b, void *c) {
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    while (!device_is_ready(wa_uart)) {
        k_msleep(100);
    }
    while (1) {
        k_msleep(25);
        if (!g_cfg.enabled) {
            continue;
        }
        k_mutex_lock(&wa_tx_mutex, K_FOREVER);
        wa_puts("TEL ");
        wa_put_int(g_tel_v);
        wa_puts(" ");
        wa_put_q16(g_tel_gain);
        wa_puts("\r\n");
        k_mutex_unlock(&wa_tx_mutex);
    }
}

K_THREAD_STACK_DEFINE(wa_cmd_stack, 2560);
static struct k_thread wa_cmd_data;
K_THREAD_STACK_DEFINE(wa_tel_stack, 1024);
static struct k_thread wa_tel_data;

static int wa_start(void) {
    k_thread_create(&wa_cmd_data, wa_cmd_stack, K_THREAD_STACK_SIZEOF(wa_cmd_stack), wa_cmd_thread,
                    NULL, NULL, NULL, K_PRIO_PREEMPT(12), 0, K_NO_WAIT);
    k_thread_create(&wa_tel_data, wa_tel_stack, K_THREAD_STACK_SIZEOF(wa_tel_stack), wa_tel_thread,
                    NULL, NULL, NULL, K_PRIO_PREEMPT(13), 0, K_NO_WAIT);
    return 0;
}

SYS_INIT(wa_start, APPLICATION, 90);
#endif /* WA_HAS_CDC */
