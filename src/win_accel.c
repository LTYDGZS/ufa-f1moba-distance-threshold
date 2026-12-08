/*
 * UFA mouse acceleration - spline curve + multi-segment XP thresholds
 *
 * SPDX-License-Identifier: MIT
 *
 * Per report (both axes together):
 *
 *     mag   = sqrt(dx*dx + dy*dy)
 *     curve = spline5(mag)                       // base shape, 5 points
 *     accel = XP thresholds on x                 // multi-segment, 1..4 levels
 *     gain  = curve * accel
 *     out   = clamp(dx*gain), clamp(dy*gain)
 *
 * Threshold levels behave like nested DoMouseAccel calls: the highest threshold
 * the value exceeds selects that level's multiplier (each level REPLACES the
 * previous one, it is not multiplied).  1..4 levels are supported.
 *
 *   accel_mode 0  off
 *   accel_mode 1  x = this report's vector length
 *   accel_mode 2  x = accumulated distance since the last direction reversal
 *   accel_mode 3  fixed multiplier (level 1)
 *
 * Telemetry: while enabled, prints "TEL <speed> <gain>" every 25 ms.
 *
 * USB CDC protocol:
 *   PING
 *   INFO
 *   GET
 *   CONF <mode> <accel_mode> <n> <t1> <m1> ... <tn> <mn> <x0> <g0> ... <x4> <g4>
 *   SAVE / RESET / BOOT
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

#include "ufa_bz.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define WA_MAGIC 0x5741434Bu /* "WACK" */
#define WA_VERSION 20
#define WA_MAX_LINE 240
#define WA_POINTS 5
#define WA_MAX_LEVELS 4
#define WA_MAX_MULT_Q16 ((int64_t)65535 << 16)
#define WA_MAX_SPEED 2000000000u

struct wa_config {
    uint32_t magic;
    uint16_t version;
    uint8_t mode;       /* 0 off, 1 on */
    uint8_t accel_mode; /* 0 off, 1 speed, 2 distance, 3 fixed */
    uint8_t nlevels;    /* 1..4 */
    uint8_t reserved;
    uint32_t accel_q16;    /* acceleration */
    uint32_t accel_scale;  /* acceleration_scale */
    uint32_t accel_max_q16;/* acceleration_max */
    uint32_t threshold[WA_MAX_LEVELS];
    uint32_t mult_q16[WA_MAX_LEVELS];
    uint32_t curve_x[WA_POINTS];
    uint32_t curve_gain_q16[WA_POINTS];
    uint32_t bz_enabled;
    uint32_t bz_v_low;
    uint32_t bz_v_high;
    uint32_t bz_k_up;
    uint32_t bz_k_down;
    uint32_t bz_k_down_max;
    uint32_t bz_t_hold;
    uint32_t bz_z_min;
    uint32_t bz_z_max;
    uint32_t bz_up_rate;
    uint32_t bz_out_cap;
    uint32_t game_mode;
    uint32_t crc;
};

struct wa_state {
    uint32_t cfg_gen;
    int32_t rem_x;
    int32_t rem_y;
    uint64_t distance;
    int32_t last_dx;
    int32_t last_dy;
    uint64_t last_us;
    int64_t scale_q16;
    uint32_t slow_ms;
    bool have_x;
    bool have_y;
    int32_t pending_dx;
    int32_t pending_dy;
    struct wa_config cfg;
};

static struct wa_config g_cfg;
static volatile uint32_t g_cfg_seq;
static struct wa_state wa_states[CONFIG_ZMK_INPUT_PROCESSOR_WIN_ACCEL_MAX_LISTENERS];

static volatile uint32_t g_tel_speed;
static volatile uint32_t g_tel_gain_q16;
static volatile uint32_t g_tel_scale_q16;

#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z)
extern uint32_t ballistic_z_value(void);
extern uint32_t ballistic_z_speed(void);
#endif

K_MUTEX_DEFINE(wa_tx_mutex);

/* ------------------------------------------------------------------------- */
/* Configuration storage                                                     */
/* ------------------------------------------------------------------------- */

static uint32_t wa_calc_crc(const struct wa_config *cfg) {
    return crc32_ieee((const uint8_t *)cfg, offsetof(struct wa_config, crc));
}

static void wa_finish_config(struct wa_config *cfg) {
    cfg->magic = WA_MAGIC;
    cfg->version = WA_VERSION;
    cfg->reserved = 0;
    cfg->crc = wa_calc_crc(cfg);
}

static bool wa_gain_valid(uint32_t gain_q16) {
    return gain_q16 >= 1 && (int64_t)gain_q16 <= WA_MAX_MULT_Q16;
}

static bool wa_validate_fields(const struct wa_config *cfg) {
    if (cfg->mode > 1 || cfg->accel_mode > 3) {
        return false;
    }
    if (cfg->nlevels < 1 || cfg->nlevels > WA_MAX_LEVELS) {
        return false;
    }
    if (cfg->accel_scale > WA_MAX_SPEED) {
        return false;
    }
    if (cfg->accel_max_q16 < 65536 || (int64_t)cfg->accel_max_q16 > WA_MAX_MULT_Q16) {
        return false;
    }
    if ((int64_t)cfg->accel_q16 > WA_MAX_MULT_Q16) {
        return false;
    }
    for (int i = 0; i < cfg->nlevels; i++) {
        if (cfg->threshold[i] > WA_MAX_SPEED) {
            return false;
        }
        if (!wa_gain_valid(cfg->mult_q16[i])) {
            return false;
        }
        if (i > 0 && cfg->threshold[i] <= cfg->threshold[i - 1]) {
            return false;
        }
    }
    if (cfg->bz_z_min < 1 || cfg->bz_z_max > 100000 || cfg->bz_z_min >= cfg->bz_z_max) {
        return false;
    }
    if (cfg->bz_v_low >= cfg->bz_v_high) {
        return false;
    }
    if (cfg->bz_t_hold == 0 || cfg->bz_t_hold > 5000) {
        return false;
    }
    for (int i = 0; i < WA_POINTS; i++) {
        if (!wa_gain_valid(cfg->curve_gain_q16[i])) {
            return false;
        }
        if (cfg->curve_x[i] > WA_MAX_SPEED) {
            return false;
        }
        if (i > 0 && cfg->curve_x[i] <= cfg->curve_x[i - 1]) {
            return false;
        }
    }
    return true;
}

static bool wa_validate_stored(const struct wa_config *cfg) {
    if (cfg->magic != WA_MAGIC || cfg->version != WA_VERSION) {
        return false;
    }
    if (cfg->crc != wa_calc_crc(cfg)) {
        return false;
    }
    return wa_validate_fields(cfg);
}

static void wa_defaults(struct wa_config *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->mode = 1;
    cfg->accel_mode = 0;
    cfg->nlevels = 2;
    cfg->accel_q16 = 32768; /* 0.5 */
    cfg->accel_scale = 10;
    cfg->accel_max_q16 = 4 << 16;
    cfg->threshold[0] = 6;
    cfg->mult_q16[0] = 2 << 16;
    cfg->threshold[1] = 10;
    cfg->mult_q16[1] = 4 << 16;
    cfg->curve_x[0] = 0;
    cfg->curve_gain_q16[0] = 65536;
    cfg->curve_x[1] = 6;
    cfg->curve_gain_q16[1] = 2 * 65536;
    cfg->curve_x[2] = 10;
    cfg->curve_gain_q16[2] = 4 * 65536;
    cfg->curve_x[3] = 20;
    cfg->curve_gain_q16[3] = 4 * 65536;
    cfg->curve_x[4] = 40;
    cfg->curve_gain_q16[4] = 4 * 65536;
    cfg->bz_enabled = 1;
    cfg->bz_v_low = 3000;
    cfg->bz_v_high = 15000;
    cfg->bz_k_up = 500;
    cfg->bz_k_down = 2500;
    cfg->bz_k_down_max = 8000;
    cfg->bz_t_hold = 150;
    cfg->bz_z_min = 250;
    cfg->bz_z_max = 4000;
    cfg->bz_up_rate = 3000;
    cfg->bz_out_cap = 127;
    cfg->game_mode = 0;
    wa_finish_config(cfg);
}

volatile struct ufa_bz_params ufa_bz_cfg = {
    .enabled = 1, .v_low = 3000, .v_high = 15000, .k_up = 500, .k_down = 2500,
    .k_down_max = 8000, .t_hold = 150, .z_min = 250, .z_max = 4000,
    .up_rate = 3000, .out_cap = 127,
};

static void wa_publish_bz(const struct wa_config *cfg) {
    ufa_bz_cfg.enabled = cfg->bz_enabled;
    ufa_bz_cfg.v_low = cfg->bz_v_low;
    ufa_bz_cfg.v_high = cfg->bz_v_high;
    ufa_bz_cfg.k_up = cfg->bz_k_up;
    ufa_bz_cfg.k_down = cfg->bz_k_down;
    ufa_bz_cfg.k_down_max = cfg->bz_k_down_max;
    ufa_bz_cfg.t_hold = cfg->bz_t_hold;
    ufa_bz_cfg.z_min = cfg->bz_z_min;
    ufa_bz_cfg.z_max = cfg->bz_z_max;
    ufa_bz_cfg.up_rate = cfg->bz_up_rate;
    ufa_bz_cfg.out_cap = cfg->bz_out_cap;
}

static void wa_publish(const struct wa_config *cfg) {
    g_cfg_seq++;
    barrier_dmem_fence_full();
    memcpy(&g_cfg, cfg, sizeof(g_cfg));
    barrier_dmem_fence_full();
    wa_publish_bz(cfg);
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

static int wa_save_config(const struct wa_config *cfg) {
#if IS_ENABLED(CONFIG_SETTINGS)
    return settings_save_one("wa/cfg", cfg, sizeof(*cfg));
#else
    ARG_UNUSED(cfg);
    return 0;
#endif
}

static int wa_settings_load_cb(const char *name, size_t len, settings_read_cb read_cb,
                               void *cb_arg) {
    const char *next;
    struct wa_config cfg;

    if (!settings_name_steq(name, "cfg", &next) || next) {
        return -ENOENT;
    }
    if (len != sizeof(cfg)) {
        return -EINVAL;
    }
    if (read_cb(cb_arg, &cfg, sizeof(cfg)) < 0) {
        return -EIO;
    }
    if (!wa_validate_stored(&cfg)) {
        return -EINVAL;
    }
    wa_publish(&cfg);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(wa_cfg, "wa", NULL, wa_settings_load_cb, NULL, NULL);

/* ------------------------------------------------------------------------- */
/* Curve                                                                     */
/* ------------------------------------------------------------------------- */

static uint32_t wa_isqrt64(uint64_t value) {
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

static int64_t wa_curve_tangent(const struct wa_config *cfg, int i) {
    int64_t dy;
    int64_t dx;

    if (i <= 0) {
        dy = (int64_t)cfg->curve_gain_q16[1] - (int64_t)cfg->curve_gain_q16[0];
        dx = (int64_t)cfg->curve_x[1] - (int64_t)cfg->curve_x[0];
    } else if (i >= WA_POINTS - 1) {
        dy = (int64_t)cfg->curve_gain_q16[WA_POINTS - 1] -
             (int64_t)cfg->curve_gain_q16[WA_POINTS - 2];
        dx = (int64_t)cfg->curve_x[WA_POINTS - 1] - (int64_t)cfg->curve_x[WA_POINTS - 2];
    } else {
        dy = (int64_t)cfg->curve_gain_q16[i + 1] - (int64_t)cfg->curve_gain_q16[i - 1];
        dx = (int64_t)cfg->curve_x[i + 1] - (int64_t)cfg->curve_x[i - 1];
    }

    if (dx <= 0) {
        return 0;
    }
    return (dy << 16) / dx;
}

static int64_t wa_curve_gain(const struct wa_config *cfg, uint32_t speed) {
    if (speed <= cfg->curve_x[0]) {
        return cfg->curve_gain_q16[0];
    }
    if (speed >= cfg->curve_x[WA_POINTS - 1]) {
        return cfg->curve_gain_q16[WA_POINTS - 1];
    }

    int i = 0;

    while (i < WA_POINTS - 2 && speed >= cfg->curve_x[i + 1]) {
        i++;
    }

    int64_t x0 = cfg->curve_x[i];
    int64_t x1 = cfg->curve_x[i + 1];
    int64_t y0 = cfg->curve_gain_q16[i];
    int64_t y1 = cfg->curve_gain_q16[i + 1];
    int64_t span = x1 - x0;
    int64_t t = ((int64_t)(speed - x0) << 16) / span;
    int64_t t2 = (t * t) >> 16;
    int64_t t3 = (t2 * t) >> 16;
    int64_t h00 = (2 * t3) - (3 * t2) + 65536;
    int64_t h10 = t3 - (2 * t2) + t;
    int64_t h01 = (-2 * t3) + (3 * t2);
    int64_t h11 = t3 - t2;
    int64_t m0 = wa_curve_tangent(cfg, i);
    int64_t m1 = wa_curve_tangent(cfg, i + 1);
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
    if (out < 1) {
        out = 1;
    }
    if (out > WA_MAX_MULT_Q16) {
        out = WA_MAX_MULT_Q16;
    }
    return out;
}

/*
 * Smooth acceleration layer (1 + acceleration * (x / acceleration_scale)),
 * clamped to [1, acceleration_max].  Mode 3 is a constant multiplier.
 */
static int64_t wa_smooth_gain(const struct wa_config *cfg, uint64_t x) {
    int64_t gain;

    if (cfg->accel_mode == 0) {
        return 65536;
    }
    if (cfg->accel_mode == 3) {
        gain = (int64_t)cfg->accel_q16;
    } else {
        if (cfg->accel_scale == 0) {
            return 65536;
        }
        gain = 65536 + (int64_t)(((uint64_t)cfg->accel_q16 * x) / cfg->accel_scale);
    }

    if (gain < 65536) {
        gain = 65536;
    }
    if (gain > (int64_t)cfg->accel_max_q16) {
        gain = (int64_t)cfg->accel_max_q16;
    }
    if (gain > WA_MAX_MULT_Q16) {
        gain = WA_MAX_MULT_Q16;
    }
    return gain;
}

/*
 * Multi-segment XP thresholds, applied ON TOP of the smooth acceleration layer:
 * the highest threshold crossed selects that level's multiplier (replace, not
 * multiply).
 */
static int64_t wa_xp_gain(const struct wa_config *cfg, uint64_t x) {
    if (cfg->accel_mode == 0) {
        return 65536;
    }
    for (int i = cfg->nlevels - 1; i >= 0; i--) {
        if (cfg->threshold[i] > 0 && x > (uint64_t)cfg->threshold[i]) {
            return (int64_t)cfg->mult_q16[i];
        }
    }
    return 65536;
}

/* ------------------------------------------------------------------------- */
/* Scaling with compensation                                                 */
/* ------------------------------------------------------------------------- */

static int32_t wa_scale_value(int32_t value, int64_t gain_q16, int32_t *carry) {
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

/* ------------------------------------------------------------------------- */
/* Input processor                                                           */
/* ------------------------------------------------------------------------- */

static struct wa_state *wa_state_for(uint8_t index) {
    if (index >= ARRAY_SIZE(wa_states)) {
        index = 0;
    }
    return &wa_states[index];
}

static void wa_refresh_config(struct wa_state *st) {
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
    st->distance = 0;
    st->last_dx = 0;
    st->last_dy = 0;
    st->last_us = 0;
    st->scale_q16 = 65536;
    st->slow_ms = 0;
}

static int wa_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code != INPUT_REL_X && event->code != INPUT_REL_Y) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    struct wa_state *st = wa_state_for(state ? state->input_device_index : 0);

    wa_refresh_config(st);

    if (st->cfg.mode == 0) {
        st->have_x = false;
        st->have_y = false;
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_X) {
        st->pending_dx = CLAMP(event->value, -32767, 32767);
        st->have_x = true;
    } else {
        st->pending_dy = CLAMP(event->value, -32767, 32767);
        st->have_y = true;
    }
    event->value = 0;

    if (!event->sync) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t dx = st->have_x ? st->pending_dx : 0;
    int32_t dy = st->have_y ? st->pending_dy : 0;

    st->have_x = false;
    st->have_y = false;

    /*
     * A sync with no movement (button-only reports) must not run through the
     * scaling path: the sub-count carry would round a lone 0.5 into a 1-count
     * report, and the next empty sync would emit -1.  That produces a cursor
     * that keeps twitching while the mouse is idle, which many games answer by
     * leaving the pointer visible.  Leave the carry untouched and stay silent.
     */
    if (dx == 0 && dy == 0) {
        return ZMK_INPUT_PROC_STOP;
    }

    uint32_t magnitude = wa_isqrt64((int64_t)dx * dx + (int64_t)dy * dy);
    int64_t curve_q16 = wa_curve_gain(&st->cfg, magnitude);

    if ((int64_t)dx * st->last_dx + (int64_t)dy * st->last_dy < 0) {
        st->distance = 0;
    }
    st->last_dx = dx;
    st->last_dy = dy;

    if (st->cfg.accel_mode == 2) {
        st->distance += magnitude;
    }

    /*
     * The three modes are independent computations, not three ways to feed the
     * same formula:
     *   0 off       target = curve(mag)                       (curve only)
     *   1 speed     target = curve(mag) * smooth(mag) * xp(mag)
     *   2 distance  target = smooth(distance) * xp(distance)   (no curve)
     *   3 fixed     target = acceleration                      (constant)
     */
    int64_t gain_q16;

    if (st->cfg.accel_mode == 3) {
        gain_q16 = (int64_t)st->cfg.accel_q16;
    } else if (st->cfg.accel_mode == 2) {
        int64_t smooth_q16 = wa_smooth_gain(&st->cfg, st->distance);
        int64_t xp_q16 = wa_xp_gain(&st->cfg, st->distance);

        gain_q16 = (smooth_q16 * xp_q16) >> 16;
    } else if (st->cfg.accel_mode == 1) {
        int64_t smooth_q16 = wa_smooth_gain(&st->cfg, magnitude);
        int64_t xp_q16 = wa_xp_gain(&st->cfg, magnitude);

        gain_q16 = (curve_q16 * smooth_q16) >> 16;
        gain_q16 = (gain_q16 * xp_q16) >> 16;
    } else {
        gain_q16 = curve_q16;
    }

    if (gain_q16 < 1) {
        gain_q16 = 1;
    }

    /*
     * Scale state machine.
     *
     * The curve / acceleration / XP thresholds only produce a TARGET scale.
     * The applied scale S is a state that walks toward that target with
     * asymmetric rates: it climbs at up_rate (boosted by speed) and only
     * releases after the pointer has been slow for t_hold, with K_DOWN growing
     * the longer the slow motion lasts.  S is what scales both axes, so any
     * direction shares the same multiplier.
     */
    uint64_t now_us = k_ticks_to_us_floor64(k_uptime_ticks());
    uint32_t dt_ms = 1;

    if (st->last_us != 0 && now_us > st->last_us) {
        dt_ms = (uint32_t)MAX(1ULL, (now_us - st->last_us) / 1000ULL);
    }
    st->last_us = now_us;

    if (!ufa_bz_cfg.enabled) {
        st->scale_q16 = gain_q16;
    } else {
        int64_t target = gain_q16;
        int64_t s = st->scale_q16 != 0 ? st->scale_q16 : 65536;
        int64_t zmin_q16 = (int64_t)ufa_bz_cfg.z_min * 65536 / 1000;
        int64_t zmax_q16 = (int64_t)ufa_bz_cfg.z_max * 65536 / 1000;
        uint32_t v = ballistic_z_speed();

        if (target > s) {
            int64_t step = (int64_t)ufa_bz_cfg.up_rate * 65536 / 1000 * dt_ms / 1000;

            if (ufa_bz_cfg.v_high > 0 && v > ufa_bz_cfg.v_high) {
                int64_t boost = MIN(4, (int64_t)v * 1000 / (int64_t)ufa_bz_cfg.v_high);
                step = step * boost / 1000;
            }
            s += MAX(step, 1);
            if (s > target) {
                s = target;
            }
            st->slow_ms = 0;
        } else if (target < s) {
            if (v < ufa_bz_cfg.v_low) {
                st->slow_ms += dt_ms;
                if (st->slow_ms >= ufa_bz_cfg.t_hold) {
                    uint32_t over = st->slow_ms - ufa_bz_cfg.t_hold;
                    int64_t k = ufa_bz_cfg.k_down;

                    k += k * over / MAX(1U, ufa_bz_cfg.t_hold);
                    if (k > (int64_t)ufa_bz_cfg.k_down_max) {
                        k = ufa_bz_cfg.k_down_max;
                    }
                    int64_t step = k * 65536 / 1000 * dt_ms / 1000;

                    s -= MAX(step, 1);
                    if (s < target) {
                        s = target;
                    }
                }
            } else {
                st->slow_ms = 0;
            }
        } else {
            st->slow_ms = 0;
        }

        s = CLAMP(s, zmin_q16, zmax_q16);
        st->scale_q16 = s;
        gain_q16 = s;
    }

    g_tel_scale_q16 = (uint32_t)gain_q16;

    if (magnitude > 0) {
        int64_t limit_q16 = ((int64_t)32767 << 16) / magnitude;

        if (gain_q16 > limit_q16) {
            gain_q16 = limit_q16;
        }
    }

    g_tel_speed = magnitude;
    g_tel_gain_q16 = (uint32_t)gain_q16;

    int32_t out_x = wa_scale_value(dx, gain_q16, &st->rem_x);
    int32_t out_y = wa_scale_value(dy, gain_q16, &st->rem_y);

    /* Game-mode safety: a single report may not teleport the pointer out of a
     * clipped game window, which is what makes the desktop cursor reappear. */
    int32_t cap = (int32_t)ufa_bz_cfg.out_cap;

    if (g_cfg.game_mode != 0 && (cap == 0 || cap > 32)) {
        cap = 32;
    }

    if (cap > 0) {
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

static const struct zmk_input_processor_driver_api wa_driver_api = {
    .handle_event = wa_handle_event,
};

/* ------------------------------------------------------------------------- */
/* Serial configuration channel                                              */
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
    bool negative = value < 0;

    if (negative) {
        value = -value;
    }
    do {
        buf[pos++] = (char)('0' + (value % 10));
        value /= 10;
    } while (value != 0 && pos < (int)sizeof(buf));

    if (negative) {
        wa_puts("-");
    }
    while (pos > 0) {
        uart_poll_out(wa_uart, buf[--pos]);
    }
}

static void wa_put_gain(uint32_t gain_q16) {
    static const uint32_t pow10[4] = {1000, 100, 10, 1};
    char digits[4];
    uint64_t whole = gain_q16 >> 16;
    uint64_t frac = ((uint64_t)(gain_q16 & 0xFFFF) * 10000 + 32768) >> 16;
    int length = 4;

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
    while (length > 1 && digits[length - 1] == '0') {
        length--;
    }

    uart_poll_out(wa_uart, '.');
    for (int i = 0; i < length; i++) {
        uart_poll_out(wa_uart, digits[i]);
    }
}

static void wa_print_config(void) {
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
    wa_put_int(cfg.accel_mode);
    wa_puts(" ");
    wa_put_int(cfg.nlevels);
    wa_puts(" ");
    wa_put_gain(cfg.accel_q16);
    wa_puts(" ");
    wa_put_int(cfg.accel_scale);
    wa_puts(" ");
    wa_put_gain(cfg.accel_max_q16);

    for (int i = 0; i < cfg.nlevels; i++) {
        wa_puts(" ");
        wa_put_int(cfg.threshold[i]);
        wa_puts(" ");
        wa_put_gain(cfg.mult_q16[i]);
    }
    for (int i = 0; i < WA_POINTS; i++) {
        wa_puts(" ");
        wa_put_int(cfg.curve_x[i]);
        wa_puts(" ");
        wa_put_gain(cfg.curve_gain_q16[i]);
    }
    wa_puts("\r\n");
}

static void wa_skip_spaces(const char **cursor) {
    while (**cursor == ' ' || **cursor == '\t') {
        (*cursor)++;
    }
}

static bool wa_parse_int(const char **cursor, int64_t *out) {
    const char *p = *cursor;
    int64_t value = 0;

    wa_skip_spaces(&p);
    if (*p == '+') {
        p++;
    }
    if (*p < '0' || *p > '9') {
        return false;
    }
    while (*p >= '0' && *p <= '9') {
        value = value * 10 + (*p - '0');
        if (value > (int64_t)WA_MAX_SPEED) {
            return false;
        }
        p++;
    }
    *out = value;
    *cursor = p;
    return true;
}

static bool wa_parse_gain(const char **cursor, uint32_t *out) {
    const char *p = *cursor;
    uint64_t integer = 0;
    uint64_t fraction = 0;
    uint64_t scale = 1;

    wa_skip_spaces(&p);
    if (*p == '+') {
        p++;
    }
    if (*p < '0' || *p > '9') {
        return false;
    }
    while (*p >= '0' && *p <= '9') {
        integer = integer * 10 + (uint64_t)(*p - '0');
        if (integer > (uint64_t)(WA_MAX_MULT_Q16 >> 16)) {
            return false;
        }
        p++;
    }
    if (*p == '.') {
        int digits = 0;
        p++;
        while (*p >= '0' && *p <= '9' && digits < 6) {
            fraction = fraction * 10 + (uint64_t)(*p - '0');
            scale *= 10;
            digits++;
            p++;
        }
        while (*p >= '0' && *p <= '9') {
            p++;
        }
    }

    uint64_t value = (integer << 16) + (fraction << 16) / scale;
    if (value < 1 || (int64_t)value > WA_MAX_MULT_Q16) {
        return false;
    }
    *out = (uint32_t)value;
    *cursor = p;
    return true;
}

static int wa_parse_conf(const char *line, struct wa_config *cfg) {
    const char *p = line + 4;
    int64_t mode;
    int64_t accel_mode;
    int64_t nlevels;
    uint32_t accel;
    int64_t accel_scale;
    uint32_t accel_max;
    uint32_t bz_saved[11];

    bz_saved[0] = cfg->bz_enabled;
    bz_saved[1] = cfg->bz_v_low;
    bz_saved[2] = cfg->bz_v_high;
    bz_saved[3] = cfg->bz_k_up;
    bz_saved[4] = cfg->bz_k_down;
    bz_saved[5] = cfg->bz_k_down_max;
    bz_saved[6] = cfg->bz_t_hold;
    bz_saved[7] = cfg->bz_z_min;
    bz_saved[8] = cfg->bz_z_max;
    bz_saved[9] = cfg->bz_up_rate;
    bz_saved[10] = cfg->bz_out_cap;

    if (!wa_parse_int(&p, &mode) || !wa_parse_int(&p, &accel_mode) ||
        !wa_parse_int(&p, &nlevels) || !wa_parse_gain(&p, &accel) ||
        !wa_parse_int(&p, &accel_scale) || !wa_parse_gain(&p, &accel_max)) {
        return -EINVAL;
    }
    if (mode < 0 || mode > 1 || accel_mode < 0 || accel_mode > 3 ||
        nlevels < 1 || nlevels > WA_MAX_LEVELS) {
        return -EINVAL;
    }

    memset(cfg, 0, sizeof(*cfg));
    cfg->mode = (uint8_t)mode;
    cfg->accel_mode = (uint8_t)accel_mode;
    cfg->nlevels = (uint8_t)nlevels;
    cfg->accel_q16 = accel;
    cfg->accel_scale = (uint32_t)accel_scale;
    cfg->accel_max_q16 = accel_max;

    for (int i = 0; i < nlevels; i++) {
        int64_t t;

        if (!wa_parse_int(&p, &t)) {
            return -EINVAL;
        }
        cfg->threshold[i] = (uint32_t)t;
        if (!wa_parse_gain(&p, &cfg->mult_q16[i])) {
            return -EINVAL;
        }
    }

    for (int i = 0; i < WA_POINTS; i++) {
        int64_t x;

        if (!wa_parse_int(&p, &x)) {
            return -EINVAL;
        }
        cfg->curve_x[i] = (uint32_t)x;
        if (!wa_parse_gain(&p, &cfg->curve_gain_q16[i])) {
            return -EINVAL;
        }
    }

    wa_skip_spaces(&p);
    if (*p != '\0') {
        return -EINVAL;
    }

    cfg->bz_enabled = bz_saved[0];
    cfg->bz_v_low = bz_saved[1];
    cfg->bz_v_high = bz_saved[2];
    cfg->bz_k_up = bz_saved[3];
    cfg->bz_k_down = bz_saved[4];
    cfg->bz_k_down_max = bz_saved[5];
    cfg->bz_t_hold = bz_saved[6];
    cfg->bz_z_min = bz_saved[7];
    cfg->bz_z_max = bz_saved[8];
    cfg->bz_up_rate = bz_saved[9];
    cfg->bz_out_cap = bz_saved[10];

    wa_finish_config(cfg);
    return wa_validate_fields(cfg) ? 0 : -EINVAL;
}

static void wa_commit(struct wa_config *cfg) {
    wa_finish_config(cfg);
    if (!wa_validate_fields(cfg)) {
        wa_puts("ERR range\r\n");
        return;
    }
    if (wa_save_config(cfg) < 0) {
        wa_puts("ERR save\r\n");
        return;
    }
    wa_publish(cfg);
    wa_puts("OK\r\n");
}

static void wa_process_line(char *line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }

    if (!strcmp(line, "PING")) {
        wa_puts("PONG\r\n");
    } else if (!strcmp(line, "INFO")) {
        wa_puts("UFA-WINACCEL 20 5 2000000000\r\n");
    } else if (!strcmp(line, "GET")) {
        wa_print_config();
    } else if (!strcmp(line, "GETM")) {
        wa_puts("GM ");
        wa_put_int(g_cfg.game_mode);
        wa_puts("\r\n");
    } else if (!strncmp(line, "GM ", 3)) {
        struct wa_config cfg;
        const char *p = line + 2;
        int64_t v;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
        } else if (!wa_parse_int(&p, &v)) {
            wa_puts("ERR range\r\n");
        } else {
            cfg.game_mode = (uint32_t)MIN(v, 1);
            wa_commit(&cfg);
        }
    } else if (!strcmp(line, "GETZ")) {
        struct wa_config cfg;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
        } else {
            wa_puts("BZ ");
            wa_put_int(cfg.bz_enabled);
            wa_puts(" ");
            wa_put_int(cfg.bz_v_low);
            wa_puts(" ");
            wa_put_int(cfg.bz_v_high);
            wa_puts(" ");
            wa_put_int(cfg.bz_k_up);
            wa_puts(" ");
            wa_put_int(cfg.bz_k_down);
            wa_puts(" ");
            wa_put_int(cfg.bz_k_down_max);
            wa_puts(" ");
            wa_put_int(cfg.bz_t_hold);
            wa_puts(" ");
            wa_put_int(cfg.bz_z_min);
            wa_puts(" ");
            wa_put_int(cfg.bz_z_max);
            wa_puts(" ");
            wa_put_int(cfg.bz_up_rate);
            wa_puts(" ");
            wa_put_int(cfg.bz_out_cap);
            wa_puts("\r\n");
        }
    } else if (!strncmp(line, "ZC ", 3)) {
        struct wa_config cfg;
        const char *p = line + 2;
        int64_t v[11];

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
            return;
        }
        bool ok = true;

        for (int i = 0; i < 11; i++) {
            if (!wa_parse_int(&p, &v[i])) {
                ok = false;
                break;
            }
        }
        if (!ok) {
            wa_puts("ERR range\r\n");
        } else {
            cfg.bz_enabled = (uint32_t)v[0];
            cfg.bz_v_low = (uint32_t)v[1];
            cfg.bz_v_high = (uint32_t)v[2];
            cfg.bz_k_up = (uint32_t)v[3];
            cfg.bz_k_down = (uint32_t)v[4];
            cfg.bz_k_down_max = (uint32_t)v[5];
            cfg.bz_t_hold = (uint32_t)v[6];
            cfg.bz_z_min = (uint32_t)v[7];
            cfg.bz_z_max = (uint32_t)v[8];
            cfg.bz_up_rate = (uint32_t)v[9];
            cfg.bz_out_cap = (uint32_t)v[10];
            wa_commit(&cfg);
        }
    } else if (!strcmp(line, "SAVE")) {
        struct wa_config cfg;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
        } else if (wa_save_config(&cfg) < 0) {
            wa_puts("ERR save\r\n");
        } else {
            wa_puts("OK\r\n");
        }
    } else if (!strcmp(line, "RESET")) {
        struct wa_config cfg;

        wa_defaults(&cfg);
        if (wa_save_config(&cfg) < 0) {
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
        int rc = wa_parse_conf(line, &cfg);

        if (rc < 0) {
            wa_puts("ERR range\r\n");
        } else {
            wa_commit(&cfg);
        }
    } else if (!strcmp(line, "BOOT")) {
        wa_puts("OK\r\n");
        k_msleep(80);
#if IS_ENABLED(CONFIG_RETENTION_BOOT_MODE)
        bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
        sys_reboot(SYS_REBOOT_WARM);
#else
        sys_reboot(SYS_REBOOT_WARM);
#endif
    } else if (!strcmp(line, "HELP")) {
        wa_puts("PING | INFO | GET | CONF <mode> <amode> <n> <accel> <ascale> <amax> <t1> <m1> ... <x0> <g0> ... | "
                "SAVE | RESET | BOOT\r\n");
    } else {
        wa_puts("ERR cmd\r\n");
    }
}

static void wa_cmd_thread(void *unused1, void *unused2, void *unused3) {
    char line[WA_MAX_LINE];
    int length = 0;

    ARG_UNUSED(unused1);
    ARG_UNUSED(unused2);
    ARG_UNUSED(unused3);

    while (!device_is_ready(wa_uart)) {
        k_msleep(100);
    }
    wa_puts("UFA-WINACCEL 20 ready\r\n");

    while (1) {
        uint8_t ch;

        if (uart_poll_in(wa_uart, &ch) != 0) {
            k_msleep(5);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (length > 0) {
                line[length] = '\0';
                k_mutex_lock(&wa_tx_mutex, K_FOREVER);
                wa_process_line(line);
                k_mutex_unlock(&wa_tx_mutex);
                length = 0;
            }
        } else if (length < (int)sizeof(line) - 1) {
            line[length++] = (char)ch;
        } else {
            length = 0;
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
        if (g_cfg.mode == 0 || g_cfg.game_mode != 0) {
            continue;
        }
        k_mutex_lock(&wa_tx_mutex, K_FOREVER);
        wa_puts("TEL ");
        wa_put_int(g_tel_speed);
        wa_puts(" ");
        wa_put_gain(g_tel_gain_q16);
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z)
        /* Z and v are milli-units, not Q16, so print them as plain integers. */
        wa_puts(" ");
        wa_put_int(ballistic_z_value());
        wa_puts(" ");
        wa_put_int(ballistic_z_speed());
#endif
        wa_puts("\r\n");
        k_mutex_unlock(&wa_tx_mutex);
    }
}

K_THREAD_STACK_DEFINE(wa_cmd_stack, 2560);
static struct k_thread wa_cmd_thread_data;
K_THREAD_STACK_DEFINE(wa_tel_stack, 1024);
static struct k_thread wa_tel_thread_data;

static int wa_cmd_start(void) {
    k_thread_create(&wa_cmd_thread_data, wa_cmd_stack, K_THREAD_STACK_SIZEOF(wa_cmd_stack),
                    wa_cmd_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(12), 0, K_NO_WAIT);
    k_thread_create(&wa_tel_thread_data, wa_tel_stack, K_THREAD_STACK_SIZEOF(wa_tel_stack),
                    wa_tel_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(13), 0, K_NO_WAIT);
    return 0;
}

SYS_INIT(wa_cmd_start, APPLICATION, 90);
#endif /* WA_HAS_CDC */

/* ------------------------------------------------------------------------- */
/* Device init                                                               */
/* ------------------------------------------------------------------------- */

static int wa_init(const struct device *dev) {
    ARG_UNUSED(dev);

    struct wa_config cfg;

    wa_defaults(&cfg);
    wa_publish(&cfg);
    return 0;
}

#define WA_INST(n)                                                                                 \
    DEVICE_DT_INST_DEFINE(n, wa_init, NULL, NULL, NULL, POST_KERNEL,                               \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &wa_driver_api);

DT_INST_FOREACH_STATUS_OKAY(WA_INST)
