/*
 * UFA threshold scale state machine
 *
 * SPDX-License-Identifier: MIT
 *
 * A single input processor between the PAW3395 driver and the HID report.
 * It senses the physical speed of every report, runs a scale state machine
 * and scales both axes by the same factor.
 *
 *   v = sqrt(dx^2 + dy^2) / dt              counts per millisecond
 *
 *   v < T1                 S = 1.0          strict 1:1, no scaling at all
 *   v >= T1 (mode 1)       target = M1
 *   v >= T2 (mode 2)       target = M2      (T2 >= T1)
 *
 * The applied scale S is a state, not the raw target:
 *
 *   if (S < target)  S += mouseaccel * (target - S) * dt      (ramp up)
 *   S never exceeds target, and drops straight back to 1.0 the moment the
 *   speed falls below T1, so slow aiming is untouched.
 *
 * Everything is one multiplier for the vector, so diagonal / circular motion
 * uses exactly the same mechanism as axis motion - no per-axis diverging.
 *
 * All parameters are decimal and have no artificial upper bound.
 *
 * CDC protocol (115200 8N1):
 *   PING
 *   INFO    -> UFA-WINACCEL 26 1 2000000000
 *   GET     -> CFG 21 <mode> <t1> <t2> <m1> <m2> <accel>
 *   CONF <mode> <t1> <t2> <m1> <m2> <accel>       -> OK / ERR range
 *   SAVE / RESET / BOOT / HELP
 *
 * Telemetry: "TEL <v_milli> <S_hex>" every 25 ms for the config tool.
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

#include "ufa_zoom.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define WA_MAGIC 0x57414354u /* "WACT" */
#define WA_VERSION 26
#define WA_MAX_LINE 160
#define WA_MAX_VALUE 2000000000
#define ZOOM_UNIT (1 << 16) /* zoom factor 1.0 */

struct wa_config {
    uint32_t magic;
    uint16_t version;
    uint8_t enabled;  /* 0 off, 1 on */
    uint8_t nlevels;  /* 1..4 */
    uint8_t reverse_mode; /* 0: linear then curve, 1: curve then linear */
    uint32_t thr_q16[4];
    uint32_t a_q16[4];  /* gain at the threshold */
    uint32_t b_q16[4];  /* gain at the high-speed end */
    uint32_t shape[4];  /* 0=.5  1=linear  2=square  3=cube */
    uint32_t db_in_q16; /* dead band entering the curve region */
    uint32_t db_out_q16;/* dead band leaving it (separately adjustable) */
    uint32_t cap_q16;   /* per-report output cap in counts, 0 = off */
    uint32_t zoom_enabled;
    uint32_t zoom_x[5];
    uint32_t zoom_y[5];
    uint32_t crc;
};

struct wa_state {
    uint32_t cfg_gen;
    uint64_t last_us;
    int32_t zoom_factor_q16; /* the state machine variable, 1.0 = 65536 */
    int32_t rem_x;
    int32_t rem_y;
    bool have_x;
    bool have_y;
    int32_t dx;
    int32_t dy;
    bool in_thr;
    uint8_t level_mask;
    int active_level;
    struct wa_config cfg;
};

static struct wa_config g_cfg;
static volatile uint32_t g_cfg_seq;
static struct wa_state wa_states[CONFIG_ZMK_INPUT_PROCESSOR_WIN_ACCEL_MAX_LISTENERS];

static volatile uint32_t g_tel_v;
static volatile int32_t g_zoom_factor_q16 = 1 << 16;
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE)
extern int32_t zoom_state_factor(void);
extern int32_t zoom_state_step(void);
extern int32_t zoom_state_map(uint32_t v_q16);
#endif

K_MUTEX_DEFINE(wa_tx_mutex);

/* ------------------------------------------------------------------------- */
/* helpers                                                                   */
/* ------------------------------------------------------------------------- */

static uint32_t wa_calc_crc(const struct wa_config *cfg) {
    return crc32_ieee((const uint8_t *)cfg, offsetof(struct wa_config, crc));
}

static void wa_finish(struct wa_config *cfg) {
    cfg->magic = WA_MAGIC;
    cfg->version = WA_VERSION;
    cfg->crc = wa_calc_crc(cfg);
}

static bool wa_valid(const struct wa_config *cfg) {
    if (cfg->enabled > 1 || cfg->reverse_mode > 1 || cfg->nlevels < 1 || cfg->nlevels > 4) {
        return false;
    }
    for (int i = 0; i < cfg->nlevels; i++) {
        if (cfg->a_q16[i] == 0 || cfg->b_q16[i] == 0) {
            return false;
        }
        if (cfg->shape[i] > 3) {
            return false;
        }
        if (i > 0 && cfg->thr_q16[i] < cfg->thr_q16[i - 1]) {
            return false;
        }
    }
    if (cfg->zoom_enabled > 1) {
        return false;
    }
    for (int i = 0; i < 5; i++) {
        if (cfg->zoom_y[i] < 1) {
            return false;
        }
        if (i > 0 && cfg->zoom_x[i] <= cfg->zoom_x[i - 1]) {
            return false;
        }
    }
    return true;
}

static void wa_defaults(struct wa_config *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->enabled = 1;
    cfg->nlevels = 2;
    cfg->reverse_mode = 0;
    cfg->thr_q16[0] = 6 << 16;
    cfg->a_q16[0] = 2 << 16;
    cfg->b_q16[0] = 6 << 16;
    cfg->shape[0] = 2;
    cfg->thr_q16[1] = 10 << 16;
    cfg->a_q16[1] = 4 << 16;
    cfg->b_q16[1] = 8 << 16;
    cfg->shape[1] = 2;
    cfg->db_in_q16 = 1 << 16;
    cfg->db_out_q16 = 1 << 16;
    cfg->cap_q16 = 0;
    cfg->zoom_enabled = 1;
    cfg->zoom_x[0] = 0;
    cfg->zoom_y[0] = 1 << 16;
    cfg->zoom_x[1] = 6 << 16;
    cfg->zoom_y[1] = 1 << 16;
    cfg->zoom_x[2] = 10 << 16;
    cfg->zoom_y[2] = 2 << 16;
    cfg->zoom_x[3] = 20 << 16;
    cfg->zoom_y[3] = 4 << 16;
    cfg->zoom_x[4] = 40 << 16;
    cfg->zoom_y[4] = 6 << 16;
    wa_finish(cfg);
}

static void wa_publish_zoom(const struct wa_config *cfg) {
    ufa_zoom_cfg.enabled = cfg->zoom_enabled;
    for (int i = 0; i < 5; i++) {
        ufa_zoom_cfg.x[i] = cfg->zoom_x[i];
        ufa_zoom_cfg.y[i] = cfg->zoom_y[i];
    }
}

static void wa_publish(const struct wa_config *cfg) {
    g_cfg_seq++;
    barrier_dmem_fence_full();
    memcpy(&g_cfg, cfg, sizeof(g_cfg));
    barrier_dmem_fence_full();
    wa_publish_zoom(cfg);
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
    if (cfg.magic != WA_MAGIC || cfg.version != WA_VERSION || cfg.crc != wa_calc_crc(&cfg) ||
        !wa_valid(&cfg)) {
        return -EINVAL;
    }
    wa_publish(&cfg);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(wa_cfg, "wa", NULL, wa_load_cb, NULL, NULL);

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

/* Q16 scaling with a small signed carry so fractions do not get lost. */
static int32_t wa_scale(int32_t value, int32_t scale_q16, int32_t *carry) {
    int64_t scaled = (int64_t)value * scale_q16 + *carry;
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
/* state machine                                                             */
/* ------------------------------------------------------------------------- */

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
    st->zoom_factor_q16 = ZOOM_UNIT;
    st->rem_x = 0;
    st->rem_y = 0;
}

/* ------------------------------------------------------------------------- */
/* zoom-factor state machine                                                 */
/* ------------------------------------------------------------------------- */

/*
 * States are implicit in zoom_factor_q16:
 *
 *   REST       zoom_factor = 1.0, v below T1: strict 1:1
 *   CLIMB      v >= T1, zoom_factor < target: move a fraction of the gap
 *   HOLD       v >= T1, zoom_factor == target: stay exactly on target
 *   SETTLE     v >= T1, zoom_factor > target: snap down to target
 *
 * A report below T1 always lands in REST, so slow aiming is never scaled.
 */
static void zoom_reset(struct wa_state *st) { st->zoom_factor_q16 = ZOOM_UNIT; }

/* t in [0,65536] raised to the configured shape */
static int32_t zoom_shape(int32_t t_q16, uint32_t shape) {
    int64_t a = (int64_t)t_q16 * 65536 >> 16; /* 0..65536 */
    int64_t v;

    switch (shape) {
    case 0: { /* sqrt */
        uint64_t x = (uint64_t)(a << 16);
        uint64_t r = 0;
        uint64_t bit = 1ULL << 62;

        while (bit > x) {
            bit >>= 2;
        }
        while (bit) {
            if (x >= r + bit) {
                x -= r + bit;
                r = (r >> 1) + bit;
            } else {
                r >>= 1;
            }
            bit >>= 2;
        }
        return (int32_t)(r >> 8);
    }
    case 2:
        v = (a * a) >> 16;
        return (int32_t)v;
    case 3:
        v = (a * a >> 16) * a >> 16;
        return (int32_t)v;
    default:
        return (int32_t)a;
    }
}

static int32_t zoom_curve_gain(const struct wa_config *cfg, int level, uint32_t v_q16,
                               int32_t ref_q16) {
    const int32_t thr = (int32_t)cfg->thr_q16[level];
    int64_t span = (int64_t)ref_q16 - thr;

    if (span < (1 << 16)) {
        span = 1 << 16;
    }
    int32_t t = (int32_t)CLAMP(((int64_t)((int32_t)v_q16 - thr) << 16) / span, 0, 65536);
    int32_t shaped = zoom_shape(t, cfg->shape[level]);
    int32_t a = (int32_t)cfg->a_q16[level];
    int32_t b = (int32_t)cfg->b_q16[level];

    return a + (int32_t)(((int64_t)(b - a) * shaped) >> 16);
}

static int32_t zoom_update(struct wa_state *st, const struct wa_config *cfg, uint32_t v_q16,
                           uint32_t dt_ms) {
    ARG_UNUSED(dt_ms);

    const int32_t t0 = (int32_t)cfg->thr_q16[0];
    const int32_t db_in = (int32_t)cfg->db_in_q16;
    const int32_t db_out = (int32_t)cfg->db_out_q16;

    /* dead band between the two characteristic curves */
    if (!st->in_thr) {
        if (v_q16 > t0 + db_in) {
            st->in_thr = true;
            st->active_level = -1;
        }
    } else if (v_q16 < t0 - db_out) {
        st->in_thr = false;
        st->active_level = -1;
        st->level_mask = 0;
    }

    int32_t zf;
    const int32_t REF = 40 << 16;

    if (!cfg->reverse_mode) {
        /* normal: linear curve first, then the threshold's nonlinear curve */
        if (!st->in_thr) {
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE)
            zf = zoom_state_map(v_q16);
#else
            zf = 65536;
#endif
        } else {
            int best = -1;

            for (int i = 0; i < cfg->nlevels; i++) {
                bool active = (st->level_mask >> i) & 1;
                const int32_t t = (int32_t)cfg->thr_q16[i];

                if (!active) {
                    if (v_q16 > t + db_in) {
                        active = true;
                        st->level_mask |= (uint8_t)(1U << i);
                    }
                } else if (v_q16 < t - db_out) {
                    active = false;
                    st->level_mask &= (uint8_t)~(1U << i);
                }
                if (active && i > best) {
                    best = i;
                }
            }
            zf = (best < 0) ? 65536 : zoom_curve_gain(cfg, best, v_q16, REF);
        }
    } else {
        /* reverse: the nonlinear curve opens the movement, then the linear
         * (draggable) curve takes over past the threshold */
        if (!st->in_thr) {
            /* nonlinear from 0 up to the first threshold */
            int64_t span = (int64_t)t0;
            int32_t t;
            int32_t a = (int32_t)cfg->a_q16[0];
            int32_t b = (int32_t)cfg->b_q16[0];

            if (span < (1 << 16)) {
                span = 1 << 16;
            }
            t = (int32_t)CLAMP(((int64_t)v_q16 << 16) / span, 0, 65536);
            zf = a + (int32_t)(((int64_t)(b - a) * zoom_shape(t, cfg->shape[0])) >> 16);
        } else {
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE)
            zf = zoom_state_map(v_q16);
#else
            zf = 65536;
#endif
        }
    }

    if (zf < 65536) {
        zf = 65536;
    }
    st->zoom_factor_q16 = zf;
    st->active_level = st->in_thr ? st->active_level : -1;
    return zf;
}

static int wa_handle(const struct device *dev, struct input_event *event, uint32_t param1,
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

    uint64_t now = k_ticks_to_us_floor64(k_uptime_ticks());
    uint64_t dt_us = (st->last_us && now > st->last_us) ? (now - st->last_us) : 1000;

    st->last_us = now;

    if (dt_us < 200) {
        dt_us = 200; /* guard against absurd speed on bursty reports */
    }

    uint32_t mag = wa_isqrt((int64_t)dx * dx + (int64_t)dy * dy);

    if (mag == 0) {
        return ZMK_INPUT_PROC_STOP;
    }

    /* v in Q16 counts per millisecond */
    uint64_t v_q16 = ((uint64_t)mag << 16) * 1000 / dt_us;
    uint32_t dt_ms = (uint32_t)(dt_us / 1000);

    if (dt_ms == 0) {
        dt_ms = 1;
    }

    int32_t zoom_factor = zoom_update(st, &st->cfg, (uint32_t)v_q16, dt_ms);

    g_tel_v = (uint32_t)(v_q16 >> 16);
    g_zoom_factor_q16 = (uint32_t)zoom_factor;

    int32_t out_x = wa_scale(dx, zoom_factor, &st->rem_x);
    int32_t out_y = wa_scale(dy, zoom_factor, &st->rem_y);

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
/* CDC configuration channel                                                 */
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
    wa_put_int(cfg.enabled);
    wa_puts(" ");
    wa_put_int(cfg.nlevels);
    wa_puts(" ");
    wa_put_int(cfg.reverse_mode);
    wa_puts(" ");
    wa_put_q16(cfg.db_in_q16);
    wa_puts(" ");
    wa_put_q16(cfg.db_out_q16);
    wa_puts(" ");
    wa_put_q16(cfg.cap_q16);
    for (int i = 0; i < cfg.nlevels; i++) {
        wa_puts(" ");
        wa_put_q16(cfg.thr_q16[i]);
        wa_puts(" ");
        wa_put_q16(cfg.a_q16[i]);
        wa_puts(" ");
        wa_put_q16(cfg.b_q16[i]);
        wa_puts(" ");
        wa_put_int(cfg.shape[i]);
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
    uint32_t enabled, nlevels, rev, db_in, db_out, cap;

    if (!wa_parse_num(&p, &enabled) || !wa_parse_num(&p, &nlevels) ||
        !wa_parse_num(&p, &rev) || !wa_parse_num(&p, &db_in) ||
        !wa_parse_num(&p, &db_out) || !wa_parse_num(&p, &cap)) {
        return false;
    }
    if ((enabled & 0xFFFF) != 0 || (nlevels & 0xFFFF) != 0 || (rev & 0xFFFF) != 0) {
        return false;
    }
    enabled >>= 16;
    nlevels >>= 16;
    rev >>= 16;
    if (nlevels < 1 || nlevels > 4) {
        return false;
    }

    uint32_t thr[4] = {0}, a[4] = {0}, b[4] = {0}, shape[4] = {0};

    for (uint32_t i = 0; i < nlevels; i++) {
        uint32_t sv;

        if (!wa_parse_num(&p, &thr[i]) || !wa_parse_num(&p, &a[i]) ||
            !wa_parse_num(&p, &b[i]) || !wa_parse_num(&p, &sv) || (sv & 0xFFFF) != 0) {
            return false;
        }
        shape[i] = sv >> 16;
    }
    wa_skip(&p);
    if (*p != '\0') {
        return false;
    }

    cfg->enabled = (uint8_t)enabled;
    cfg->nlevels = (uint8_t)nlevels;
    cfg->reverse_mode = (uint8_t)rev;
    cfg->db_in_q16 = db_in;
    cfg->db_out_q16 = db_out;
    cfg->cap_q16 = cap;
    for (int i = 0; i < 4; i++) {
        cfg->thr_q16[i] = thr[i];
        cfg->a_q16[i] = a[i];
        cfg->b_q16[i] = b[i];
        cfg->shape[i] = shape[i];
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
        wa_puts("UFA-WINACCEL 26 1 2000000000\r\n");
    } else if (!strcmp(line, "ZGET")) {
        struct wa_config cfg;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
        } else {
            wa_puts("ZC ");
            wa_put_int(cfg.zoom_enabled);
            for (int i = 0; i < 5; i++) {
                wa_puts(" ");
                wa_put_q16(cfg.zoom_x[i]);
                wa_puts(" ");
                wa_put_q16(cfg.zoom_y[i]);
            }
            wa_puts("\r\n");
        }
    } else if (!strncmp(line, "ZC ", 3)) {
        struct wa_config cfg;
        const char *p = line + 2;
        uint32_t vals[11];
        bool ok = true;

        if (!wa_snapshot(&cfg)) {
            wa_puts("ERR busy\r\n");
            return;
        }
        for (int i = 0; i < 11; i++) {
            if (!wa_parse_num(&p, &vals[i])) {
                ok = false;
                break;
            }
        }
        if (!ok || (vals[0] & 0xFFFF) != 0 || (vals[0] >> 16) > 1) {
            wa_puts("ERR range\r\n");
        } else {
            cfg.zoom_enabled = vals[0] >> 16;
            for (int i = 0; i < 5; i++) {
                cfg.zoom_x[i] = vals[1 + 2 * i];
                cfg.zoom_y[i] = vals[2 + 2 * i];
            }
            wa_commit(&cfg);
        }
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
        wa_puts("PING | INFO | GET | CONF <mode> <t1> <t2> <m1> <m2> <accel> | "
                "SAVE | RESET | BOOT\r\n");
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
    wa_puts("UFA-WINACCEL 26 ready\r\n");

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
        wa_put_q16(g_zoom_factor_q16);
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_ZOOM_STATE)
        wa_puts(" ");
        wa_put_q16((uint32_t)zoom_state_factor());
        wa_puts(" ");
        wa_put_int(zoom_state_step());
#endif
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
