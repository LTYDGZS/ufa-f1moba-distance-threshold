/*
 * UFA distance-threshold mouse acceleration
 *
 * SPDX-License-Identifier: MIT
 *
 * The gain is selected by the distance travelled since the last stop, not by
 * speed.  A stop is detected by a short period without any motion report
 * (configurable, default 120 ms).  This keeps slow aiming at 1:1 while a long
 * swipe climbs through the configured levels.
 *
 * Gain model:
 *     d < T1                    -> 1.0x
 *     T1 <= d < T2              -> K1
 *     T2 <= d < T3              -> K1 * K2
 *     ...
 *     TN <= d                   -> K1 * K2 * ... * KN
 *
 * Both thresholds and multipliers are stored in Q16.16.  The accumulated
 * distance is kept in Q16.16 counts, so fractional thresholds are exact.
 *
 * Configuration is received on a USB CDC ACM serial port:
 *     PING
 *     GET
 *     SET <idle_ms> <n> <threshold>:<multiplier> ...
 *     SAVE
 *     RESET
 *
 * Every accepted SET is written to Zephyr settings (NVS) before it is
 * acknowledged, so pulling the USB cable immediately afterwards does not lose
 * the configuration.
 */

#define DT_DRV_COMPAT zmk_input_processor_distance_threshold

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <drivers/input_processor.h>
#include <zmk/endpoints.h>
#include <zmk/hid.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TD_MAX_LEVELS 16
#define TD_MAGIC 0x54444631u /* "TDF1" */
#define TD_VERSION 1
#define TD_Q16 65536
#define TD_MIN_GAIN_Q16 256              /* 1/256x, protects against zero */
#define TD_MAX_GAIN_Q16 (32767LL << 16)  /* int16 HID output ceiling */
#define TD_MAX_MULT_Q16 (32767LL << 16)  /* per-level multiplier ceiling */
#define TD_MAX_LINE 768

struct td_config {
    uint32_t magic;
    uint16_t version;
    uint16_t nlevels;
    uint16_t idle_ms;
    uint16_t reserved;
    int64_t threshold_q16[TD_MAX_LEVELS];
    int32_t mult_q16[TD_MAX_LEVELS];
    uint32_t crc;
};

struct td_state {
    uint32_t cfg_gen;
    bool force_reset;
    bool motion_valid;
    bool have_x;
    bool have_y;
    int32_t pending_dx;
    int32_t pending_dy;
    int64_t last_motion_ms;
    uint64_t acc_q16;
    int32_t level;
    int32_t gain_q16;
    bool gain_valid;
    int32_t rem_x;
    int32_t rem_y;
    struct td_config cfg;
};

static struct td_config g_cfg;
static volatile uint32_t g_cfg_seq;
static struct td_state td_states[CONFIG_ZMK_INPUT_PROCESSOR_DISTANCE_THRESHOLD_MAX_LISTENERS];

/* ------------------------------------------------------------------------- */
/* Configuration storage                                                     */
/* ------------------------------------------------------------------------- */

static uint32_t td_calc_crc(const struct td_config *cfg) {
    return crc32_ieee((const uint8_t *)cfg, offsetof(struct td_config, crc));
}

static void td_finish_config(struct td_config *cfg) {
    cfg->magic = TD_MAGIC;
    cfg->version = TD_VERSION;
    cfg->reserved = 0;
    cfg->crc = td_calc_crc(cfg);
}

static bool td_validate_fields(const struct td_config *cfg) {
    if (cfg->nlevels > TD_MAX_LEVELS) {
        return false;
    }
    if (cfg->idle_ms < 10 || cfg->idle_ms > 5000) {
        return false;
    }

    int64_t previous = 0;
    for (int i = 0; i < cfg->nlevels; i++) {
        if (cfg->threshold_q16[i] <= previous || cfg->threshold_q16[i] <= 0) {
            return false;
        }
        if (cfg->mult_q16[i] <= 0 || (int64_t)cfg->mult_q16[i] > TD_MAX_MULT_Q16) {
            return false;
        }
        previous = cfg->threshold_q16[i];
    }
    return true;
}

static bool td_validate_stored(const struct td_config *cfg) {
    if (cfg->magic != TD_MAGIC || cfg->version != TD_VERSION) {
        return false;
    }
    if (cfg->crc != td_calc_crc(cfg)) {
        return false;
    }
    return td_validate_fields(cfg);
}

static void td_defaults(struct td_config *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->nlevels = 2;
    cfg->idle_ms = 120;
    cfg->threshold_q16[0] = 400LL << 16;  /* 400 counts  */
    cfg->threshold_q16[1] = 1200LL << 16; /* 1200 counts */
    cfg->mult_q16[0] = 98304;             /* 1.50x */
    cfg->mult_q16[1] = 131072;            /* 2.00x, cumulative 3.00x */
    td_finish_config(cfg);
}

static void td_publish(const struct td_config *cfg) {
    g_cfg_seq++;
    barrier_dmem_fence_full();
    memcpy(&g_cfg, cfg, sizeof(g_cfg));
    barrier_dmem_fence_full();
    g_cfg_seq++;
}

static bool td_snapshot(struct td_config *out) {
    uint32_t before = g_cfg_seq;

    if (before & 1U) {
        return false;
    }
    barrier_dmem_fence_full();
    memcpy(out, &g_cfg, sizeof(*out));
    barrier_dmem_fence_full();
    return before == g_cfg_seq;
}

static int td_save_config(const struct td_config *cfg) {
#if IS_ENABLED(CONFIG_SETTINGS)
    return settings_save_one("td/cfg", cfg, sizeof(*cfg));
#else
    ARG_UNUSED(cfg);
    return 0;
#endif
}

static int td_settings_load_cb(const char *name, size_t len, settings_read_cb read_cb,
                               void *cb_arg) {
    const char *next;
    struct td_config cfg;

    if (!settings_name_steq(name, "cfg", &next) || next) {
        return -ENOENT;
    }
    if (len != sizeof(cfg)) {
        return -EINVAL;
    }
    if (read_cb(cb_arg, &cfg, sizeof(cfg)) < 0) {
        return -EIO;
    }
    if (!td_validate_stored(&cfg)) {
        return -EINVAL;
    }
    td_publish(&cfg);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(td_cfg, "td", NULL, td_settings_load_cb, NULL, NULL);

/* ------------------------------------------------------------------------- */
/* Math                                                                      */
/* ------------------------------------------------------------------------- */

static uint32_t td_isqrt64(uint64_t value) {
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

static int32_t td_cumulative_gain(const struct td_config *cfg, int level) {
    int64_t gain = TD_Q16;

    for (int i = 0; i <= level && i < cfg->nlevels; i++) {
        gain = (gain * cfg->mult_q16[i]) >> 16;
        if (gain > TD_MAX_GAIN_Q16) {
            return (int32_t)TD_MAX_GAIN_Q16;
        }
        if (gain < TD_MIN_GAIN_Q16) {
            gain = TD_MIN_GAIN_Q16;
        }
    }
    return (int32_t)gain;
}

static int32_t td_scale_axis(int32_t value, int32_t gain, int32_t *remainder) {
    int64_t scaled = (int64_t)value * gain + *remainder;
    int64_t out = scaled >> 16;

    *remainder = (int32_t)(scaled - (out << 16));

    if (out > 32767) {
        *remainder = 0;
        return 32767;
    }
    if (out < -32767) {
        *remainder = 0;
        return -32767;
    }
    return (int32_t)out;
}

/* ------------------------------------------------------------------------- */
/* Input processor                                                           */
/* ------------------------------------------------------------------------- */

static void td_state_reset(struct td_state *st) {
    st->force_reset = false;
    st->motion_valid = false;
    st->have_x = false;
    st->have_y = false;
    st->pending_dx = 0;
    st->pending_dy = 0;
    st->last_motion_ms = 0;
    st->acc_q16 = 0;
    st->level = -1;
    st->gain_q16 = TD_Q16;
    st->gain_valid = false;
    st->rem_x = 0;
    st->rem_y = 0;
}

static void td_refresh_config(struct td_state *st) {
    uint32_t seq = g_cfg_seq;

    if (st->cfg_gen == seq) {
        return;
    }

    struct td_config cfg;

    if (!td_snapshot(&cfg)) {
        return;
    }
    st->cfg = cfg;
    st->cfg_gen = seq;
    st->force_reset = true;
}

static void td_apply_vector(struct td_state *st, int32_t dx, int32_t dy, int32_t *sx,
                            int32_t *sy) {
    const struct td_config *cfg = &st->cfg;
    int64_t now = k_uptime_get();
    int32_t ax = CLAMP(dx, -32767, 32767);
    int32_t ay = CLAMP(dy, -32767, 32767);
    uint64_t mag2 = (uint64_t)((int64_t)ax * ax) + (uint64_t)((int64_t)ay * ay);
    uint32_t mag = td_isqrt64(mag2);

    if (st->force_reset || !st->motion_valid ||
        (now - st->last_motion_ms) > (int64_t)cfg->idle_ms) {
        td_state_reset(st);
    }

    if (mag > 0) {
        st->last_motion_ms = now;
        st->motion_valid = true;
    }

    if (cfg->nlevels == 0) {
        st->acc_q16 = 0;
        st->level = -1;
        st->gain_q16 = TD_Q16;
        st->gain_valid = true;
    } else {
        st->acc_q16 += (uint64_t)mag << 16;

        int level = st->level;
        if (level >= cfg->nlevels) {
            level = cfg->nlevels - 1;
        }
        if (level < -1) {
            level = -1;
        }
        while (level + 1 < cfg->nlevels &&
               st->acc_q16 >= (uint64_t)cfg->threshold_q16[level + 1]) {
            level++;
        }

        if (level != st->level || !st->gain_valid) {
            st->gain_q16 = td_cumulative_gain(cfg, level);
            st->gain_valid = true;
        }
        st->level = level;

        /* The distance only needs to be compared with the last threshold. */
        uint64_t cap = (uint64_t)cfg->threshold_q16[cfg->nlevels - 1] + (16ULL << 16);
        if (st->acc_q16 > cap) {
            st->acc_q16 = cap;
        }
    }

    *sx = td_scale_axis(dx, st->gain_q16, &st->rem_x);
    *sy = td_scale_axis(dy, st->gain_q16, &st->rem_y);
}

static struct td_state *td_state_for(uint8_t index) {
    if (index >= ARRAY_SIZE(td_states)) {
        index = 0;
    }
    return &td_states[index];
}

static int td_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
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

    struct td_state *st = td_state_for(state ? state->input_device_index : 0);
    td_refresh_config(st);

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

    bool only_x = st->have_x && !st->have_y;
    bool only_y = st->have_y && !st->have_x;
    int32_t dx = st->have_x ? st->pending_dx : 0;
    int32_t dy = st->have_y ? st->pending_dy : 0;
    int32_t sx;
    int32_t sy;

    st->have_x = false;
    st->have_y = false;

    td_apply_vector(st, dx, dy, &sx, &sy);

    if (only_x) {
        /* Let ZMK's listener send the single-axis report normally. */
        event->value = sx;
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* Y-only or X+Y: send one combined report and stop the original event. */
    if (sx == 0 && sy == 0) {
        return ZMK_INPUT_PROC_STOP;
    }

    zmk_hid_mouse_movement_set((int16_t)sx, (int16_t)sy);
    zmk_endpoint_send_mouse_report();
    zmk_hid_mouse_movement_set(0, 0);

    return ZMK_INPUT_PROC_STOP;
}

static const struct zmk_input_processor_driver_api td_driver_api = {
    .handle_event = td_handle_event,
};

/* ------------------------------------------------------------------------- */
/* Serial configuration channel                                              */
/* ------------------------------------------------------------------------- */

#if DT_NODE_EXISTS(DT_NODELABEL(ufa_cfg_uart))
#define TD_HAS_CDC 1
static const struct device *const td_uart = DEVICE_DT_GET(DT_NODELABEL(ufa_cfg_uart));

static void td_puts(const char *text) {
    while (*text) {
        uart_poll_out(td_uart, *text++);
    }
}

static void td_put_i64(int64_t value) {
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
        td_puts("-");
    }
    while (pos > 0) {
        uart_poll_out(td_uart, buf[--pos]);
    }
}

static void td_put_q16(int64_t value) {
    bool negative = value < 0;
    uint64_t absolute = negative ? (uint64_t)(-value) : (uint64_t)value;
    uint64_t integer = absolute >> 16;
    uint32_t fraction = (uint32_t)(((absolute & 0xFFFF) * 1000) >> 16);

    if (negative) {
        td_puts("-");
    }
    td_put_i64((int64_t)integer);
    td_puts(".");
    if (fraction < 100) {
        td_puts("0");
    }
    if (fraction < 10) {
        td_puts("0");
    }
    td_put_i64((int64_t)fraction);
}

static void td_print_config(void) {
    struct td_config cfg;

    if (!td_snapshot(&cfg)) {
        td_puts("ERR busy\r\n");
        return;
    }

    td_puts("CFG ");
    td_put_i64(TD_VERSION);
    td_puts(" ");
    td_put_i64(cfg.idle_ms);
    td_puts(" ");
    td_put_i64(cfg.nlevels);

    for (int i = 0; i < cfg.nlevels; i++) {
        td_puts(" ");
        td_put_q16(cfg.threshold_q16[i]);
        td_puts(":");
        td_put_q16((int64_t)cfg.mult_q16[i]);
    }
    td_puts("\r\n");
}

static void td_skip_spaces(const char **cursor) {
    while (**cursor == ' ' || **cursor == '\t') {
        (*cursor)++;
    }
}

static bool td_parse_int(const char **cursor, int32_t *out) {
    const char *p = *cursor;
    int64_t value = 0;
    bool negative = false;

    td_skip_spaces(&p);
    if (*p == '-') {
        negative = true;
        p++;
    } else if (*p == '+') {
        p++;
    }
    if (*p < '0' || *p > '9') {
        return false;
    }
    while (*p >= '0' && *p <= '9') {
        value = value * 10 + (*p - '0');
        if (value > INT32_MAX) {
            return false;
        }
        p++;
    }
    *out = (int32_t)(negative ? -value : value);
    *cursor = p;
    return true;
}

static bool td_parse_q16(const char **cursor, int64_t *out) {
    const char *p = *cursor;
    uint64_t integer = 0;
    uint64_t fraction = 0;
    uint64_t scale = 1;
    bool negative = false;

    td_skip_spaces(&p);
    if (*p == '-') {
        negative = true;
        p++;
    } else if (*p == '+') {
        p++;
    }
    if (*p < '0' || *p > '9') {
        return false;
    }
    while (*p >= '0' && *p <= '9') {
        uint64_t digit = (uint64_t)(*p - '0');
        uint64_t max_integer = (uint64_t)INT64_MAX >> 16;

        if (integer > (max_integer - digit) / 10) {
            return false;
        }
        integer = integer * 10 + digit;
        p++;
    }
    if (*p == '.') {
        p++;
        int digits = 0;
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

    int64_t value = (int64_t)(integer << 16) + (int64_t)((fraction << 16) / scale);
    *out = negative ? -value : value;
    *cursor = p;
    return true;
}

static int td_parse_set(const char *line, struct td_config *out) {
    const char *p = line + 3; /* after "SET" */
    int32_t idle_ms;
    int32_t nlevels;

    if (!td_parse_int(&p, &idle_ms) || !td_parse_int(&p, &nlevels)) {
        return -EINVAL;
    }
    if (nlevels < 0 || nlevels > TD_MAX_LEVELS || idle_ms < 10 || idle_ms > 5000) {
        return -EINVAL;
    }

    struct td_config cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.nlevels = (uint16_t)nlevels;
    cfg.idle_ms = (uint16_t)idle_ms;

    for (int i = 0; i < nlevels; i++) {
        int64_t threshold;
        int64_t multiplier;

        if (!td_parse_q16(&p, &threshold)) {
            return -EINVAL;
        }
        td_skip_spaces(&p);
        if (*p != ':') {
            return -EINVAL;
        }
        p++;
        if (!td_parse_q16(&p, &multiplier)) {
            return -EINVAL;
        }
        if (threshold <= 0 || multiplier <= 0 || multiplier > TD_MAX_MULT_Q16) {
            return -EINVAL;
        }
        if (i > 0 && threshold <= cfg.threshold_q16[i - 1]) {
            return -EINVAL;
        }
        cfg.threshold_q16[i] = threshold;
        cfg.mult_q16[i] = (int32_t)multiplier;
    }

    td_skip_spaces(&p);
    if (*p != '\0') {
        return -EINVAL;
    }

    td_finish_config(&cfg);
    if (!td_validate_fields(&cfg)) {
        return -EINVAL;
    }
    *out = cfg;
    return 0;
}

static void td_process_line(char *line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }

    if (!strcmp(line, "PING")) {
        td_puts("PONG\r\n");
    } else if (!strcmp(line, "INFO")) {
        td_puts("UFA-TD 1 ");
        td_put_i64(TD_MAX_LEVELS);
        td_puts("\r\n");
    } else if (!strcmp(line, "GET")) {
        td_print_config();
    } else if (!strcmp(line, "SAVE")) {
        struct td_config cfg;

        if (!td_snapshot(&cfg)) {
            td_puts("ERR busy\r\n");
        } else if (td_save_config(&cfg) < 0) {
            td_puts("ERR save\r\n");
        } else {
            td_puts("OK\r\n");
        }
    } else if (!strcmp(line, "RESET")) {
        struct td_config cfg;

        td_defaults(&cfg);
        if (td_save_config(&cfg) < 0) {
            td_puts("ERR save\r\n");
        } else {
            td_publish(&cfg);
            td_puts("OK\r\n");
        }
    } else if (!strncmp(line, "SET ", 4)) {
        struct td_config cfg;
        int rc = td_parse_set(line, &cfg);

        if (rc < 0) {
            td_puts("ERR range\r\n");
        } else if (td_save_config(&cfg) < 0) {
            td_puts("ERR save\r\n");
        } else {
            td_publish(&cfg);
            td_puts("OK\r\n");
        }
    } else if (!strcmp(line, "HELP")) {
        td_puts("PING | GET | SET <idle_ms> <n> <t>:<k> ... | SAVE | RESET | INFO\r\n");
    } else {
        td_puts("ERR cmd\r\n");
    }
}

static void td_cmd_thread(void *unused1, void *unused2, void *unused3) {
    char line[TD_MAX_LINE];
    int length = 0;

    ARG_UNUSED(unused1);
    ARG_UNUSED(unused2);
    ARG_UNUSED(unused3);

    while (!device_is_ready(td_uart)) {
        k_msleep(100);
    }
    td_puts("UFA-TD 1 ready\r\n");

    while (1) {
        uint8_t ch;

        if (uart_poll_in(td_uart, &ch) != 0) {
            k_msleep(5);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (length > 0) {
                line[length] = '\0';
                td_process_line(line);
                length = 0;
            }
        } else if (length < (int)sizeof(line) - 1) {
            line[length++] = (char)ch;
        } else {
            length = 0; /* drop an overlong line */
        }
    }
}

K_THREAD_STACK_DEFINE(td_cmd_stack, 3072);
static struct k_thread td_cmd_thread_data;

static int td_cmd_start(void) {
    k_thread_create(&td_cmd_thread_data, td_cmd_stack, K_THREAD_STACK_SIZEOF(td_cmd_stack),
                    td_cmd_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(12), 0, K_NO_WAIT);
    return 0;
}

SYS_INIT(td_cmd_start, APPLICATION, 90);
#endif /* TD_HAS_CDC */

/* ------------------------------------------------------------------------- */
/* Device init                                                               */
/* ------------------------------------------------------------------------- */

static int td_init(const struct device *dev) {
    ARG_UNUSED(dev);

    struct td_config cfg;

    td_defaults(&cfg);
    td_publish(&cfg);
    return 0;
}

#define TD_INST(n)                                                                                 \
    DEVICE_DT_INST_DEFINE(n, td_init, NULL, NULL, NULL, POST_KERNEL,                               \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &td_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TD_INST)
