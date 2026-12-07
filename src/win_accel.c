/*
 * UFA mouse acceleration - Windows DoMouseAccel + custom gains + mouseaccel
 *
 * SPDX-License-Identifier: MIT
 *
 * Threshold rule keeps the Windows structure, with custom multipliers:
 *
 *     if (|delta| > T1) {
 *         gain = M1;
 *         if (|mag| > T2 && mousespeed == 2)
 *             gain = M2;               // M2 is a full replacement, not an extra x2
 *     }
 *
 * Differences from win32k:
 *   - Strict per-axis: every X and Y report is compared and scaled on its own
 *     |delta|, exactly as if DoMouseAccel() were called once per axis.
 *   - M1/M2 are runtime values, so 1.5x / 3.25x are possible.
 *   - No time transition: a threshold crossing takes effect on the next report.
 *   - Optional "mouseaccel" linear speed term:
 *         extra = clamp(1 + mouseaccel * v, 1, 16),  v = mag / dt in counts/s
 *         final = threshold_gain * extra
 *     mouseaccel = 0 disables it.  mouseaccel is stored in 1e-9 units so values
 *     like 0.00008 round-trip exactly.
 *
 * Windows "enhance pointer precision" MUST be off (MouseSpeed = 0).
 *
 * USB CDC protocol (115200 8N1, one command per line):
 *   PING
 *   INFO
 *   GET
 *   CONF <mousespeed> <t1> <t2> <m1> <m2> <mouseaccel> <min_move>
 *   SAVE
 *   RESET
 *   BOOT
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

#define WA_MAGIC 0x57414337u /* "WAC7" */
#define WA_VERSION 7
#define WA_MAX_LINE 160
#define WA_MAX_THRESHOLD 1000000000u
#define WA_MAX_GAIN_Q16 ((int64_t)65535 << 16)
#define WA_MIN_GAIN_Q16 655 /* 0.01x */
#define WA_MAX_ACCEL_PPB 1000000u /* 0.001 per counts/s is plenty */
#define WA_EXTRA_MAX_Q16 (16 << 16)

#define WA_DT_MIN_US 200ULL
#define WA_DT_MAX_US 20000ULL

struct wa_config {
    uint32_t magic;
    uint16_t version;
    uint8_t mousespeed; /* 0 off, 1 T1 only, 2 T1 + T2 */
    uint8_t reserved;
    uint32_t threshold1;
    uint32_t threshold2;
    uint32_t mult1_q16;
    uint32_t mult2_q16;
    uint32_t accel_ppb; /* mouseaccel in 1e-9 units (0.00008 -> 80000) */
    uint16_t min_move;
    uint16_t reserved2;
    uint32_t crc;
};

struct wa_state {
    uint32_t cfg_gen;
    bool ts_valid;
    uint64_t last_sync_us;
    int32_t rem_x;
    int32_t rem_y;
    struct wa_config cfg;
};

static struct wa_config g_cfg;
static volatile uint32_t g_cfg_seq;
static struct wa_state wa_states[CONFIG_ZMK_INPUT_PROCESSOR_WIN_ACCEL_MAX_LISTENERS];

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
    cfg->reserved2 = 0;
    cfg->crc = wa_calc_crc(cfg);
}

static bool wa_gain_valid(uint32_t gain_q16) {
    return (int64_t)gain_q16 >= WA_MIN_GAIN_Q16 && (int64_t)gain_q16 <= WA_MAX_GAIN_Q16;
}

static bool wa_validate_fields(const struct wa_config *cfg) {
    if (cfg->mousespeed > 2) {
        return false;
    }
    if (cfg->threshold1 > WA_MAX_THRESHOLD || cfg->threshold2 > WA_MAX_THRESHOLD) {
        return false;
    }
    if (!wa_gain_valid(cfg->mult1_q16) || !wa_gain_valid(cfg->mult2_q16)) {
        return false;
    }
    if (cfg->accel_ppb > WA_MAX_ACCEL_PPB) {
        return false;
    }
    if (cfg->min_move > 100) {
        return false;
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
    cfg->mousespeed = 2;
    cfg->threshold1 = 6;
    cfg->threshold2 = 10;
    cfg->mult1_q16 = 2 << 16;
    cfg->mult2_q16 = 4 << 16;
    cfg->accel_ppb = 80000; /* 0.00008 */
    cfg->min_move = 1;
    wa_finish_config(cfg);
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
/* Mathematics                                                               */
/* ------------------------------------------------------------------------- */

static uint64_t wa_now_us(void) { return k_ticks_to_us_floor64(k_uptime_ticks()); }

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

static int32_t wa_scale(int32_t value, int32_t gain_q16, int32_t *remainder) {
    int64_t scaled = (int64_t)value * gain_q16 + *remainder;
    int32_t out = (int32_t)(scaled >> 16);

    if (out > 32767) {
        *remainder = 0;
        return 32767;
    }
    if (out < -32767) {
        *remainder = 0;
        return -32767;
    }

    *remainder = (int32_t)(scaled - ((int64_t)out << 16));
    return out;
}

/* ------------------------------------------------------------------------- */
/* Acceleration core                                                         */
/* ------------------------------------------------------------------------- */

/* Windows threshold structure with custom multipliers. */
static int32_t wa_threshold_gain(const struct wa_config *cfg, uint32_t magnitude) {
    if (cfg->mousespeed == 0) {
        return 65536;
    }
    if (cfg->threshold1 > 0 && magnitude > cfg->threshold1) {
        if (cfg->mousespeed == 2 && cfg->threshold2 > 0 && magnitude > cfg->threshold2) {
            return (int32_t)cfg->mult2_q16;
        }
        return (int32_t)cfg->mult1_q16;
    }
    return 65536;
}

/* extra = clamp(1 + mouseaccel * v, 1, 16), v in counts/s. */
static int32_t wa_extra_gain(const struct wa_config *cfg, uint32_t magnitudes, uint64_t dt_us) {
    if (cfg->accel_ppb == 0 || magnitudes == 0 || dt_us == 0) {
        return 65536;
    }

    uint64_t speed = (uint64_t)magnitudes * 1000000ULL / dt_us; /* counts/s */

    /* Beyond this the clamp is reached for any usable coefficient; capping it
     * keeps the 64-bit multiply below 2^64. */
    if (speed > 500000ULL) {
        speed = 500000ULL;
    }

    uint64_t add = (uint64_t)cfg->accel_ppb * speed * 65536ULL / 1000000000ULL;
    uint64_t extra = 65536ULL + add;

    if (extra > WA_EXTRA_MAX_Q16) {
        extra = WA_EXTRA_MAX_Q16;
    }
    return (int32_t)extra;
}

static int32_t wa_apply_axis(struct wa_state *st, int32_t delta, int32_t *remainder,
                             uint64_t dt_us) {
    const struct wa_config *cfg = &st->cfg;
    int32_t magnitude = delta < 0 ? -delta : delta;
    int32_t gain_q16;

    if (magnitude < cfg->min_move) {
        return delta;
    }

    gain_q16 = wa_threshold_gain(cfg, (uint32_t)magnitude);

    /* mouseaccel only rides along when this axis already crossed a threshold;
     * an axis below T1 is passed through untouched. */
    if (gain_q16 != 65536 && cfg->accel_ppb != 0) {
        int32_t extra = wa_extra_gain(cfg, (uint32_t)magnitude, dt_us);

        gain_q16 = (int32_t)(((int64_t)gain_q16 * extra) >> 16);
    }
    if (gain_q16 < WA_MIN_GAIN_Q16) {
        gain_q16 = WA_MIN_GAIN_Q16;
    }
    if ((int64_t)gain_q16 > WA_MAX_GAIN_Q16) {
        gain_q16 = (int32_t)WA_MAX_GAIN_Q16;
    }

    return wa_scale(delta, gain_q16, remainder);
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
}

/*
 * Strict per-axis, per-event processing: each X or Y report carries its own
 * |delta|, is compared against T1/T2 on its own, and is scaled with its own
 * gain.  A diagonal movement can therefore accelerate on one axis before the
 * other (a circle drawn fast becomes an ellipse); that is the accepted cost of
 * matching win32k's per-axis DoMouseAccel() instead of a unified vector.
 */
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

    if (st->cfg.mousespeed == 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    uint64_t now = wa_now_us();
    uint64_t dt;

    if (!st->ts_valid) {
        st->ts_valid = true;
        st->last_sync_us = now;
        dt = 1000;
    } else {
        dt = now - st->last_sync_us;
    }
    dt = CLAMP(dt, WA_DT_MIN_US, WA_DT_MAX_US);

    if (event->code == INPUT_REL_X) {
        event->value = wa_apply_axis(st, CLAMP(event->value, -32767, 32767), &st->rem_x, dt);
    } else {
        event->value = wa_apply_axis(st, CLAMP(event->value, -32767, 32767), &st->rem_y, dt);
    }

    if (event->sync) {
        st->last_sync_us = now;
    }

    return ZMK_INPUT_PROC_CONTINUE;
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

/* Print a Q16.16 gain with up to 4 decimals. */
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

/* Print mouseaccel (1e-9 units) with up to 9 decimals, trailing zeros trimmed. */
static void wa_put_ppb(uint32_t ppb) {
    static const uint32_t pow10[9] = {100000000, 10000000, 1000000, 100000, 10000,
                                      1000,      100,       10,      1};
    char digits[9];
    uint64_t whole = ppb / 1000000000ULL;
    uint64_t frac = ppb % 1000000000ULL;
    int length = 9;

    wa_put_int((int64_t)whole);
    if (frac == 0) {
        return;
    }

    for (int i = 0; i < 9; i++) {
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
    wa_put_int(cfg.mousespeed);
    wa_puts(" ");
    wa_put_int(cfg.threshold1);
    wa_puts(" ");
    wa_put_int(cfg.threshold2);
    wa_puts(" ");
    wa_put_gain(cfg.mult1_q16);
    wa_puts(" ");
    wa_put_gain(cfg.mult2_q16);
    wa_puts(" ");
    wa_put_ppb(cfg.accel_ppb);
    wa_puts(" ");
    wa_put_int(cfg.min_move);
    wa_puts("\r\n");
}

static void wa_skip_spaces(const char **cursor) {
    while (**cursor == ' ' || **cursor == '\t') {
        (*cursor)++;
    }
}

static bool wa_parse_int(const char **cursor, int32_t *out) {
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
        if (value > INT32_MAX) {
            return false;
        }
        p++;
    }
    *out = (int32_t)value;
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
        if (integer > (WA_MAX_GAIN_Q16 >> 16)) {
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
    if (value < (uint64_t)WA_MIN_GAIN_Q16 || (int64_t)value > WA_MAX_GAIN_Q16) {
        return false;
    }
    *out = (uint32_t)value;
    *cursor = p;
    return true;
}

/* mouseaccel: decimal in 1e-9 units, e.g. 0.00008 -> 80000. */
static bool wa_parse_ppb(const char **cursor, uint32_t *out) {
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
        if (integer > 4) {
            return false; /* > 4.0 per counts/s is nonsense */
        }
        p++;
    }
    if (*p == '.') {
        int digits = 0;
        p++;
        while (*p >= '0' && *p <= '9' && digits < 9) {
            fraction = fraction * 10 + (uint64_t)(*p - '0');
            scale *= 10;
            digits++;
            p++;
        }
        while (*p >= '0' && *p <= '9') {
            p++;
        }
    }

    uint64_t value = integer * 1000000000ULL + (fraction * 1000000000ULL) / scale;
    if (value > WA_MAX_ACCEL_PPB) {
        return false;
    }
    *out = (uint32_t)value;
    *cursor = p;
    return true;
}

static int wa_parse_conf(const char *line, struct wa_config *cfg) {
    const char *p = line + 4; /* after "CONF" */
    int32_t mousespeed;
    int32_t threshold1;
    int32_t threshold2;
    uint32_t mult1;
    uint32_t mult2;
    uint32_t accel_ppb;
    int32_t min_move;

    if (!wa_parse_int(&p, &mousespeed) || !wa_parse_int(&p, &threshold1) ||
        !wa_parse_int(&p, &threshold2) || !wa_parse_gain(&p, &mult1) ||
        !wa_parse_gain(&p, &mult2) || !wa_parse_ppb(&p, &accel_ppb) ||
        !wa_parse_int(&p, &min_move)) {
        return -EINVAL;
    }

    wa_skip_spaces(&p);
    if (*p != '\0') {
        return -EINVAL;
    }

    if (mousespeed < 0 || mousespeed > 2) {
        return -EINVAL;
    }
    if (threshold1 < 0 || (uint32_t)threshold1 > WA_MAX_THRESHOLD || threshold2 < 0 ||
        (uint32_t)threshold2 > WA_MAX_THRESHOLD) {
        return -EINVAL;
    }
    if (min_move < 0 || min_move > 100) {
        return -EINVAL;
    }

    memset(cfg, 0, sizeof(*cfg));
    cfg->mousespeed = (uint8_t)mousespeed;
    cfg->threshold1 = (uint32_t)threshold1;
    cfg->threshold2 = (uint32_t)threshold2;
    cfg->mult1_q16 = mult1;
    cfg->mult2_q16 = mult2;
    cfg->accel_ppb = accel_ppb;
    cfg->min_move = (uint16_t)min_move;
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
        wa_puts("UFA-WINACCEL 7 3 1000000000\r\n");
    } else if (!strcmp(line, "GET")) {
        wa_print_config();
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
        wa_puts("PING | INFO | GET | CONF <mousespeed> <t1> <t2> <m1> <m2> <mouseaccel> "
                "<min_move> | SAVE | RESET | BOOT\r\n");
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
    wa_puts("UFA-WINACCEL 6 ready\r\n");

    while (1) {
        uint8_t ch;

        if (uart_poll_in(wa_uart, &ch) != 0) {
            k_msleep(5);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (length > 0) {
                line[length] = '\0';
                wa_process_line(line);
                length = 0;
            }
        } else if (length < (int)sizeof(line) - 1) {
            line[length++] = (char)ch;
        } else {
            length = 0; /* drop an overlong line */
        }
    }
}

K_THREAD_STACK_DEFINE(wa_cmd_stack, 2048);
static struct k_thread wa_cmd_thread_data;

static int wa_cmd_start(void) {
    k_thread_create(&wa_cmd_thread_data, wa_cmd_stack, K_THREAD_STACK_SIZEOF(wa_cmd_stack),
                    wa_cmd_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(12), 0, K_NO_WAIT);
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
