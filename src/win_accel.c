/*
 * UFA mouse acceleration - Windows DoMouseAccel thresholds, unified XY
 *
 * SPDX-License-Identifier: MIT
 *
 * Threshold rule is the Windows one, unchanged in structure:
 *
 *     if (|delta| > T1) {
 *         delta *= 2;
 *         if (|delta| > T2 && gMouseSpeed == 2)
 *             delta *= 2;                 // 4x total
 *     }
 *
 * Two deliberate differences from win32k:
 *
 *   1. The comparison value is the length of the whole vector,
 *      mag = sqrt(dx*dx + dy*dy), computed once per report, and the resulting
 *      multiplier is applied to BOTH axes.  Windows decides per axis, which
 *      makes a diagonal movement accelerate on one axis before the other and
 *      turns circles into ellipses; one decision + one multiplier keeps the
 *      direction intact.
 *
 *   2. The multiplier change is spread over transition_ms with
 *      smoothstep(t) = t*t*(3-2t), t = clamp((now-start)/duration, 0, 1),
 *      so the (intentionally discrete) threshold step does not hit in one
 *      report.  transition_ms = 0 means the original hard switch.
 *      A second change during a transition re-bases on the multiplier that is
 *      actually in effect, never on the previous target.
 *
 * Windows "enhance pointer precision" MUST be off (MouseSpeed = 0): the config
 * tool refuses to write while it is enabled.
 *
 * USB CDC protocol (115200 8N1, one command per line):
 *   PING
 *   INFO
 *   GET
 *   CONF <enabled> <speed_mode> <t1> <t2> <transition_ms> <gap_ms> <min_move>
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

#define WA_MAGIC 0x57414335u /* "WAC5" */
#define WA_VERSION 5
#define WA_MAX_LINE 128
#define WA_MAX_THRESHOLD 1000000000u

struct wa_config {
    uint32_t magic;
    uint16_t version;
    uint8_t enabled;    /* 0 = passthrough */
    uint8_t speed_mode; /* gMouseSpeed: 1 = T1 only, 2 = T1 + T2 */
    uint32_t threshold1;
    uint32_t threshold2;
    uint16_t transition_ms;
    uint16_t session_gap_ms;
    uint16_t min_move;
    uint16_t reserved;
    uint32_t crc;
};

struct wa_state {
    uint32_t cfg_gen;
    bool ts_valid;
    uint64_t last_ts_us;
    bool trans_on;
    int32_t trans_from_q16;
    int32_t trans_to_q16;
    uint64_t trans_start_us;
    int32_t actual_q16;
    int32_t rem_x;
    int32_t rem_y;
    bool have_x;
    bool have_y;
    int32_t pending_dx;
    int32_t pending_dy;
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
    cfg->crc = wa_calc_crc(cfg);
}

static bool wa_validate_fields(const struct wa_config *cfg) {
    if (cfg->enabled > 1 || cfg->speed_mode < 1 || cfg->speed_mode > 2) {
        return false;
    }
    if (cfg->threshold1 > WA_MAX_THRESHOLD || cfg->threshold2 > WA_MAX_THRESHOLD) {
        return false;
    }
    if (cfg->transition_ms > 1000 || cfg->session_gap_ms < 10 || cfg->session_gap_ms > 5000) {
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
    cfg->enabled = 1;
    cfg->speed_mode = 2;
    cfg->threshold1 = 6;
    cfg->threshold2 = 10;
    cfg->transition_ms = 50;
    cfg->session_gap_ms = 50;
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

static uint32_t wa_smoothstep_q16(uint32_t u) {
    uint32_t u2 = (uint32_t)(((uint64_t)u * u) >> 16);
    uint32_t s = (uint32_t)(((uint64_t)u2 * (3ULL * 65536 - 2ULL * u)) >> 16);

    return s > 65536 ? 65536 : s;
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

static void wa_reset_motion(struct wa_state *st, const struct wa_config *cfg) {
    st->actual_q16 = 65536;
    st->trans_on = false;
    st->trans_from_q16 = st->actual_q16;
    st->trans_to_q16 = st->actual_q16;
    st->rem_x = 0;
    st->rem_y = 0;
    ARG_UNUSED(cfg);
}

/* Windows DoMouseAccel, but the threshold value is the vector length. */
static int32_t wa_target_gain(const struct wa_config *cfg, uint32_t magnitude) {
    if (!cfg->enabled || magnitude == 0) {
        return 65536;
    }
    if (cfg->threshold1 > 0 && magnitude > cfg->threshold1) {
        if (cfg->speed_mode == 2 && cfg->threshold2 > 0 && magnitude > cfg->threshold2) {
            return 4 << 16;
        }
        return 2 << 16;
    }
    return 65536;
}

static int wa_apply(struct wa_state *st, int32_t dx, int32_t dy) {
    const struct wa_config *cfg = &st->cfg;
    uint64_t now = wa_now_us();
    uint64_t dt;

    if (!st->ts_valid) {
        st->ts_valid = true;
        dt = 1000;
    } else {
        dt = now - st->last_ts_us;
    }
    st->last_ts_us = now;

    uint32_t magnitude = wa_isqrt64((int64_t)dx * dx + (int64_t)dy * dy);

    if (magnitude < cfg->min_move) {
        magnitude = 0;
    }

    int32_t target_q16 = wa_target_gain(cfg, magnitude);

    if (dt > (uint64_t)cfg->session_gap_ms * 1000ULL) {
        /* Long silence: no reason to animate; adopt the new gain at once. */
        st->actual_q16 = target_q16;
        st->trans_on = false;
    } else if (target_q16 != st->actual_q16) {
        if (!st->trans_on || target_q16 != st->trans_to_q16) {
            st->trans_from_q16 = st->actual_q16;
            st->trans_to_q16 = target_q16;
            st->trans_start_us = now;
            st->trans_on = true;
        }
    } else {
        st->trans_on = false;
    }

    if (st->trans_on) {
        uint64_t duration_us = (uint64_t)cfg->transition_ms * 1000ULL;

        if (duration_us == 0 || now - st->trans_start_us >= duration_us) {
            st->actual_q16 = st->trans_to_q16;
            st->trans_on = false;
        } else {
            uint64_t elapsed = now - st->trans_start_us;
            uint32_t u = (uint32_t)((elapsed << 16) / duration_us);
            uint32_t s = wa_smoothstep_q16(u);

            st->actual_q16 = st->trans_from_q16 +
                             (int32_t)(((int64_t)(st->trans_to_q16 - st->trans_from_q16) * s) >> 16);
        }
    }

    int32_t out_x = wa_scale(dx, st->actual_q16, &st->rem_x);
    int32_t out_y = wa_scale(dy, st->actual_q16, &st->rem_y);

    if (out_x != 0 || out_y != 0) {
        zmk_hid_mouse_movement_set((int16_t)out_x, (int16_t)out_y);
        zmk_endpoint_send_mouse_report();
        zmk_hid_mouse_movement_set(0, 0);
    }

    return ZMK_INPUT_PROC_STOP;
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
    wa_reset_motion(st, &st->cfg);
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

    if (!st->cfg.enabled) {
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

    {
        int32_t dx = st->have_x ? st->pending_dx : 0;
        int32_t dy = st->have_y ? st->pending_dy : 0;

        st->have_x = false;
        st->have_y = false;

        return wa_apply(st, dx, dy);
    }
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

static void wa_print_config(void) {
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
    wa_put_int(cfg.speed_mode);
    wa_puts(" ");
    wa_put_int(cfg.threshold1);
    wa_puts(" ");
    wa_put_int(cfg.threshold2);
    wa_puts(" ");
    wa_put_int(cfg.transition_ms);
    wa_puts(" ");
    wa_put_int(cfg.session_gap_ms);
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

static int wa_parse_conf(const char *line, struct wa_config *cfg) {
    const char *p = line + 4; /* after "CONF" */
    int32_t enabled;
    int32_t speed_mode;
    int32_t threshold1;
    int32_t threshold2;
    int32_t transition_ms;
    int32_t session_gap_ms;
    int32_t min_move;

    if (!wa_parse_int(&p, &enabled) || !wa_parse_int(&p, &speed_mode) ||
        !wa_parse_int(&p, &threshold1) || !wa_parse_int(&p, &threshold2) ||
        !wa_parse_int(&p, &transition_ms) || !wa_parse_int(&p, &session_gap_ms) ||
        !wa_parse_int(&p, &min_move)) {
        return -EINVAL;
    }

    wa_skip_spaces(&p);
    if (*p != '\0') {
        return -EINVAL;
    }

    if (enabled < 0 || enabled > 1 || speed_mode < 1 || speed_mode > 2) {
        return -EINVAL;
    }
    if (threshold1 < 0 || (uint32_t)threshold1 > WA_MAX_THRESHOLD || threshold2 < 0 ||
        (uint32_t)threshold2 > WA_MAX_THRESHOLD) {
        return -EINVAL;
    }
    if (transition_ms < 0 || transition_ms > 1000 || session_gap_ms < 10 ||
        session_gap_ms > 5000 || min_move < 0 || min_move > 100) {
        return -EINVAL;
    }

    memset(cfg, 0, sizeof(*cfg));
    cfg->enabled = (uint8_t)enabled;
    cfg->speed_mode = (uint8_t)speed_mode;
    cfg->threshold1 = (uint32_t)threshold1;
    cfg->threshold2 = (uint32_t)threshold2;
    cfg->transition_ms = (uint16_t)transition_ms;
    cfg->session_gap_ms = (uint16_t)session_gap_ms;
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
        wa_puts("UFA-WINACCEL 5 2 1000000000\r\n");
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
        wa_puts("PING | INFO | GET | CONF <enabled> <mode> <t1> <t2> <trans_ms> <gap_ms> "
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
    wa_puts("UFA-WINACCEL 5 ready\r\n");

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
