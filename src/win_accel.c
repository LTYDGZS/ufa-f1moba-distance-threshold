/*
 * UFA Windows legacy mouse acceleration (win32k DoMouseAccel port)
 *
 * SPDX-License-Identifier: MIT
 *
 * Faithful port of the pre-XP / MouseSpeed==2 pointer acceleration found in
 * Windows ntuser (kernel/ntinput.c, DoMouseAccel):
 *
 *     LONG DoMouseAccel(LONG Delta)
 *     {
 *         LONG newDelta = Delta;
 *         if (abs(Delta) > gMouseThresh1) {
 *             newDelta *= 2;
 *             if ((abs(Delta) > gMouseThresh2) && (gMouseSpeed == 2)) {
 *                 newDelta *= 2;               // 4x total
 *             }
 *         }
 *         return newDelta;
 *     }
 *
 * It is applied per axis and per input report, exactly like Win32k applies it
 * per mouse event.  No speed integration, no curves, no sensitivity scaling:
 * Windows itself still applies MouseSensitivity to whatever this firmware
 * emits, so applying it here would double-scale.
 *
 * Configuration comes over a USB CDC ACM serial port:
 *     PING
 *     GET
 *     SET <mode> <threshold1> <threshold2>
 *     SAVE
 *     RESET
 *     INFO
 *
 * Every accepted SET is written to Zephyr settings (NVS) before it is
 * acknowledged, so unplugging immediately afterwards does not lose it.
 */

#define DT_DRV_COMPAT zmk_input_processor_win_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <drivers/input_processor.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define WA_MAGIC 0x57414331u /* "WAC1" */
#define WA_VERSION 1
#define WA_MAX_LINE 128
#define WA_MAX_THRESHOLD 1000

struct wa_config {
    uint32_t magic;
    uint16_t version;
    uint8_t mode;      /* 0 = off, 1 = threshold 1 only, 2 = both thresholds */
    uint8_t reserved;
    uint16_t threshold1;
    uint16_t threshold2;
    uint16_t reserved2;
    uint32_t crc;
};

struct wa_state {
    uint32_t cfg_gen;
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

static bool wa_validate_fields(const struct wa_config *cfg) {
    if (cfg->mode > 2) {
        return false;
    }
    if (cfg->threshold1 > WA_MAX_THRESHOLD || cfg->threshold2 > WA_MAX_THRESHOLD) {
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
    cfg->mode = 1;
    cfg->threshold1 = 6;
    cfg->threshold2 = 10;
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
}

/* Windows DoMouseAccel(), one axis at a time. */
static int32_t wa_accel_axis(const struct wa_config *cfg, int32_t delta) {
    int32_t magnitude = delta < 0 ? -delta : delta;

    if (cfg->mode == 0 || cfg->threshold1 == 0) {
        return delta;
    }
    if (magnitude > (int32_t)cfg->threshold1) {
        delta *= 2;
        if (cfg->mode == 2 && cfg->threshold2 != 0 &&
            magnitude > (int32_t)cfg->threshold2) {
            delta *= 2;
        }
    }
    return delta;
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
        return ZMK_INPUT_PROC_CONTINUE;
    }

    event->value = CLAMP(wa_accel_axis(&st->cfg, event->value), -32767, 32767);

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
    wa_put_int(cfg.threshold1);
    wa_puts(" ");
    wa_put_int(cfg.threshold2);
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
    bool negative = false;

    wa_skip_spaces(&p);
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

static int wa_parse_set(const char *line, struct wa_config *out) {
    const char *p = line + 3; /* after "SET" */
    int32_t mode;
    int32_t threshold1;
    int32_t threshold2;

    if (!wa_parse_int(&p, &mode) || !wa_parse_int(&p, &threshold1) ||
        !wa_parse_int(&p, &threshold2)) {
        return -EINVAL;
    }

    wa_skip_spaces(&p);
    if (*p != '\0') {
        return -EINVAL;
    }

    if (mode < 0 || mode > 2 || threshold1 < 0 || threshold1 > WA_MAX_THRESHOLD ||
        threshold2 < 0 || threshold2 > WA_MAX_THRESHOLD) {
        return -EINVAL;
    }

    struct wa_config cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = (uint8_t)mode;
    cfg.threshold1 = (uint16_t)threshold1;
    cfg.threshold2 = (uint16_t)threshold2;
    wa_finish_config(&cfg);
    *out = cfg;
    return 0;
}

static void wa_process_line(char *line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }

    if (!strcmp(line, "PING")) {
        wa_puts("PONG\r\n");
    } else if (!strcmp(line, "INFO")) {
        wa_puts("UFA-WINACCEL 1 2 1000\r\n");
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
    } else if (!strncmp(line, "SET ", 4)) {
        struct wa_config cfg;
        int rc = wa_parse_set(line, &cfg);

        if (rc < 0) {
            wa_puts("ERR range\r\n");
        } else if (wa_save_config(&cfg) < 0) {
            wa_puts("ERR save\r\n");
        } else {
            wa_publish(&cfg);
            wa_puts("OK\r\n");
        }
    } else if (!strcmp(line, "HELP")) {
        wa_puts("PING | INFO | GET | SET <mode> <t1> <t2> | SAVE | RESET\r\n");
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
    wa_puts("UFA-WINACCEL 1 ready\r\n");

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
