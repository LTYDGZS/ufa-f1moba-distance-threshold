/*
 * Asymmetric ballistic Z mapping input processor
 *
 * SPDX-License-Identifier: MIT
 *
 * Sits after the PAW3395 driver and before the HID-emitting processor.  It
 * never touches dx/dy: it only maintains a global scale Z and refreshes it
 * once per report from the physical speed.
 *
 *   v = sqrt(dx^2 + dy^2) / dt              (counts per millisecond)
 *
 *   v > V_HIGH            Z += K_UP   * (v - V_HIGH) * dt   (rate limited)
 *   V_LOW <= v <= V_HIGH  dead band: Z unchanged
 *   v < V_LOW, held T_HOLD ms
 *                         Z -= K_DOWN * (V_LOW - v) * dt
 *                         K_DOWN grows linearly with the slow duration
 *
 * Z is clamped to [Z_MIN, Z_MAX].  The shrink side can be switched off at
 * build time (CONFIG_..._SHRINK_ENABLE=n) for A/B comparison.
 *
 * Z is published through ballistic_z_value() / ballistic_z_speed(); the CDC
 * telemetry thread in win_accel.c reports it as the 3rd and 4th TEL field.
 * Injected synthetic HID events are deliberately avoided: a spare relative
 * code would be forwarded by the input listener and reach the host.
 */

#define DT_DRV_COMPAT zmk_input_processor_ballistic_z

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <drivers/input_processor.h>

#include <stdbool.h>
#include <stdint.h>

#define BZ_SCALE_MILLI 1000
#define BZ_US_PER_MS 1000

struct bz_state {
    uint32_t z_milli;
    uint32_t slow_ms;
    uint64_t last_us;
    bool have_last;
    bool have_x;
    bool have_y;
    int32_t dx;
    int32_t dy;
};

static struct bz_state bz_states[CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_MAX_LISTENERS];
static volatile uint32_t bz_published_z = BZ_SCALE_MILLI;
static volatile uint32_t bz_published_v = 0;

uint32_t ballistic_z_value(void) { return bz_published_z; }
uint32_t ballistic_z_speed(void) { return bz_published_v; }

static uint32_t bz_isqrt(uint64_t value) {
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

static struct bz_state *bz_state_for(uint8_t index) {
    if (index >= ARRAY_SIZE(bz_states)) {
        index = 0;
    }
    return &bz_states[index];
}

static void bz_update(struct bz_state *st, int32_t dx, int32_t dy) {
    uint64_t now_us = k_ticks_to_us_floor64(k_uptime_ticks());
    uint64_t dt_us;
    uint32_t dt_ms;
    uint32_t mag;

    if (st->have_last) {
        dt_us = now_us - st->last_us;
    } else {
        dt_us = 0;
        st->have_last = true;
    }
    st->last_us = now_us;

    if (dt_us == 0) {
        dt_us = BZ_US_PER_MS;
    }
    dt_ms = (uint32_t)MAX(1ULL, dt_us / BZ_US_PER_MS);

    mag = bz_isqrt((int64_t)dx * dx + (int64_t)dy * dy);

    /* v in 0.001 counts/ms */
    uint32_t v_milli = (uint32_t)(((uint64_t)mag * BZ_SCALE_MILLI) / dt_ms);
    uint32_t z = st->z_milli;
    const uint32_t v_low = CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_V_LOW_MILLI;
    const uint32_t v_high = CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_V_HIGH_MILLI;

    if (v_milli > v_high) {
        uint64_t rise = (uint64_t)CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_K_UP_MILLI *
                        (v_milli - v_high) * dt_ms / 1000000ULL;
        uint64_t cap = (uint64_t)CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_UP_RATE_MAX_MILLI *
                       dt_ms / 1000ULL;

        if (rise > cap) {
            rise = cap;
        }
        if (rise == 0 && v_milli > v_high) {
            rise = 1;
        }
        z = (uint32_t)MIN((uint64_t)z + rise,
                          (uint64_t)CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_Z_MAX_MILLI);
        st->slow_ms = 0;
    } else if (v_milli < v_low) {
        st->slow_ms += dt_ms;
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_SHRINK_ENABLE)
        const uint32_t hold = CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_T_HOLD_MS;

        if (st->slow_ms >= hold) {
            uint32_t over = st->slow_ms - hold;
            uint64_t k_eff = CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_K_DOWN_MILLI;

            /* K_DOWN grows linearly with how long the slow motion has lasted */
            k_eff += k_eff * over / MAX(hold, 1U);
            k_eff = MIN(k_eff,
                        (uint64_t)CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_K_DOWN_MAX_MILLI);

            uint64_t fall = k_eff * (v_low - v_milli) * dt_ms / 1000000ULL;

            if (fall == 0) {
                fall = 1;
            }
            z = (fall >= z) ? (uint32_t)CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_Z_MIN_MILLI
                            : (uint32_t)MAX((uint64_t)z - fall,
                                            (uint64_t)CONFIG_ZMK_INPUT_PROCESSOR_BALLISTIC_Z_Z_MIN_MILLI);
        }
#endif
    } else {
        st->slow_ms = 0;
    }

    st->z_milli = z;
    bz_published_z = z;
    bz_published_v = v_milli;
}

static int bz_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    struct bz_state *st = bz_state_for(state ? state->input_device_index : 0);

    if (event->code == INPUT_REL_X) {
        st->dx = event->value;
        st->have_x = true;
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code == INPUT_REL_Y) {
        st->dy = event->value;
        st->have_y = true;
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (!event->sync) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t dx = st->have_x ? st->dx : 0;
    int32_t dy = st->have_y ? st->dy : 0;

    st->have_x = false;
    st->have_y = false;

    bz_update(st, dx, dy);
    return ZMK_INPUT_PROC_CONTINUE;
}

static int bz_init(const struct device *dev) {
    ARG_UNUSED(dev);

    for (size_t i = 0; i < ARRAY_SIZE(bz_states); i++) {
        bz_states[i].z_milli = BZ_SCALE_MILLI;
    }
    return 0;
}

static const struct zmk_input_processor_driver_api bz_driver_api = {
    .handle_event = bz_handle_event,
};

#define BZ_INST(n)                                                                                 \
    DEVICE_DT_INST_DEFINE(n, bz_init, NULL, NULL, NULL, POST_KERNEL,                               \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &bz_driver_api);

DT_INST_FOREACH_STATUS_OKAY(BZ_INST)
