/*
 * Vendor HID feature-report channel for runtime configuration.
 *
 * A second HID interface (vendor usage page 0xFF00) exposes a 32-byte feature
 * report, so the host can talk to the mouse on any machine that accepts a
 * plain HID device - no serial port, no driver install.
 *
 * This is stage 1: PING/ECHO only, used to verify the interface enumerates.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/usb/class/usb_hid.h>

#include <stdint.h>
#include <string.h>

#define CFG_REPORT_ID 0x0A
#define CFG_PAYLOAD 32

static const uint8_t cfg_report_desc[] = {
    0x06, 0x00, 0xFF, /* Usage Page (Vendor Defined 0xFF00) */
    0x09, 0x01,       /* Usage (0x01) */
    0xA1, 0x01,       /* Collection (Application) */
    0x15, 0x00,       /* Logical Minimum (0) */
    0x26, 0xFF, 0x00, /* Logical Maximum (255) */
    0x75, 0x08,       /* Report Size (8) */
    0x95, CFG_PAYLOAD,/* Report Count */
    0x09, 0x02,       /* Usage (0x02) */
    0xB1, 0x02,       /* Feature (Data,Var,Abs) */
    0xC0,             /* End Collection */
};

static uint8_t cfg_report[CFG_PAYLOAD];

static int cfg_get_report(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                          uint8_t **data) {
    if ((setup->wValue & 0xff) != CFG_REPORT_ID) {
        return -ENOTSUP;
    }
    *data = cfg_report;
    *len = CFG_PAYLOAD;
    return 0;
}

static int cfg_set_report(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                          uint8_t **data) {
    if ((setup->wValue & 0xff) != CFG_REPORT_ID) {
        return -ENOTSUP;
    }
    memset(cfg_report, 0, sizeof(cfg_report));
    if (*data != NULL && *len > 0) {
        memcpy(cfg_report, *data, MIN((size_t)*len, sizeof(cfg_report)));
    }
    /* echo back with a marker so the host can verify the round trip */
    cfg_report[0] = 0x5A;
    return 0;
}

static const struct hid_ops cfg_ops = {
    .get_report = cfg_get_report,
    .set_report = cfg_set_report,
};

static int cfg_hid_init(void) {
    const struct device *dev = device_get_binding("HID_1");

    if (dev == NULL) {
        return -EINVAL;
    }
    usb_hid_register_device(dev, cfg_report_desc, sizeof(cfg_report_desc), &cfg_ops);
    usb_hid_init(dev);
    return 0;
}

SYS_INIT(cfg_hid_init, APPLICATION, 99);
