/*
 * Second HID interface: vendor feature-report channel for configuration.
 *
 * Works on any machine that accepts a plain HID device, so the config tool
 * never needs a serial port. Payload: 63 bytes,
 *   [0] opcode, [1] chunk index, [2] chunk count, [3..62] 60 data bytes.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/usb/class/usb_hid.h>

#include <stdint.h>
#include <string.h>

#include "wa_hid.h"

static const uint8_t cfg_report_desc[] = {
    0x06, 0x00, 0xFF,   /* Usage Page (Vendor Defined 0xFF00) */
    0x09, 0x01,         /* Usage (0x01) */
    0xA1, 0x01,         /* Collection (Application) */
    0x85, WA_HID_REPORT_ID, /* Report ID */
    0x15, 0x00,         /* Logical Minimum (0) */
    0x26, 0xFF, 0x00,   /* Logical Maximum (255) */
    0x75, 0x08,         /* Report Size (8) */
    0x95, WA_HID_REPORT_SIZE, /* Report Count */
    0x09, 0x02,         /* Usage (0x02) */
    0xB1, 0x02,         /* Feature (Data,Var,Abs) */
    0xC0,               /* End Collection */
};

static uint8_t cfg_reply[WA_HID_REPORT_SIZE];

static int cfg_get_report(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                          uint8_t **data) {
    if ((setup->wValue & 0xff) != WA_HID_REPORT_ID) {
        return -ENOTSUP;
    }
    *data = cfg_reply;
    *len = WA_HID_REPORT_SIZE;
    return 0;
}

static int cfg_set_report(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                          uint8_t **data) {
    if ((setup->wValue & 0xff) != WA_HID_REPORT_ID) {
        return -ENOTSUP;
    }
    if (*data == NULL || *len <= 0) {
        return -EINVAL;
    }
    wa_hid_cmd(*data, (size_t)*len, cfg_reply, sizeof(cfg_reply));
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
