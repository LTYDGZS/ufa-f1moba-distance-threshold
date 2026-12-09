/*
 * UFA HID configuration channel: wire protocol definitions.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#define WA_HID_REPORT_ID 0x0A
#define WA_HID_REPORT_SIZE 63

#define WA_HID_OP_PING 0x01
#define WA_HID_OP_GET 0x02
#define WA_HID_OP_SET 0x03
#define WA_HID_OP_SAVE 0x04
#define WA_HID_OP_RESET 0x05
#define WA_HID_OP_BOOT 0x06
#define WA_HID_OP_STATUS 0x07

#define WA_HID_OK 0xA5
#define WA_HID_ERR 0xEE

/* number of uint32 values in the wire struct */
#define WA_WIRE_WORDS 40
#define WA_WIRE_BYTES (WA_WIRE_WORDS * 4)
#define WA_HID_CHUNK 60
#define WA_HID_CHUNKS ((WA_WIRE_BYTES + WA_HID_CHUNK - 1) / WA_HID_CHUNK)

int wa_hid_cmd(const uint8_t *in, size_t len, uint8_t *out, size_t out_len);
