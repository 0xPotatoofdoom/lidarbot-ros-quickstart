// USB gamepad on the board's USB-A port (ESP32-S3 USB host, GPIO 19/20).
// Made for the kit's 2.4 GHz "PS2" receiver (USB 0079:181c, "Controller", a HID gamepad whose
// 9-byte report was mapped on 2026-12-20, firmware/usb_probe): other devices are ignored.
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Button bits in gamepad_t.buttons (the report's own order).
#define GP_CROSS    (1u << 0)
#define GP_CIRCLE   (1u << 1)
#define GP_SQUARE   (1u << 3)
#define GP_TRIANGLE (1u << 4)
#define GP_L1       (1u << 6)
#define GP_R1       (1u << 7)
#define GP_L2       (1u << 8)
#define GP_R2       (1u << 9)
#define GP_SELECT   (1u << 10)
#define GP_START    (1u << 11)
#define GP_L3       (1u << 13)
#define GP_R3       (1u << 14)
#define GP_BUTTONS  15

typedef struct {
    bool present;            // the receiver is plugged in and reporting (switched-off pad: all neutral)
    uint16_t buttons;        // GP_* bits
    int hat;                 // D-pad: 0 up, 1 up-right, 2 right ... 7 up-left; -1 centred
    float lx, ly, rx, ry;    // sticks -1..1: x right positive, y UP positive
    float l2, r2;            // analog triggers 0..1
    uint32_t reports;        // reports received since boot
} gamepad_t;

void gamepad_start(void);
gamepad_t gamepad_get(void);
// Decoded from a raw 9-byte report (exposed for the host test).
void gamepad_parse(const uint8_t *r, gamepad_t *g);
