#pragma once

#include "can_interface.h"
#include "esp_err.h"
#include <stdint.h>

// High-level Tesla vehicle-control commands.
//
// The Android app writes a small [opcode][value] packet to the BLE control
// characteristic (CADA0004); the firmware bit-packs the corresponding Tesla
// DBC signal into a CAN frame and transmits it on the vehicle bus.
// The opcodes that aren't features. The rest are in main/features.c.
typedef enum {
    // Which action an N-finger tap on the car's screen runs:
    //   value = (fingers << 8) | action, a code from the taps in features.c (0 = none).
    VC_CMD_MULTI_FINGER_ACTION = 0x40,
    // Opens a window during which one new device may pair. value is ignored.
    VC_CMD_ENTER_PAIRING = 0x42,
    // Restarts the ESP32. value is ignored.
    VC_CMD_REBOOT = 0x44,
    // Keepalive, handled in the BLE layer, never queued. Sent every ~15 s;
    // after the first ping, 60 s of silence drops the link. value is ignored.
    VC_CMD_PING = 0x45,
} vehicle_control_opcode_t;

// Create the command queue and worker task. Call once at startup.
esp_err_t vehicle_control_init(void);

// Enqueue a control command for transmission. Non-blocking and safe to call
// from the BLE GATT write callback. Returns ESP_ERR_INVALID_ARG for an unknown
// opcode, ESP_ERR_INVALID_STATE if not initialized.
esp_err_t vehicle_control_submit(uint8_t opcode, uint16_t value);
