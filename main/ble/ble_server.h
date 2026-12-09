#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Initialize NimBLE stack and GATT server
esp_err_t ble_server_init(void);

// Start advertising
esp_err_t ble_server_start(void);

// A device that gets the CAN stream.
typedef struct {
    uint16_t conn;     // connection handle
    uint8_t  slot;     // its CAN filter slot (can_filter_wants)
    bool     primary;  // the first in the list: gets each batch first
    bool     compact;  // it asked for compact packets (0x52 01)
} ble_receiver_t;

// The devices that get the CAN stream, primary first (see
// ble_stream_pick_primary); none during an OTA update.
size_t ble_server_receivers(ble_receiver_t *out, size_t max);

// True if a packet for this device would be taken now: not during an OTA update, and not while the device's
// earlier packets are still waiting (each device has a few buffers of its own) or the shared pool is at its
// reserve (counted as refused). Check before building a packet.
bool ble_server_can_notify(const ble_receiver_t *r);

// Send a packet of CAN frames (ble_stream.h formats, at most 512 bytes) to one device as a BLE notification,
// after ble_server_can_notify(). ESP_OK if the notification was queued.
esp_err_t ble_server_notify_to(const ble_receiver_t *r, const uint8_t *data, size_t len);

// Frames merged and lost in a stream slot's queue since the last call (main.c owns the queues). For the minute
// summary.
void stream_queue_stats(uint8_t slot, uint32_t *merged, uint32_t *overflow);

// Largest notification this connection carries in one piece (ATT_MTU - 3); 0 if it is gone.
size_t ble_server_payload(uint16_t conn);

// True if this connection may write (encrypted and not in read-only mode): app channel and firmware update.
bool ble_server_can_write(uint16_t conn);

// Check if a client is connected and subscribed to notifications
bool ble_server_is_connected(void);

// Get the current BLE connection handle (BLE_HS_CONN_HANDLE_NONE if not connected)
uint16_t ble_server_get_conn_handle(void);

// Open a pairing window so one new (not-yet-bonded) device can pair. Called when
// an already-paired device requests it. The current connection (normally the
// requester) is dropped to free the single connection slot; the requesting app
// pauses its auto-reconnect for the window so the new device can take the slot.
// The window auto-closes after a timeout or once a new device pairs. With no
// bonds yet the device is always pairable, so this is only meaningful once at
// least one device is bonded.
void ble_server_enter_pairing_mode(void);

// Wipe all bonds, rotate to a fresh address, and reboot. Does not return.
void ble_server_factory_reset(void);
