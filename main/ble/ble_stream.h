#pragma once

// CAN stream to the connected devices: packet building and the choice of the primary device. Plain C with no
// NimBLE or RTOS dependencies; unit-tested on the host (tools/test/test_ble_stream.c).

#include "can_interface.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BLE_COMPACT_MARK      0x80  // first byte of a compact packet; the original format starts with a count < 0x80

// Packet formats (the first byte tells them apart):
//   original: [count][timestamp_us LE32, bus, addr LE32, len, data...]...   18 bytes per 8-byte frame
//   compact:  [0x80][id | bus << 11 (LE16), len, data]...                  11 bytes, no timestamp; 11-bit ids only

// Latest value per CAN id, kept per device while its link is behind (TODO 1c). Instead of refusing the rest of a
// batch when a device's packets are still waiting, its frames are merged here (a newer frame of the same bus and
// id replaces the waiting one) and sent when the device has room. A slow link gets fewer, fuller packets with the
// newest values; nothing of a fast link changes. Under backpressure the slow device skips intermediate frames of
// an id (and pages of a multiplexed id).
#define BLE_COALESCE_MAX 80   // ids waiting per device; above a full DashPilot filter (about 45)

typedef struct {
    uint32_t id;
    uint32_t timestamp_us;
    uint8_t  bus_id;
    uint8_t  len;             // classic CAN, at most 8
    bool     extended;
    uint8_t  data[8];
} ble_latest_t;

typedef struct {
    ble_latest_t e[BLE_COALESCE_MAX];
    uint16_t     n;
    uint32_t     merged;      // frames replaced by a newer one of the same id
    uint32_t     overflow;    // frames lost because the table was full
} ble_coalesce_t;

// Adds a frame, replacing a waiting one of the same bus and id. False (counted) if the table is full.
bool ble_coalesce_put(ble_coalesce_t *c, const can_tagged_frame_t *f);
// Packs waiting frames, oldest first, into one packet and marks them in packed[]. A compact device gets a compact
// packet while any waiting frame fits that format, then the others in the original format. 0 if nothing waits.
size_t ble_coalesce_pack(const ble_coalesce_t *c, bool packed[BLE_COALESCE_MAX], uint8_t *buf, size_t buf_size,
                         bool compact);
// Removes the frames marked packed (after the packet was sent), keeping the order of the rest.
void ble_coalesce_remove(ble_coalesce_t *c, const bool packed[BLE_COALESCE_MAX]);

// Connection interval policy: every streaming device should sit at <= 30 ms (BLE_FAST_ITVL_MAX, 1.25 ms units).
#define BLE_FAST_ITVL_MAX   24
#define BLE_REASK_MAX_TRIES 5
#define BLE_REASK_GAP_S     5
// True if a subscribed device whose link is now at itvl (the interval in force, whatever the update's status)
// should be asked for 15-30 ms again: it is slower than 30 ms, it has had fewer than BLE_REASK_MAX_TRIES asks since
// it was last fast, and the last ask was at least BLE_REASK_GAP_S ago (no ping-pong with the phone).
bool ble_conn_should_reask(uint16_t itvl, uint8_t tries, uint32_t since_last_ask_s);

// Msys guard (ble_server.c): the stream leaves NimBLE's ATT pool (MSYS_1, which also carries every ATT response)
// enough blocks that another phone's discovery never starves. A device with packets in flight (a link that is
// behind) stops at STREAM_MSYS_RESERVE; one with none may go down to STREAM_MSYS_MIN, so a backed-up phone cannot
// hold up the other one. Both count the blocks left after the new packet has taken its own STREAM_MSYS_PER_NOTIFY
// (its ATT header; the payload stays in the device's stream pool). However many devices stream, the guard does not
// send below STREAM_MSYS_MIN (best effort: the host task can allocate between the check and the notify), and
// ble_server.c checks at compile time that this holds two full-MTU ATT packets (BLE_MSYS_BLOCKS; two devices
// discovering at once) and that MSYS_1 holds STREAM_MSYS_NEEDED for every connection, so streaming devices only
// meet the reserve when something else holds MSYS_1 blocks.
#define STREAM_PKTS            5    // packets per device in flight (8 stalled Android's discovery in 0.3.2)
#define STREAM_MSYS_RESERVE    12
#define STREAM_MSYS_MIN        11   // two 512-byte ATT responses (5 blocks of 128 B each) plus a small one
#define STREAM_MSYS_PER_NOTIFY 1
// MSYS_1 blocks for `devices` streaming devices to keep all their packets in flight with the reserve still free.
#define STREAM_MSYS_NEEDED(devices) ((devices) * STREAM_PKTS * STREAM_MSYS_PER_NOTIFY + STREAM_MSYS_RESERVE)
// Blocks a len-byte packet takes from an msys pool of block_size-byte blocks: each block starts with an os_mbuf
// header (mbuf_hdr bytes), the first also holds first_hdr bytes of packet header and leading space.
#define BLE_MSYS_BLOCKS(len, block_size, mbuf_hdr, first_hdr) \
    (((len) + (first_hdr) + (block_size) - (mbuf_hdr) - 1) / ((block_size) - (mbuf_hdr)))
bool ble_stream_msys_ok(int pool_free, bool in_flight);

// One connected device, as the primary choice sees it.
typedef struct {
    bool     receiver;   // encrypted and subscribed to the CAN stream
    bool     writable;   // not in read-only mode
    uint32_t sub_seq;    // order of its last subscribe (higher = later)
    bool     claimed;    // asked to drive the vehicle (0x4F 00)
    uint32_t claim_seq;  // order of its last claim (higher = later); a resubscribe does not change it
} ble_stream_cand_t;

// The primary device, which also drives the vehicle: among the writable receivers that claimed control (0x4F 00),
// the one that claimed last, so a claimed device stays primary when another one only resubscribes; else the
// writable receiver that subscribed last; with no writable one, the receiver that subscribed last (it gets the
// stream first, but drives nothing). -1 if none.
int ble_stream_pick_primary(const ble_stream_cand_t *c, int n);
