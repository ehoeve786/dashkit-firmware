// Host unit tests for the CAN stream to several devices (main/ble/ble_stream.c): packet layout, the latest
// value per id while a link is behind, and the choice of the primary device. See tools/test/run_can_host_test.sh.

#include "ble_stream.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
            failures++;                                                   \
        }                                                                 \
    } while (0)

static can_tagged_frame_t frame(uint8_t bus, uint32_t id, uint8_t dlc)
{
    can_tagged_frame_t f;
    memset(&f, 0, sizeof(f));
    f.bus_id = bus;
    f.frame.id = id;
    f.frame.dlc = dlc;
    for (uint8_t i = 0; i < dlc && i < 8; i++) f.frame.data[i] = (uint8_t)(id + i);
    f.timestamp_us = 0x01020304;
    return f;
}

static void original_format_layout(void)
{
    static ble_coalesce_t c;
    memset(&c, 0, sizeof(c));
    bool packed[BLE_COALESCE_MAX];
    uint8_t buf[64];
    can_tagged_frame_t a = frame(1, 0x100, 8), b = frame(0, 0x300, 2);
    CHECK(ble_coalesce_put(&c, &a) && ble_coalesce_put(&c, &b));

    // Count, then 18 bytes per 8-byte frame and 12 for a 2-byte one.
    size_t len = ble_coalesce_pack(&c, packed, buf, sizeof(buf), false);
    CHECK(buf[0] == 2 && len == 1 + 18 + 12);
    CHECK(buf[1] == 0x04 && buf[4] == 0x01 && buf[5] == 1 && buf[6] == 0x00 && buf[7] == 0x01);  // ts LE, bus, id LE
    CHECK(buf[10] == 8 && buf[11] == 0x00 && buf[12] == 0x01);                                  // len, data

    // A frame larger than the buffer is not packed.
    CHECK(ble_coalesce_pack(&c, packed, buf, 10, false) == 0 && !packed[0]);
}

static void primary_is_the_last_writable_subscriber(void)
{
    ble_stream_cand_t c[4] = {
        { true, true, 5, false, 0 },   // phone A
        { true, false, 9, false, 0 },   // head-up display, read-only, subscribed last
        { false, true, 12, false, 0 },  // connected, not subscribed
        { true, true, 7, false, 0 },   // phone B
    };
    CHECK(ble_stream_pick_primary(c, 4) == 3);     // a read-only device never takes over
    c[3].writable = false;
    CHECK(ble_stream_pick_primary(c, 4) == 0);
    c[0].writable = false;
    CHECK(ble_stream_pick_primary(c, 4) == 1);     // only read-only devices: the latest still gets the stream first
    c[0].writable = c[3].writable = true;
    c[0].claimed = true;
    CHECK(ble_stream_pick_primary(c, 4) == 0);     // claimed control: stays primary though B subscribed later
    c[0].writable = false;
    CHECK(ble_stream_pick_primary(c, 4) == 3);     // claimed, then read-only: no longer first
    c[0].receiver = c[1].receiver = c[3].receiver = false;
    CHECK(ble_stream_pick_primary(c, 4) == -1);
}

static void claimed_primary_is_sticky(void)
{
    ble_stream_cand_t c[2] = {
        { true, true, 3, true, 1 },   // iPhone: claimed first
        { true, true, 4, true, 2 },   // Android: claimed later
    };
    CHECK(ble_stream_pick_primary(c, 2) == 1);     // the last claim wins
    c[0].sub_seq = 9;
    CHECK(ble_stream_pick_primary(c, 2) == 1);     // a resubscribe alone does not take over
    c[1].writable = false; c[1].claimed = false;   // Android goes to the background: read-only
    CHECK(ble_stream_pick_primary(c, 2) == 0);
    c[1].sub_seq = 12;
    CHECK(ble_stream_pick_primary(c, 2) == 0);     // its background resubscribe does not take over either
    c[1].writable = true; c[1].claimed = true; c[1].claim_seq = 3;
    CHECK(ble_stream_pick_primary(c, 2) == 1);     // back on screen, it claims again
}

static void slow_device_gets_the_latest_value_per_id(void)
{
    static ble_coalesce_t c;
    memset(&c, 0, sizeof(c));
    bool packed[BLE_COALESCE_MAX];
    uint8_t buf[64];

    can_tagged_frame_t a1 = frame(1, 0x100, 8), b = frame(1, 0x200, 8), a2 = frame(1, 0x100, 8), d = frame(0x11, 0x1DA50001, 8);
    a1.frame.data[0] = 1;
    a2.frame.data[0] = 2;
    CHECK(ble_coalesce_put(&c, &a1) && ble_coalesce_put(&c, &b) && ble_coalesce_put(&c, &a2));
    CHECK(c.n == 2 && c.merged == 1);                 // the newer 0x100 replaced the waiting one, in place

    CHECK(ble_coalesce_put(&c, &d));                  // a diagnostic record: original format only
    size_t len = ble_coalesce_pack(&c, packed, buf, sizeof(buf), true);
    CHECK(buf[0] == BLE_COMPACT_MARK && len == 1 + 2 * 11);
    CHECK(packed[0] && packed[1] && !packed[2]);
    CHECK(buf[1] == 0x00 && buf[2] == (0x01 | 1 << 3) && buf[4] == 2);   // 0x100 on bus 1, newest data
    ble_coalesce_remove(&c, packed);
    CHECK(c.n == 1 && c.e[0].id == 0x1DA50001);

    len = ble_coalesce_pack(&c, packed, buf, sizeof(buf), true);    // only the record is left: original format
    CHECK(buf[0] == 1 && len == 1 + 18 && buf[5] == 0x11 && packed[0]);
    ble_coalesce_remove(&c, packed);
    CHECK(c.n == 0 && ble_coalesce_pack(&c, packed, buf, sizeof(buf), true) == 0);

    // Not removed when the packet was not sent: still waiting, and merged into.
    CHECK(ble_coalesce_put(&c, &a1));
    len = ble_coalesce_pack(&c, packed, buf, sizeof(buf), false);
    CHECK(len == 1 + 18 && c.n == 1);
    CHECK(ble_coalesce_put(&c, &a2) && c.n == 1 && c.e[0].data[0] == 2);

    // A packet holds what fits; the rest waits for the next one.
    memset(&c, 0, sizeof(c));
    for (uint32_t id = 0x300; id < 0x308; id++) {
        can_tagged_frame_t f = frame(0, id, 8);
        CHECK(ble_coalesce_put(&c, &f));
    }
    len = ble_coalesce_pack(&c, packed, buf, 1 + 3 * 11, true);
    CHECK(len == 1 + 3 * 11);
    ble_coalesce_remove(&c, packed);
    CHECK(c.n == 5 && c.e[0].id == 0x303);

    // Full: a new id is counted and dropped, a waiting id still merges.
    memset(&c, 0, sizeof(c));
    for (uint32_t id = 0; id < BLE_COALESCE_MAX; id++) {
        can_tagged_frame_t f = frame(0, id, 8);
        CHECK(ble_coalesce_put(&c, &f));
    }
    can_tagged_frame_t extra = frame(0, 0x7FF, 8), again = frame(0, 5, 8);
    CHECK(!ble_coalesce_put(&c, &extra) && c.overflow == 1);
    CHECK(ble_coalesce_put(&c, &again) && c.n == BLE_COALESCE_MAX);
}

static void slow_links_are_asked_again_but_not_forever(void)
{
    CHECK(!ble_conn_should_reask(12, 0, 100));               // 15 ms: fine
    CHECK(!ble_conn_should_reask(9, 0, 100));                // Android HIGH 11.25 ms: fine
    CHECK(!ble_conn_should_reask(24, 0, 100));               // 30 ms: fine (also after a status-554 collision)
    CHECK(!ble_conn_should_reask(25, 0, 4));                 // 31.25 ms but asked 4 s ago: wait
    CHECK(ble_conn_should_reask(25, 0, 100));                // 31.25 ms: ask again
    CHECK(ble_conn_should_reask(80, 0, 100));                // 100 ms (LOW_POWER): ask again
    CHECK(!ble_conn_should_reask(80, 0, BLE_REASK_GAP_S - 1));
    CHECK(!ble_conn_should_reask(80, BLE_REASK_MAX_TRIES, 100));
}

static void msys_guard_counts_the_packets_own_block(void)
{
    // A device with packets in flight leaves STREAM_MSYS_RESERVE blocks after its new packet has taken its own.
    CHECK(ble_stream_msys_ok(STREAM_MSYS_RESERVE + STREAM_MSYS_PER_NOTIFY, true));
    CHECK(!ble_stream_msys_ok(STREAM_MSYS_RESERVE + STREAM_MSYS_PER_NOTIFY - 1, true));
    // One with nothing in flight may go down to STREAM_MSYS_MIN, so a backed-up phone cannot hold up the other.
    CHECK(ble_stream_msys_ok(STREAM_MSYS_MIN + STREAM_MSYS_PER_NOTIFY, false));
    CHECK(!ble_stream_msys_ok(STREAM_MSYS_MIN + STREAM_MSYS_PER_NOTIFY - 1, false));
    CHECK(!ble_stream_msys_ok(0, false));
}

// A model of MSYS_1 and n streaming devices, each with STREAM_PKTS stream buffers, sending through the guard as
// ble_server_can_notify does; `other` blocks are held by something else (ATT responses to a slow link, the Tesla
// client). Nothing is freed, i.e. every link is behind. Returns the lowest free count; *held counts refusals.
static int stream_fill(int pool, int other, int n, int *sent_total, int *held)
{
    int free = pool - other, in_flight[8] = { 0 }, lowest = free;
    *sent_total = *held = 0;
    for (int round = 0; round < STREAM_PKTS + 1; round++) {
        for (int d = 0; d < n; d++) {
            if (in_flight[d] == STREAM_PKTS) continue;          // its own pool is full
            if (!ble_stream_msys_ok(free, in_flight[d] > 0)) {
                (*held)++;
                continue;
            }
            free -= STREAM_MSYS_PER_NOTIFY;
            in_flight[d]++;
            (*sent_total)++;
            if (free < lowest) lowest = free;
        }
    }
    return lowest;
}

static void msys_floor_holds_for_many_devices(void)
{
    // The floor leaves one full-MTU ATT response: 512 bytes in 128-byte blocks with ESP32's 16-byte os_mbuf
    // header and, in the first, the 8-byte packet header and 18 bytes of leading space.
    enum { BLOCK = 128, MBUF_HDR = 16, FIRST_HDR = 8 + 18 };
    CHECK(BLE_MSYS_BLOCKS(512, BLOCK, MBUF_HDR, FIRST_HDR) == 5);
    CHECK(BLE_MSYS_BLOCKS(86, BLOCK, MBUF_HDR, FIRST_HDR) == 1 && BLE_MSYS_BLOCKS(87, BLOCK, MBUF_HDR, FIRST_HDR) == 2);
    CHECK(STREAM_MSYS_MIN >= 2 * BLE_MSYS_BLOCKS(512, BLOCK, MBUF_HDR, FIRST_HDR));

    int sent, held;
    // MSYS_1 sized as sdkconfig.defaults (44 >= STREAM_MSYS_NEEDED(6)): 3 and 5 devices keep every packet in
    // flight and the reserve stays free.
    CHECK(STREAM_MSYS_NEEDED(6) <= 44);
    for (int n = 3; n <= 5; n++) {
        int lowest = stream_fill(44, 0, n, &sent, &held);
        CHECK(sent == n * STREAM_PKTS && held == 0);
        CHECK(lowest >= STREAM_MSYS_RESERVE);
    }
    // Something else holds most of the pool (old 32-block size, responses waiting): 5 devices go no lower than
    // STREAM_MSYS_MIN, however many devices stream, and an idle device still sends while that leaves the floor.
    for (int other = 0; other <= 32 - STREAM_MSYS_MIN - STREAM_MSYS_PER_NOTIFY; other++) {
        int lowest = stream_fill(32, other, 5, &sent, &held);
        CHECK(lowest >= STREAM_MSYS_MIN && sent > 0);
    }
    CHECK(stream_fill(32, 32 - STREAM_MSYS_MIN, 5, &sent, &held) == STREAM_MSYS_MIN && sent == 0 && held > 0);
    int lowest = stream_fill(32, 14, 5, &sent, &held);   // 18 free: one each (13), then one more to the reserve
    CHECK(lowest == STREAM_MSYS_RESERVE && sent == 6);
    lowest = stream_fill(32, 32 - STREAM_MSYS_MIN - 2, 5, &sent, &held);   // two idle devices send, to the floor
    CHECK(lowest == STREAM_MSYS_MIN && sent == 2 && held > 0);
}

int main(void)
{
    msys_floor_holds_for_many_devices();
    msys_guard_counts_the_packets_own_block();
    slow_links_are_asked_again_but_not_forever();
    original_format_layout();
    primary_is_the_last_writable_subscriber();
    claimed_primary_is_sticky();
    slow_device_gets_the_latest_value_per_id();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("ALL TESTS PASSED\n");
    return 0;
}
