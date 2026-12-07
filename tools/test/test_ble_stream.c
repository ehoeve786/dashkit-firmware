// Host unit tests for the CAN stream to several devices (main/ble/ble_stream.c): packet building with a
// per-device filter and MTU, and the choice of the primary device. See tools/test/run_can_host_test.sh.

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

static bool want_bus1(const can_tagged_frame_t *f, void *ctx)
{
    (void)ctx;
    return f->bus_id == 1;
}

static void packets_follow_the_device_filter_and_mtu(void)
{
    can_tagged_frame_t b[4] = { frame(1, 0x100, 8), frame(0, 0x200, 8), frame(1, 0x300, 2), frame(1, 0x400, 8) };
    uint8_t buf[512];
    int from = 0;

    // Everything fits: count, then 18 bytes per 8-byte frame and 12 for a 2-byte one.
    size_t len = ble_stream_build(b, 4, &from, buf, sizeof(buf), false, false, NULL, NULL);
    CHECK(from == 4 && buf[0] == 4 && len == 1 + 18 + 18 + 12 + 18);
    CHECK(buf[1] == 0x04 && buf[4] == 0x01 && buf[5] == 1 && buf[6] == 0x00 && buf[7] == 0x01);  // ts LE, bus, id LE
    CHECK(buf[10] == 8 && buf[11] == 0x00 && buf[12] == 0x01);                                  // len, data

    // The device's filter skips frames it did not ask for.
    from = 0;
    len = ble_stream_build(b, 4, &from, buf, sizeof(buf), false, false, want_bus1, NULL);
    CHECK(from == 4 && buf[0] == 3 && len == 1 + 18 + 12 + 18);

    // A small MTU splits the batch at frame boundaries, each packet with its own count.
    from = 0;
    len = ble_stream_build(b, 4, &from, buf, 1 + 18, false, false, want_bus1, NULL);
    CHECK(len == 19 && buf[0] == 1 && from == 2);   // the unwanted bus-0 frame is skipped on the way
    len = ble_stream_build(b, 4, &from, buf, 1 + 18, false, false, want_bus1, NULL);
    CHECK(len == 13 && buf[0] == 1 && from == 3);
    len = ble_stream_build(b, 4, &from, buf, 1 + 18, false, false, want_bus1, NULL);
    CHECK(len == 19 && buf[0] == 1 && from == 4);

    // A frame larger than the buffer makes no progress (the caller stops).
    from = 0;
    len = ble_stream_build(b, 4, &from, buf, 10, false, false, NULL, NULL);
    CHECK(len == 0 && from == 0);

    // Nothing wanted: no packet, and the batch is consumed.
    can_tagged_frame_t z[1] = { frame(0, 0x200, 8) };
    from = 0;
    len = ble_stream_build(z, 1, &from, buf, sizeof(buf), false, false, want_bus1, NULL);
    CHECK(len == 0 && from == 1);

    // Compact: 11-bit ids only, [0x80][id | bus << 11][len][data]; the rest pass sends the others (a diagnostic
    // record) in the original format.
    can_tagged_frame_t c[2] = { frame(1, 0x100, 8), frame(0x11, 0x1DA50001, 8) };
    from = 0;
    len = ble_stream_build(c, 2, &from, buf, sizeof(buf), true, false, NULL, NULL);
    CHECK(buf[0] == BLE_COMPACT_MARK && len == 1 + 11 && from == 2);
    CHECK(buf[1] == 0x00 && buf[2] == (0x01 | 1 << 3) && buf[3] == 8);
    from = 0;
    len = ble_stream_build(c, 2, &from, buf, sizeof(buf), false, true, NULL, NULL);
    CHECK(buf[0] == 1 && len == 1 + 18 && buf[5] == 0x11);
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

int main(void)
{
    slow_links_are_asked_again_but_not_forever();
    packets_follow_the_device_filter_and_mtu();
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
