#include "ble_stream.h"

#include <string.h>

// Compact frames carry an 11-bit id and a bus below 32. Others (the firmware's diagnostic records) keep the
// original format.
static bool fits_compact(const can_tagged_frame_t *f)
{
    return !f->frame.extended && f->frame.id <= 0x7FF && f->bus_id < 32;
}

size_t ble_stream_build(const can_tagged_frame_t *frames, int count, int *from, uint8_t *buf, size_t buf_size,
                        bool compact, bool rest, ble_stream_want_fn want, void *ctx)
{
    size_t pos = 1;
    uint8_t n = 0;
    for (; *from < count; (*from)++) {
        const can_tagged_frame_t *f = &frames[*from];
        if (compact ? !fits_compact(f) : rest && fits_compact(f)) continue;
        if (want && !want(f, ctx)) continue;
        uint8_t len = f->frame.dlc > 8 ? 8 : f->frame.dlc;  // DashPilot expects classic CAN (max 8)
        if (pos + (compact ? 3 : 10) + len > buf_size) break;
        if (compact) {
            uint16_t h = (uint16_t)(f->frame.id | f->bus_id << 11);
            buf[pos++] = (uint8_t)h;
            buf[pos++] = (uint8_t)(h >> 8);
        } else {
            uint32_t ts = f->timestamp_us, id = f->frame.id;
            buf[pos + 0] = (uint8_t)ts;
            buf[pos + 1] = (uint8_t)(ts >> 8);
            buf[pos + 2] = (uint8_t)(ts >> 16);
            buf[pos + 3] = (uint8_t)(ts >> 24);
            buf[pos + 4] = f->bus_id;
            buf[pos + 5] = (uint8_t)id;
            buf[pos + 6] = (uint8_t)(id >> 8);
            buf[pos + 7] = (uint8_t)(id >> 16);
            buf[pos + 8] = (uint8_t)(id >> 24);
            pos += 9;
        }
        buf[pos++] = len;
        memcpy(&buf[pos], f->frame.data, len);
        pos += len;
        n++;
    }
    buf[0] = compact ? BLE_COMPACT_MARK : n;
    return n ? pos : 0;
}

int ble_stream_pick_primary(const ble_stream_cand_t *c, int n)
{
    int best = -1;
    // Claimed writable receivers first, then writable ones, then any receiver.
    for (int pass = 0; pass < 3 && best < 0; pass++) {
        for (int i = 0; i < n; i++) {
            if (!c[i].receiver || (pass < 2 && !c[i].writable) || (pass == 0 && !c[i].claimed)) continue;
            // Among claimed devices the last claim wins, so a resubscribe alone does not move the primary.
            if (best < 0 || (pass == 0 ? c[i].claim_seq > c[best].claim_seq : c[i].sub_seq > c[best].sub_seq)) best = i;
        }
    }
    return best;
}

bool ble_coalesce_put(ble_coalesce_t *c, const can_tagged_frame_t *f)
{
    ble_latest_t *e = NULL;
    for (uint16_t i = 0; i < c->n; i++) {
        if (c->e[i].id == f->frame.id && c->e[i].bus_id == f->bus_id && c->e[i].extended == f->frame.extended) {
            e = &c->e[i];
            c->merged++;
            break;
        }
    }
    if (!e) {
        if (c->n >= BLE_COALESCE_MAX) {
            c->overflow++;
            return false;
        }
        e = &c->e[c->n++];
        e->id = f->frame.id;
        e->bus_id = f->bus_id;
        e->extended = f->frame.extended;
    }
    e->timestamp_us = f->timestamp_us;
    e->len = f->frame.dlc > 8 ? 8 : f->frame.dlc;  // DashPilot expects classic CAN (max 8)
    memcpy(e->data, f->frame.data, e->len);
    return true;
}

static bool latest_fits_compact(const ble_latest_t *e)
{
    return !e->extended && e->id <= 0x7FF && e->bus_id < 32;
}

size_t ble_coalesce_pack(const ble_coalesce_t *c, bool packed[BLE_COALESCE_MAX], uint8_t *buf, size_t buf_size,
                         bool compact)
{
    memset(packed, 0, sizeof(bool) * BLE_COALESCE_MAX);
    if (compact) {
        bool any = false;
        for (uint16_t i = 0; i < c->n && !any; i++) any = latest_fits_compact(&c->e[i]);
        compact = any;  // nothing left that fits: the rest go in the original format
    }
    size_t pos = 1;
    uint8_t n = 0;
    for (uint16_t i = 0; i < c->n && n < 0x7F; i++) {
        const ble_latest_t *e = &c->e[i];
        if (compact && !latest_fits_compact(e)) continue;
        if (pos + (compact ? 3 : 10) + e->len > buf_size) break;
        if (compact) {
            uint16_t h = (uint16_t)(e->id | e->bus_id << 11);
            buf[pos++] = (uint8_t)h;
            buf[pos++] = (uint8_t)(h >> 8);
        } else {
            uint32_t ts = e->timestamp_us, id = e->id;
            buf[pos + 0] = (uint8_t)ts;
            buf[pos + 1] = (uint8_t)(ts >> 8);
            buf[pos + 2] = (uint8_t)(ts >> 16);
            buf[pos + 3] = (uint8_t)(ts >> 24);
            buf[pos + 4] = e->bus_id;
            buf[pos + 5] = (uint8_t)id;
            buf[pos + 6] = (uint8_t)(id >> 8);
            buf[pos + 7] = (uint8_t)(id >> 16);
            buf[pos + 8] = (uint8_t)(id >> 24);
            pos += 9;
        }
        buf[pos++] = e->len;
        memcpy(&buf[pos], e->data, e->len);
        pos += e->len;
        packed[i] = true;
        n++;
    }
    buf[0] = compact ? BLE_COMPACT_MARK : n;
    return n ? pos : 0;
}

bool ble_conn_should_reask(uint16_t itvl, int status, uint8_t tries, uint32_t since_last_ask_s)
{
    if (status == 0 && itvl <= BLE_FAST_ITVL_MAX) return false;   // fast (Android HIGH ~11-15 ms counts)
    return tries < BLE_REASK_MAX_TRIES && since_last_ask_s >= BLE_REASK_GAP_S;
}

void ble_coalesce_remove(ble_coalesce_t *c, const bool packed[BLE_COALESCE_MAX])
{
    uint16_t w = 0;
    for (uint16_t i = 0; i < c->n; i++) {
        if (!packed[i]) c->e[w++] = c->e[i];
    }
    c->n = w;
}
