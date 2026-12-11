// Host tests for stock Autosteer re-engage: the state machine, and one pass
// through the CAN tick (freshness + 0x229 checksum).

#include "ap_reengage.h"
#include "automation.h"
#include "dbc.h"
#include "vehicle_control.h"

#include <stdio.h>
#include <string.h>

int64_t g_fake_time_us;

static can_frame_t s_last;
static int s_sent;

esp_err_t can_manager_send(uint8_t bus, const can_frame_t *frame)
{
    (void)bus;
    s_last = *frame;
    s_sent++;
    return ESP_OK;
}

void automation_tick_start(automation_t *au) { (void)au; }
void automation_tick_stop(automation_t *au) { (void)au; }

extern automation_t ap_reengage_automation;

static int g_fail;
#define CHECK(cond, ...) do { \
    if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); g_fail++; } \
} while (0)

static ap_reengage_in_t car(int ap, int stalk)
{
    ap_reengage_in_t in;
    memset(&in, 0, sizeof in);
    in.ap = ap;
    in.acc = 4;
    in.gear = 4;
    in.stalk = stalk;
    in.lss = 2;
    in.speed_kph = 50;
    in.stalk_tx_ok = true;
    return in;
}

static int go(ap_reengage_sm_t *sm, int64_t t, ap_reengage_in_t in)
{
    return ap_reengage_sm_step(sm, t, &in);
}

static int64_t arm_at(ap_reengage_sm_t *sm, int mode, int stalk)
{
    ap_reengage_in_t in;
    int64_t t = 1000000;
    ap_reengage_sm_init(sm);
    sm->mode = mode;
    in = car(3, stalk);
    go(sm, t, in);
    in.ap = 2;
    t += 20000;
    CHECK(go(sm, t, in) == 0 && sm->st == AP_ST_ARMED, "arm on full detent %d", stalk);
    return t;
}

static bool listed(const dbc_hw_filter_set_t *fs, uint16_t id)
{
    for (uint8_t i = 0; i < fs->count; i++) if (fs->ids[i] == id) return true;
    return false;
}

static void test_buses(void)
{
    bool saw_39b = false;
    dbc_msg_t control = dbc_msg("DAS_control");
    dbc_msg_t right = dbc_msg("SCCM_rightStalk");
    CHECK(dbc_msg("DAS_status") < 0, "0x399 stays filter-only");
    CHECK(listed(&g_dbc_hw_filters[0], 0x399) && listed(&g_dbc_app_filters[0], 0x399),
          "app still gets chassis 0x399");
    CHECK(control >= 0 && g_dbc_messages[control].default_bus == 0 && g_dbc_messages[control].id == 0x2B9,
          "0x2B9 DAS_control is bus 0");
    CHECK(g_dbc_messages[control].period_ms == 40, "0x2B9 keeps the DBC 40 ms period");
    CHECK(!listed(&g_dbc_app_filters[0], 0x2B9) && listed(&g_dbc_hw_filters[0], 0x2B9),
          "0x2B9 is decoded on bus 0 and not forwarded");
    CHECK(right >= 0 && g_dbc_messages[right].default_bus == 1 && g_dbc_messages[right].period_ms == 100,
          "0x229 is injected on bus 1 at 100 ms");
    CHECK(listed(&g_dbc_hw_filters[1], 0x229) && !listed(&g_dbc_app_filters[1], 0x229),
          "0x229 is decoded on bus 1 and not forwarded");
    for (int i = 0; i < DBC_MESSAGE_COUNT; i++) {
        if (g_dbc_messages[i].id == 0x39B) saw_39b = g_dbc_messages[i].default_bus == 1;
    }
    CHECK(saw_39b && dbc_msg("DAS_status_39B") >= 0, "0x39B is the bus 1 DAS status");
    CHECK(listed(&g_dbc_hw_filters[1], 0x39B) && !listed(&g_dbc_app_filters[1], 0x39B),
          "0x39B is decoded on bus 1 and not forwarded");
}

static void test_drop_and_half(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = arm_at(&sm, 2, 4);
    CHECK(sm.turn == 4, "right turn latched");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    t = 0;
    in = car(5, 8);
    go(&sm, t, in);
    in.ap = 1;
    go(&sm, t + 10000, in);
    in.ap = 2;
    go(&sm, t + 30000, in);
    CHECK(sm.st == AP_ST_ARMED && sm.turn == 8, "30 ms UNAVAILABLE glitch still arms, left");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(4, 4);
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_ARMED, "ACTIVE_RESTRICTED drop arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(6, 8);
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_ARMED && sm.turn == 8, "ACTIVE_FSD drop arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 2);
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_WATCH, "half detent up does not arm");
    in = car(3, 6);
    go(&sm, 40000, in);
    in.ap = 2;
    go(&sm, 60000, in);
    CHECK(sm.st == AP_ST_WATCH, "half detent down does not arm");
    in = car(3, 7);
    go(&sm, 80000, in);
    go(&sm, 100000, in);
    CHECK(sm.st == AP_ST_WATCH, "half tap that leaves ap ACTIVE does not arm");
    in.ap = 2;
    in.stalk = 4;
    go(&sm, 120000, in);
    CHECK(sm.st == AP_ST_ARMED, "a later full-detent drop still arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 0);
    go(&sm, 0, in);
    in.ap = 1;
    go(&sm, 10000, in);
    go(&sm, 1200000, in);
    in.ap = 2;
    in.stalk = 4;
    go(&sm, 1210000, in);
    CHECK(sm.st == AP_ST_WATCH, "long UNAVAILABLE with no full detent does not arm");
}

static void test_gates(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.blind_l = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "left blind spot does not block a right change");
    in.blind_r = 1;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_BLIND, "right blind spot stops it");

    t = arm_at(&sm, 2, 8);
    in = car(2, 8);
    in.blind_r = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "right blind spot does not block a left change");
    in.blind_l = 3;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_BLIND, "SNA blind spot stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.acc = 13;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACC, "acc cancel stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.gear = 1;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_GEAR, "Park stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.gear = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_GEAR, "Reverse stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.gear = 3;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_GEAR, "Neutral stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.speed_kph = 10;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "10 kph is still fast enough");
    in.speed_kph = 9.9;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_SPEED, "under 10 kph stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.brake = 1;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_BRAKE, "brake pedal stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.brake = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_BRAKE, "invalid brake stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.hands = 1;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "hands detected is fine");
    in.hands = 2;
    go(&sm, t + 20000, in);
    CHECK(sm.why == AP_WHY_HANDS, "hands required and missing stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.lss = 7;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "lss OFF is not a fault");
    in.lss = 0;
    go(&sm, t + 20000, in);
    CHECK(sm.why == AP_WHY_LSS, "lss FAULT stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.acc = -1;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_STALE, "stale acc stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    go(&sm, t + 19999000, in);
    CHECK(sm.st == AP_ST_ARMED, "still armed just before the timeout");
    go(&sm, t + 20000000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_TIMEOUT, "arm timeout");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 4);
    in.speed_kph = 5;
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_WATCH, "no arm below 10 kph");
    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 4);
    in.gear = 1;
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_WATCH, "no arm in Park");
}

static int64_t fire_at(ap_reengage_sm_t *sm, int mode, int stalk)
{
    ap_reengage_in_t in;
    int64_t t = arm_at(sm, mode, stalk);
    in = car(2, 0);
    t += 10000;
    CHECK(go(sm, t, in) == 0 && sm->st == AP_ST_SETTLE, "blinker off starts the settle");
    in.lamp_l = 1;
    // Re-arm path: a lamp still lit is not off. Come back through armed.
    sm->st = AP_ST_ARMED;
    CHECK(go(sm, t + 10000, in) == 0 && sm->st == AP_ST_ARMED, "lamp still on holds the arm");
    in.lamp_l = 0;
    t += 20000;
    CHECK(go(sm, t, in) == 0 && sm->st == AP_ST_SETTLE, "lamps off starts the settle");
    CHECK(go(sm, t + 399000, in) == 0 && sm->st == AP_ST_SETTLE, "399 ms is not settled");
    CHECK(go(sm, t + 400000, in) == 3 && sm->st == AP_ST_FIRE, "400 ms starts DOWN_1");
    return t + 400000;
}

static void test_pulls(void)
{
    ap_reengage_sm_t single, dbl;
    ap_reengage_in_t in = car(2, 0);
    int64_t ts = fire_at(&single, 1, 4);
    int64_t td = fire_at(&dbl, 2, 8);
    CHECK(go(&single, ts + 70000, in) == 3 && single.st == AP_ST_FIRE, "single still DOWN_1 at 70 ms");
    CHECK(go(&single, ts + 80000, in) == 4, "single DOWN_2 at 80 ms");
    CHECK(go(&single, ts + 199000, in) == 4 && single.st == AP_ST_FIRE, "single still DOWN_2 at 199 ms");
    CHECK(go(&single, ts + 200000, in) == 0 && single.st == AP_ST_COOLDOWN && single.why == AP_WHY_DONE,
          "single pull ends at 200 ms");
    CHECK(go(&single, ts + 1200000, in) == 0 && single.st == AP_ST_COOLDOWN,
          "single does not pull again");

    CHECK(go(&dbl, td + 80000, in) == 4, "double first DOWN_2");
    CHECK(go(&dbl, td + 200000, in) == 0 && dbl.st == AP_ST_FIRE, "double idle gap");
    CHECK(go(&dbl, td + 310000, in) == 0 && dbl.st == AP_ST_FIRE, "gap still open at 310 ms");
    CHECK(go(&dbl, td + 320000, in) == 3 && dbl.st == AP_ST_FIRE, "second pull DOWN_1");
    CHECK(go(&dbl, td + 400000, in) == 4, "second pull DOWN_2");
    CHECK(go(&dbl, td + 510000, in) == 4 && dbl.st == AP_ST_FIRE, "second pull still going at 510 ms");
    CHECK(go(&dbl, td + 520000, in) == 0 && dbl.st == AP_ST_COOLDOWN && dbl.why == AP_WHY_DONE,
          "double pull ends at 520 ms");
    CHECK(go(&dbl, td + 2000000, in) == 0 && dbl.st == AP_ST_COOLDOWN, "double does not pull again");

    in.ap = 3;
    go(&single, ts + 1300000, in);
    CHECK(single.st == AP_ST_WATCH && single.was_active, "active again leaves cooldown");
    in.ap = 2;
    in.stalk = 4;
    go(&single, ts + 1320000, in);
    CHECK(single.st == AP_ST_ARMED, "a new active-to-drop cycle can arm");
}

static void test_aborts(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = fire_at(&sm, 2, 4);
    in = car(2, 0);
    CHECK(go(&sm, t + 320000, in) == 3, "into the second pull");
    in.acc = 13;
    CHECK(go(&sm, t + 330000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACC,
          "acc 13 aborts the second pull");
    in.acc = 4;
    CHECK(go(&sm, t + 400000, in) == 0 && sm.st == AP_ST_COOLDOWN, "no retry after abort");

    t = fire_at(&sm, 2, 4);
    in = car(3, 0);
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACTIVE,
          "ap going ACTIVE aborts the pull");
    in = car(2, 0);
    CHECK(go(&sm, t + 500000, in) == 0, "aborted pull does not finish");

    t = arm_at(&sm, 2, 4);
    in = car(3, 4);
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACTIVE, "manual re-engage disarms");
    in = car(2, 0);
    go(&sm, t + 20000, in);
    go(&sm, t + 500000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && go(&sm, t + 500000, in) == 0, "re-engage does not then auto-pull");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 8);
    go(&sm, 0, in);
    in.ap = 1;
    CHECK(go(&sm, 10000, in) == 0 && sm.st == AP_ST_ARMED, "full detent plus UNAVAILABLE arms");
    CHECK(go(&sm, 1680000, in) == 0 && sm.st == AP_ST_ARMED, "1.67 s crossing stays armed");
    in = car(2, 0);
    CHECK(go(&sm, 1690000, in) == 0 && sm.st == AP_ST_SETTLE, "AVAILABLE after the blinker is off starts settle");
    in.ap = 1;
    CHECK(go(&sm, 1700000, in) == 0 && sm.st == AP_ST_ARMED, "UNAVAILABLE during settle waits again");
    in.ap = 2;
    CHECK(go(&sm, 1710000, in) == 0 && sm.st == AP_ST_SETTLE, "AVAILABLE restarts the settle");
    CHECK(go(&sm, 2110000, in) == 3 && sm.st == AP_ST_FIRE, "then it fires");

    t = arm_at(&sm, 2, 4);
    in = car(1, 4);
    CHECK(go(&sm, t + 2000000, in) == 0 && sm.st == AP_ST_ARMED,
          "2 s UNAVAILABLE while the blinker is on stays armed");
    in = car(2, 0);
    CHECK(go(&sm, t + 2100000, in) == 0 && sm.st == AP_ST_SETTLE, "blinker off and AVAILABLE starts settle");
    CHECK(go(&sm, t + 2500000, in) == 3 && sm.st == AP_ST_FIRE, "then the pull");

    t = arm_at(&sm, 1, 8);
    in = car(1, 8);
    CHECK(go(&sm, t + 19999000, in) == 0 && sm.st == AP_ST_ARMED, "still waiting just inside the arm window");
    CHECK(go(&sm, t + 20000000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_TIMEOUT,
          "UNAVAILABLE through the arm window does not fire");

    t = fire_at(&sm, 2, 4);
    in = car(1, 0);
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_AP,
          "UNAVAILABLE during the pull aborts");
    in = car(2, 0);
    CHECK(go(&sm, t + 320000, in) == 0 && sm.st == AP_ST_COOLDOWN, "aborted pull sends nothing further");

    t = arm_at(&sm, 2, 4);
    in = car(1, 0);
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "dip as the blinker goes off does not settle yet");
    in.ap = 2;
    t += 110000;
    CHECK(go(&sm, t, in) == 0 && sm.st == AP_ST_SETTLE, "settle starts once ap is AVAILABLE again");
    CHECK(go(&sm, t + 400000, in) == 3 && sm.st == AP_ST_FIRE, "then the 400 ms settle");

    t = fire_at(&sm, 1, 4);
    in = car(2, 0);
    in.stalk_tx_ok = false;
    CHECK(go(&sm, t + 10000, in) == 0 && sm.why == AP_WHY_TX, "stale 0x229 aborts the pull");

    sm.mode = 0;
    in.stalk_tx_ok = true;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_WATCH, "off clears the machine");
}

static void observe(const char *msg, const uint8_t *data)
{
    dbc_msg_t mi = dbc_msg(msg);
    can_tagged_frame_t f;
    memset(&f, 0, sizeof f);
    f.bus_id = g_dbc_messages[mi].default_bus;
    f.frame.id = g_dbc_messages[mi].id;
    f.frame.dlc = g_dbc_messages[mi].dlc;
    memcpy(f.frame.data, data, f.frame.dlc);
    dbc_observe_frame(&f);
}

static void pack(uint8_t *d, const char *msg, const char *sig, int64_t v)
{
    dbc_pack(d, dbc_sig(dbc_msg(msg), sig), v);
}

static void feed(int ap, int stalk, bool das, bool right)
{
    uint8_t d[8];
    if (das) {
        memset(d, 0, sizeof d);
        pack(d, "DAS_status_39B", "DAS_autopilotState", ap);
        pack(d, "DAS_status_39B", "DAS_autopilotHandsOnState", 0);
        pack(d, "DAS_status_39B", "DAS_lssState", 2);
        observe("DAS_status_39B", d);
    }
    memset(d, 0, sizeof d);
    pack(d, "DAS_control", "DAS_accState", 4);
    observe("DAS_control", d);
    memset(d, 0, sizeof d);
    pack(d, "DI_systemStatus", "DI_gear", 4);
    observe("DI_systemStatus", d);
    memset(d, 0, sizeof d);
    pack(d, "DI_speed", "DI_vehicleSpeed", 1125);
    observe("DI_speed", d);
    memset(d, 0, sizeof d);
    pack(d, "SCCM_leftStalk", "SCCM_turnIndicatorStalkStatus", stalk);
    observe("SCCM_leftStalk", d);
    memset(d, 0, sizeof d);
    observe("VCLEFT_lightStatus", d);
    observe("VCRIGHT_lightStatus", d);
    if (right) {
        memset(d, 0, sizeof d);
        observe("SCCM_rightStalk", d);
    }
}

static void tick(int64_t t, int ap, int stalk, bool das, bool right)
{
    g_fake_time_us = t;
    feed(ap, stalk, das, right);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
}

static void test_tick(void)
{
    int before;
    ap_reengage_automation.init(&ap_reengage_automation);
    ap_reengage_automation.on_config(&ap_reengage_automation, VC_CMD_AP_REENGAGE, 1);
    s_sent = 0;
    tick(5000000, 3, 4, true, true);
    tick(6800000, 2, 4, false, true);
    tick(6810000, 2, 4, true, true);
    tick(6820000, 2, 0, true, true);
    tick(7600000, 2, 0, true, true);
    CHECK(s_sent == 0, "stale autopilot state does not pull (%d frames)", s_sent);

    ap_reengage_automation.init(&ap_reengage_automation);
    ap_reengage_automation.on_config(&ap_reengage_automation, VC_CMD_AP_REENGAGE, 1);
    s_sent = 0;
    tick(1000000, 3, 4, true, true);
    tick(1020000, 2, 4, true, true);
    tick(1100000, 2, 4, true, true);
    CHECK(s_sent == 0, "armed, blinker still on: no pull");
    tick(1200000, 2, 0, true, true);
    tick(1400000, 2, 0, true, true);
    tick(1590000, 2, 0, true, true);
    CHECK(s_sent == 0, "settle has not finished");
    tick(1600000, 2, 0, true, true);
    CHECK(s_sent == 1 && s_last.id == 0x229 && s_last.dlc == 3 &&
          s_last.data[0] == 0x4B && s_last.data[1] == 0x31 && s_last.data[2] == 0x00,
          "first pull frame %02X %02X %02X (want 4B 31 00)",
          s_last.data[0], s_last.data[1], s_last.data[2]);
    before = s_sent;
    g_fake_time_us = 1610000;
    feed(2, 0, true, false);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
    CHECK(s_sent == before + 1 && s_last.data[0] == 0x5D && s_last.data[1] == 0x32 && s_last.data[2] == 0x00,
          "fill frame %02X %02X %02X (want 5D 32 00)",
          s_last.data[0], s_last.data[1], s_last.data[2]);
}

int main(void)
{
    dbc_init();
    test_buses();
    test_drop_and_half();
    test_gates();
    test_pulls();
    test_aborts();
    test_tick();
    printf("%s\n", g_fail ? "TESTS FAILED" : "ALL TESTS PASSED");
    return g_fail ? 1 : 0;
}
