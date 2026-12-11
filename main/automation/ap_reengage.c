// Re-engage stock Autosteer after a full-detent lane change drops it to AVAILABLE
// while ACC stays on. One down-pull (single) or two (double). Off unless NVS mode
// is 1 or 2. A down-pull is also shift-to-Drive, so a send requires Drive, brake
// released, and speed at least AP_REENGAGE_MIN_KPH.

#include "ap_reengage.h"
#include "automation.h"
#include "dbc.h"
#include "vehicle_control.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"
#include <string.h>

static const char *TAG = "ap_reengage";

#define NVS_NS   "ap_reengage"
#define NVS_KEY  "mode"
#define BUS_CH   0
#define BUS_VEH  1

#define DAS_FRESH_MS   1500 // 0x39B on bus 1 is about 490 ms; three periods, same idea as wiper-off
#define ACC_FRESH_MS   120  // 0x2B9 on bus 0, DBC period 40 ms
#define DI_FRESH_MS    200
#define STALK_FRESH_MS 150  // 0x249 period 50 ms, bits 16-19
#define LAMP_FRESH_MS  1500 // lamps arrive on change, same limit as signal-off
#define TX_FRESH_MS    180  // 0x229 period 100 ms, p95 about 119 ms

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t s_mode;
static volatile bool s_started; // tick timer is running; CAN RX must not restart it every frame
static ap_reengage_sm_t s_sm;
static can_follow_t s_follow;
static bool s_filling;
static int64_t s_last_tx_us;

static bool ap_is_active(int ap)
{
    // 3/4/5 nominal, restricted, nav. 6 is ACTIVE_FSD on the bus-1 0x39B table.
    return ap == 3 || ap == 4 || ap == 5 || ap == 6;
}

static bool stalk_full(int stalk)
{
    return stalk == 4 || stalk == 8; // UP_2 right, DOWN_2 left. Half is 2 and 6.
}

static bool lamps_off(const ap_reengage_in_t *in)
{
    return in->lamp_l == 0 && in->lamp_r == 0;
}

static bool blinker_off(const ap_reengage_in_t *in)
{
    return in->stalk == 0 && lamps_off(in);
}

static bool gates(const ap_reengage_in_t *in, int turn, ap_reengage_why_t *why)
{
    if (in->acc < 0 || in->gear < 0 || in->speed_kph < 0 || in->hands < 0 || in->lss < 0 ||
        in->brake < 0 || in->stalk < 0 || in->blind_l < 0 || in->blind_r < 0) {
        *why = AP_WHY_STALE;
        return false;
    }
    if (in->acc != 4) { *why = AP_WHY_ACC; return false; }
    if (in->gear != 4) { *why = AP_WHY_GEAR; return false; }
    if (in->speed_kph < AP_REENGAGE_MIN_KPH) { *why = AP_WHY_SPEED; return false; }
    if (in->brake != 0) { *why = AP_WHY_BRAKE; return false; }
    if (in->hands != 0 && in->hands != 1) { *why = AP_WHY_HANDS; return false; }
    if (in->lss == 0) { *why = AP_WHY_LSS; return false; }
    if (turn != 4 && turn != 8) { *why = AP_WHY_STALK; return false; }
    if ((turn == 8 ? in->blind_l : in->blind_r) != 0) { *why = AP_WHY_BLIND; return false; }
    return true;
}

static void cooldown(ap_reengage_sm_t *sm, ap_reengage_why_t why)
{
    sm->st = AP_ST_COOLDOWN;
    sm->why = why;
    sm->glitch_us = 0;
    sm->was_active = false;
}

// Armed and settle wait through UNAVAILABLE (1). Anything else stops.
// *waiting is set when ap is 1, so the caller does not treat it as AVAILABLE.
static bool ap_waiting(ap_reengage_sm_t *sm, int ap, bool *waiting)
{
    *waiting = false;
    if (ap < 0) { cooldown(sm, AP_WHY_STALE); return false; }
    if (ap_is_active(ap)) { cooldown(sm, AP_WHY_ACTIVE); return false; }
    if (ap == 1) { *waiting = true; return true; }
    if (ap != 2) { cooldown(sm, AP_WHY_AP); return false; }
    return true;
}

static void enter_armed(ap_reengage_sm_t *sm, int64_t now, int turn)
{
    sm->st = AP_ST_ARMED;
    sm->why = AP_WHY_NONE;
    sm->turn = turn;
    sm->arm_us = now;
    sm->glitch_us = 0;
    sm->was_active = false;
}

static int pull_gear(int mode, int elapsed_ms, bool *done)
{
    const int d1 = AP_REENGAGE_PULL_DOWN1_MS;
    const int d2 = AP_REENGAGE_PULL_DOWN2_MS;
    int t = elapsed_ms < 0 ? 0 : elapsed_ms;
    *done = false;
    if (t < d1) return 3;
    t -= d1;
    if (t < d2) return 4;
    t -= d2;
    if (mode != 2) { *done = true; return 0; }
    if (t < AP_REENGAGE_PULL_GAP_MS) return 0;
    t -= AP_REENGAGE_PULL_GAP_MS;
    if (t < d1) return 3;
    t -= d1;
    if (t < d2) return 4;
    *done = true;
    return 0;
}

static int step_fire(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    bool done = false;
    int gear;
    if (!in->stalk_tx_ok) { cooldown(sm, AP_WHY_TX); return 0; }
    if (in->ap < 0) { cooldown(sm, AP_WHY_STALE); return 0; }
    if (ap_is_active(in->ap)) { cooldown(sm, AP_WHY_ACTIVE); return 0; }
    if (in->ap != 2) { cooldown(sm, AP_WHY_AP); return 0; }
    if (!gates(in, sm->turn, &why)) { cooldown(sm, why); return 0; }
    if (in->stalk != 0) { cooldown(sm, AP_WHY_STALK); return 0; }
    {
        int64_t age = now - sm->fire_us;
        if (age < 0 || age > 2000000) { cooldown(sm, AP_WHY_DONE); return 0; }
        gear = pull_gear(sm->mode, (int)(age / 1000), &done);
    }
    if (done) { cooldown(sm, AP_WHY_DONE); return 0; }
    return gear;
}

static int step_settle(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    bool waiting = false;
    if (now - sm->arm_us >= (int64_t)AP_REENGAGE_ARM_MS * 1000) { cooldown(sm, AP_WHY_TIMEOUT); return 0; }
    if (!ap_waiting(sm, in->ap, &waiting)) return 0;
    if (!gates(in, sm->turn, &why)) { cooldown(sm, why); return 0; }
    if (waiting) { sm->st = AP_ST_ARMED; return 0; }
    if (in->stalk == sm->turn) { sm->st = AP_ST_ARMED; return 0; }
    if (in->stalk != 0) { cooldown(sm, AP_WHY_STALK); return 0; }
    if (!lamps_off(in)) { sm->st = AP_ST_ARMED; return 0; }
    if (now - sm->settle_us >= (int64_t)AP_REENGAGE_SETTLE_MS * 1000) {
        sm->st = AP_ST_FIRE;
        sm->fire_us = now;
        sm->glitch_us = 0;
        return step_fire(sm, now, in);
    }
    return 0;
}

static int step_armed(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    bool waiting = false;
    if (now - sm->arm_us >= (int64_t)AP_REENGAGE_ARM_MS * 1000) { cooldown(sm, AP_WHY_TIMEOUT); return 0; }
    if (!ap_waiting(sm, in->ap, &waiting)) return 0;
    if (!gates(in, sm->turn, &why)) { cooldown(sm, why); return 0; }
    if (in->stalk != 0 && in->stalk != sm->turn) { cooldown(sm, AP_WHY_STALK); return 0; }
    // Stay armed through UNAVAILABLE. Settle only once the blinker is off and ap is AVAILABLE.
    if (!waiting && blinker_off(in)) {
        sm->st = AP_ST_SETTLE;
        sm->settle_us = now;
    }
    return 0;
}

static int step_watch(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    if (ap_is_active(in->ap)) {
        sm->was_active = true;
        sm->glitch_us = 0;
        return 0;
    }
    if (in->ap == 1 && sm->was_active && stalk_full(in->stalk)) {
        // Lane change: arm now and wait for AVAILABLE. Do not give up at 1 s.
        if (gates(in, in->stalk, &why)) enter_armed(sm, now, in->stalk);
        else sm->was_active = false;
        return 0;
    }
    if (in->ap == 1 && sm->was_active) {
        if (sm->glitch_us == 0) sm->glitch_us = now;
        if (now - sm->glitch_us > (int64_t)AP_REENGAGE_GLITCH_MS * 1000) {
            sm->was_active = false;
            sm->glitch_us = 0;
        }
        return 0;
    }
    if (in->ap == 2 && sm->was_active) {
        bool glitch_ok = sm->glitch_us == 0 ||
                         now - sm->glitch_us <= (int64_t)AP_REENGAGE_GLITCH_MS * 1000;
        sm->glitch_us = 0;
        if (glitch_ok && stalk_full(in->stalk) && gates(in, in->stalk, &why)) {
            enter_armed(sm, now, in->stalk);
        } else {
            sm->was_active = false;
        }
        (void)why;
        return 0;
    }
    if (in->ap < 0 || (in->ap != 1 && in->ap != 2)) {
        sm->was_active = false;
        sm->glitch_us = 0;
    }
    return 0;
}

void ap_reengage_sm_init(ap_reengage_sm_t *sm)
{
    memset(sm, 0, sizeof(*sm));
}

void ap_reengage_sm_reset(ap_reengage_sm_t *sm)
{
    int mode = sm->mode;
    ap_reengage_sm_init(sm);
    sm->mode = mode;
}

int ap_reengage_sm_step(ap_reengage_sm_t *sm, int64_t now_us, const ap_reengage_in_t *in)
{
    if (!sm || !in) return 0;
    if (sm->mode != 1 && sm->mode != 2) {
        ap_reengage_sm_reset(sm);
        return 0;
    }
    switch (sm->st) {
    case AP_ST_ARMED:    return step_armed(sm, now_us, in);
    case AP_ST_SETTLE:   return step_settle(sm, now_us, in);
    case AP_ST_FIRE:     return step_fire(sm, now_us, in);
    case AP_ST_COOLDOWN:
        if (ap_is_active(in->ap)) {
            sm->st = AP_ST_WATCH;
            sm->was_active = true;
            sm->glitch_us = 0;
        }
        return 0;
    case AP_ST_WATCH:
    default:
        return step_watch(sm, now_us, in);
    }
}

static int raw_fresh(uint8_t bus, const char *msg, const char *sig, uint32_t age_ms)
{
    double v;
    if (can_get_fresh(bus, msg, sig, age_ms, &v, false) != ESP_OK) return -1;
    return (int)v;
}

static void read_inputs(ap_reengage_in_t *in)
{
    double kph;
    memset(in, 0, sizeof(*in));
    in->ap = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_autopilotState", DAS_FRESH_MS);
    in->blind_l = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_blindSpotRearLeft", DAS_FRESH_MS);
    in->blind_r = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_blindSpotRearRight", DAS_FRESH_MS);
    in->hands = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_autopilotHandsOnState", DAS_FRESH_MS);
    in->lss = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_lssState", DAS_FRESH_MS);
    in->acc = raw_fresh(BUS_CH, "DAS_control", "DAS_accState", ACC_FRESH_MS);
    in->gear = raw_fresh(BUS_CH, "DI_systemStatus", "DI_gear", DI_FRESH_MS);
    in->brake = raw_fresh(BUS_CH, "DI_systemStatus", "DI_brakePedalState", DI_FRESH_MS);
    in->stalk = raw_fresh(BUS_VEH, "SCCM_leftStalk", "SCCM_turnIndicatorStalkStatus", STALK_FRESH_MS);
    in->lamp_l = raw_fresh(BUS_VEH, "VCLEFT_lightStatus", "VCLEFT_turnSignalStatus", LAMP_FRESH_MS);
    in->lamp_r = raw_fresh(BUS_VEH, "VCRIGHT_lightStatus", "VCRIGHT_turnSignalStatus", LAMP_FRESH_MS);
    if (can_get_fresh(BUS_CH, "DI_speed", "DI_vehicleSpeed", DI_FRESH_MS, &kph, true) != ESP_OK ||
        kph < 0.0 || kph > 250.0) {
        in->speed_kph = -1;
    } else {
        in->speed_kph = kph;
    }
    in->stalk_tx_ok = can_msg_fresh("SCCM_rightStalk", TX_FRESH_MS);
}

// Last check before a frame that can also shift the car into Drive.
static bool safe_to_pull(void)
{
    double gear, brake, kph, ap;
    if (can_get_fresh(BUS_CH, "DI_systemStatus", "DI_gear", DI_FRESH_MS, &gear, false) != ESP_OK ||
        (int)gear != 4) {
        return false;
    }
    if (can_get_fresh(BUS_CH, "DI_systemStatus", "DI_brakePedalState", DI_FRESH_MS, &brake, false) != ESP_OK ||
        (int)brake != 0) {
        return false;
    }
    if (can_get_fresh(BUS_CH, "DI_speed", "DI_vehicleSpeed", DI_FRESH_MS, &kph, true) != ESP_OK ||
        kph < AP_REENGAGE_MIN_KPH || kph > 250.0) {
        return false;
    }
    if (can_get_fresh(BUS_VEH, "DAS_status_39B", "DAS_autopilotState", DAS_FRESH_MS, &ap, false) != ESP_OK ||
        (int)ap != 2) {
        return false;
    }
    return can_msg_fresh("SCCM_rightStalk", TX_FRESH_MS);
}

static void send_gear(int gear)
{
    int64_t now = esp_timer_get_time();
    bool opened, fill;
    if (s_mode == 0 || (gear != 3 && gear != 4)) return;
    if (!safe_to_pull()) return;
    opened = can_follow_due("SCCM_rightStalk", &s_follow);
    fill = !opened && s_filling && can_msg_clear("SCCM_rightStalk") && now - s_last_tx_us >= 10000;
    if (!opened && !fill) return;
    if (opened) {
        dbc_counter_seed_from_bus(BUS_VEH, "SCCM_rightStalk");
        s_filling = true;
    }
    if (can_send(BUS_VEH, "SCCM_rightStalk", "SCCM_gearStalkStatus", gear, false) == ESP_OK) {
        s_last_tx_us = now;
    }
}

static const char *why_name(ap_reengage_why_t why)
{
    switch (why) {
    case AP_WHY_ACC: return "acc";
    case AP_WHY_GEAR: return "gear";
    case AP_WHY_SPEED: return "speed";
    case AP_WHY_BLIND: return "blind spot";
    case AP_WHY_HANDS: return "hands";
    case AP_WHY_LSS: return "lss";
    case AP_WHY_BRAKE: return "brake";
    case AP_WHY_STALE: return "stale";
    case AP_WHY_TIMEOUT: return "timeout";
    case AP_WHY_ACTIVE: return "re-engaged";
    case AP_WHY_AP: return "autopilot";
    case AP_WHY_STALK: return "stalk";
    case AP_WHY_TX: return "stalk tx";
    case AP_WHY_DONE: return "done";
    default: return "none";
    }
}

static const char *mode_name(uint8_t mode)
{
    return mode == 1 ? "single" : mode == 2 ? "double" : "off";
}

static void load_mode(void)
{
    nvs_handle_t nvs;
    uint8_t mode = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &nvs) == ESP_OK) {
        if (nvs_get_u8(nvs, NVS_KEY, &mode) != ESP_OK || mode > 2) mode = 0;
        nvs_close(nvs);
    }
    s_mode = mode;
    s_sm.mode = mode;
}

static void save_mode(uint8_t mode)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, NVS_KEY, mode);
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "failed to persist mode");
}

static void ap_reengage_init(automation_t *self)
{
    (void)self;
    ap_reengage_sm_init(&s_sm);
    load_mode();
    ESP_LOGI(TAG, "ready (%s)", mode_name(s_mode));
}

static void stop_tick(automation_t *self)
{
    automation_tick_stop(self);
    s_started = false;
}

static void start_tick(automation_t *self)
{
    if (!self->tick_timer) return;
    automation_tick_start(self);
    s_started = true;
}

static void ap_reengage_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)frame;
    // NVS may have enabled us before the timer existed. After that, leave it running.
    if (s_mode == 0 || s_started) return;
    start_tick(self);
}

static void ap_reengage_on_tick(automation_t *self)
{
    ap_reengage_in_t in;
    ap_reengage_st_t before, st;
    ap_reengage_why_t why;
    int gear, turn;
    bool firing;
    read_inputs(&in);
    portENTER_CRITICAL(&s_lock);
    if (s_mode == 0) {
        ap_reengage_sm_reset(&s_sm);
        portEXIT_CRITICAL(&s_lock);
        stop_tick(self);
        return;
    }
    before = s_sm.st;
    s_sm.mode = s_mode;
    gear = ap_reengage_sm_step(&s_sm, esp_timer_get_time(), &in);
    st = s_sm.st;
    why = s_sm.why;
    turn = s_sm.turn;
    firing = st == AP_ST_FIRE;
    portEXIT_CRITICAL(&s_lock);
    if (firing && before != AP_ST_FIRE) {
        s_follow = (can_follow_t){ 0 };
        s_filling = false;
        s_last_tx_us = 0;
    }
    if (st != before) {
        if (st == AP_ST_ARMED) ESP_LOGI(TAG, "armed (%s)", turn == 8 ? "left" : "right");
        else if (st == AP_ST_FIRE) ESP_LOGW(TAG, "pulling (%s)", mode_name(s_mode));
        else if (st == AP_ST_COOLDOWN && why == AP_WHY_DONE) ESP_LOGI(TAG, "pull done");
        else if (st == AP_ST_COOLDOWN) ESP_LOGW(TAG, "stopped (%s)", why_name(why));
    }
    if (!firing || (gear != 3 && gear != 4)) return;
    portENTER_CRITICAL(&s_lock);
    firing = s_mode != 0 && s_sm.st == AP_ST_FIRE;
    portEXIT_CRITICAL(&s_lock);
    if (firing) send_gear(gear);
}

static void ap_reengage_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    uint8_t mode;
    bool changed;
    if (opcode != VC_CMD_AP_REENGAGE || value > 2) return;
    mode = (uint8_t)value;
    portENTER_CRITICAL(&s_lock);
    changed = s_mode != mode;
    if (changed) {
        s_mode = mode;
        s_sm.mode = mode;
        ap_reengage_sm_reset(&s_sm);
    }
    portEXIT_CRITICAL(&s_lock);
    if (!changed) return;
    ESP_LOGW(TAG, "mode %s", mode_name(mode));
    save_mode(mode);
    if (mode == 0) stop_tick(self);
    else start_tick(self);
}

automation_t ap_reengage_automation = {
    .name           = "ap_reengage",
    .tick_period_ms = 10,
    .tick_on_demand = true,
    .init           = ap_reengage_init,
    .on_frame       = ap_reengage_on_frame,
    .on_tick        = ap_reengage_on_tick,
    .on_config      = ap_reengage_on_config,
};
