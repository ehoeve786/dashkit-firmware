// All commands, holds, rules and automations. To add one, edit this file only.
//
// A CAN message named here is decoded from the vehicle bus (bus 1); the build
// regenerates the DBC tables. For the chassis bus (bus 0), or a period the DBC
// lacks, add a "dbc:" line below: message, bus, period in ms if needed.
//
// The app side of a feature is a row in dashkit-features.json in the dashpilot
// repo, with the same opcode. Use an opcode from 0x60 up that nothing below takes.

// dbc: DI_systemStatus 0
// dbc: DI_speed 0
// dbc: DAS_status2 0
// dbc: SCCM_leftStalk 1 50
// dbc: UI_tripPlanning 1 1000
// dbc: UI_status2 1          read by automation/multi_finger.c

#include "feature_rows.h"
#include "vehicle_control.h"
#include "dbc.h"
#include "automation.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include <string.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

// ---- Opcodes ----
// What the app sends; the same numbers as in dashkit-features.json. Taken by
// other things, don't use: 0x40, 0x42, 0x44, 0x45 (vehicle_control.h), 0x4B
// (retired) and 0x4F (the BLE read-only role).
enum {
    VC_CMD_CLOSURE                     = 0x02,  // 1 = trunk, 2 = frunk
    VC_CMD_MIRROR_FOLD                 = 0x04,  // 1 = fold, 2 = unfold
    VC_CMD_CHARGE_PORT_OPEN            = 0x0D,
    VC_CMD_CHARGE_PORT_CLOSE           = 0x0E,
    VC_CMD_GLOVEBOX                    = 0x0F,
    VC_CMD_BATTERY_PREHEAT             = 0x35,  // 1 = start, 0 = stop
    VC_CMD_WIPER_OFF_ENABLE            = 0x41,
    VC_CMD_REAR_FAN_TOGGLE             = 0x43,
    VC_CMD_CLIMATE_KEEP_ENABLE         = 0x46,
    VC_CMD_CLIMATE_KEEP_DURATION       = 0x47,  // minutes, 1..60
    VC_CMD_MIRROR_DIP_TOGGLE           = 0x48,
    VC_CMD_SPORT_KICKDOWN_ENABLE       = 0x49,
    VC_CMD_SPORT_KICKDOWN_THRESHOLD    = 0x4A,  // pedal percent, 10..95
    VC_CMD_AC_SWING_SIDE               = 0x4C,  // 0 = driver, 1 = passenger, 2 = both
    VC_CMD_AC_SWING_INTENSITY          = 0x4D,  // 0 = low, 1 = medium, 2 = full
    VC_CMD_AC_SWING_TOGGLE             = 0x4E,
    VC_CMD_DOOR_UNLATCH                = 0x50,  // 0 = front left, 1 = front right, 2 = rear left, 3 = rear right
    VC_CMD_TOUCH_AUTO_HIGH_BEAM_ENABLE = 0x51,
    VC_CMD_SIGNAL_OFF_ENABLE           = 0x53,
};

// ---- Commands ----
const feature_command_t g_feature_commands[] = {
    // opcode                   name                 msg                   sig                              hold_ms
    { VC_CMD_CLOSURE,           "trunk/frunk",       "UI_vehicleControl",  "UI_remoteClosureRequest",       0    },
    { VC_CMD_MIRROR_FOLD,       "mirror fold",       "UI_vehicleControl",  "UI_mirrorFoldRequest",          0    },
    { VC_CMD_GLOVEBOX,          "glovebox",          "UI_vehicleControl2", "UI_gloveboxRequest",            400  },
    { VC_CMD_CHARGE_PORT_OPEN,  "charge port open",  "UI_chargeRequest",   "UI_openChargePortDoorRequest",  1000 },
    { VC_CMD_CHARGE_PORT_CLOSE, "charge port close", "UI_chargeRequest",   "UI_closeChargePortDoorRequest", 1000 },
};
const size_t g_feature_command_count = COUNT(g_feature_commands);

// ---- Holds ----

// Rear fan: on to HIGH from AUTO or OFF (or unknown), else OFF.
#define REAR_FAN_AUTO  0
#define REAR_FAN_OFF   1
#define REAR_FAN_HIGH  4
static int rear_fan_pick(int car)
{
    return (car < 0 || car == REAR_FAN_AUTO || car == REAR_FAN_OFF) ? REAR_FAN_HIGH : REAR_FAN_OFF;
}

// Mirror dip: the opposite of the car's, only in reverse.
#define GEAR_REVERSE  2
static bool in_reverse(void)
{
    double g;
    return can_msg_fresh("DI_systemStatus", 500)
        && can_get(0, "DI_systemStatus", "DI_gear", &g, false) == ESP_OK
        && (int)g == GEAR_REVERSE;
}
static int mirror_dip_pick(int car)
{
    return car < 0 ? -1 : !car;
}

const feature_hold_t g_feature_holds[] = {
    // opcode                    name          msg                  sig                          pick             keep
    { VC_CMD_REAR_FAN_TOGGLE,   "rear fan",   "UI_hvacRequest",    "UI_hvacReqSecondRowState",  rear_fan_pick,   NULL       },
    { VC_CMD_MIRROR_DIP_TOGGLE, "mirror dip", "UI_vehicleControl", "UI_mirrorDipOnReverse",     mirror_dip_pick, in_reverse },
};
const size_t g_feature_hold_count = COUNT(g_feature_holds);

// ---- Multi-finger taps ----
static bool battery_preheat_enabled(void);

// What the app can bind to a 3-, 4- or 5-finger tap on the car's screen, by
// action code ("gesture" in dashkit-features.json). Never reuse a code.
const feature_tap_t g_feature_taps[] = {
    // action  name                  opcode                    value  alt_opcode                 alt_value  is_on
    { 1,  "glovebox",            VC_CMD_GLOVEBOX,          1 },
    { 2,  "battery preheat",     VC_CMD_BATTERY_PREHEAT,   1, VC_CMD_BATTERY_PREHEAT,   0, battery_preheat_enabled },
    { 3,  "mirror fold",         VC_CMD_MIRROR_FOLD,       1, VC_CMD_MIRROR_FOLD,       2 },   // fold, then unfold
    { 4,  "frunk",               VC_CMD_CLOSURE,           2 },
    { 5,  "trunk",               VC_CMD_CLOSURE,           1 },
    { 6,  "charge port",         VC_CMD_CHARGE_PORT_OPEN,  1, VC_CMD_CHARGE_PORT_CLOSE, 1 },
    { 7,  "rear fan",            VC_CMD_REAR_FAN_TOGGLE,   0 },
    { 8,  "mirror dip",          VC_CMD_MIRROR_DIP_TOGGLE, 0 },
    { 9,  "AC swing",            VC_CMD_AC_SWING_TOGGLE,   0 },
    { 10, "unlatch front left",  VC_CMD_DOOR_UNLATCH,      0 },
    { 11, "unlatch front right", VC_CMD_DOOR_UNLATCH,      1 },
    { 12, "unlatch rear left",   VC_CMD_DOOR_UNLATCH,      2 },
    { 13, "unlatch rear right",  VC_CMD_DOOR_UNLATCH,      3 },
};
const size_t g_feature_tap_count = COUNT(g_feature_taps);

// ---- Rules: when the car does X, send Y ----
// Row: { app setting opcode, name, { conditions }, msg, sig, value, repeat }
// e.g. in Park (DI_gear 1), set MSG.SIG to 1 once:
//   { 0x60, "example", { { "DI_systemStatus", "DI_gear", '=', 1 } }, "MSG", "SIG", 1, 1 },
const feature_rule_t g_feature_rules[] = {
};
const size_t g_feature_rule_count = COUNT(g_feature_rules);

// ---- Automations ----
// Anything a rule can't express: write an automation_t here and list it at the
// end of the file. feature_setting_get/set keep its settings across reboots.

// ======== wiper off ========

static const char *WIPER_OFF_TAG = "wiper_off";

#define BUS  1

#define DAS_BODY_CONTROLS_ID 0x3E9
#define STALK_MSG   "SCCM_leftStalk"        // the car sends it every 50 ms
#define SWITCH_MSG  "VCLEFT_switchStatus"   // the car sends it every 50 ms
#define CAR_FRESH_MS  100   // no car frame this recent: send nothing

// Persist the enabled flag so it survives a reboot/power-cycle even before the
// Android app reconnects and re-syncs it.
#define WIPER_OFF_NVS_NAMESPACE   "wiper_off"
#define NVS_KEY_ENABLED "en"

static volatile bool s_armed = false;
// Off by default (matches the Android app default); enabled over BLE.
static volatile bool s_wiper_off_enabled = false;

static void save_enabled(bool enabled)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(WIPER_OFF_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(WIPER_OFF_TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_u8(nvs, NVS_KEY_ENABLED, enabled ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(WIPER_OFF_TAG, "failed to persist enabled flag: %s", esp_err_to_name(err));
    }
    nvs_close(nvs);
}

static void load_enabled(void)
{
    nvs_handle_t nvs;
    if (nvs_open(WIPER_OFF_NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return;  // keep default (disabled)
    }
    uint8_t enabled = 0;
    if (nvs_get_u8(nvs, NVS_KEY_ENABLED, &enabled) == ESP_OK) {
        s_wiper_off_enabled = (enabled != 0);
    }
    nvs_close(nvs);
}

// ---- Wiper-off sequence (transient self-deleting task: blocking multi-step) ----
// The car sends both messages too: each of ours goes right after one of its frames.
static volatile bool s_seq_running;

static void wiper_off_seq_task(void *arg)
{
    (void)arg;
    ESP_LOGI(WIPER_OFF_TAG, "sequence starting");

    // Phase 1: hold the wiper button (wash/wipe = 1ST_DETENT) for 300 ms: after
    // each of the car's frames, ours every 10 ms until its next frame is due.
    can_follow_t follow = { 0 };
    int64_t end = esp_timer_get_time() + 300000;
    while (esp_timer_get_time() < end) {
        if (!can_msg_fresh(STALK_MSG, CAR_FRESH_MS) || !can_follow_due(STALK_MSG, &follow)) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        // Continue the car's rolling counter (next send emits last_seen + 1).
        dbc_counter_seed_from_bus(BUS, STALK_MSG);
        do {
            can_send(BUS, STALK_MSG, "SCCM_washWipeButtonStatus", 1, false);
            vTaskDelay(pdMS_TO_TICKS(10));
        } while (can_msg_clear(STALK_MSG) && esp_timer_get_time() < end);
    }

    // Gap: let the car register the button hold.
    vTaskDelay(pdMS_TO_TICKS(100));

    // Phase 2: scroll-down tick (swcLeftScrollTicks = -1, auto-muxed), twice,
    // each right after one of the car's frames. Gives up after 300 ms.
    follow = (can_follow_t){ 0 };
    int ticks = 0;
    end = esp_timer_get_time() + 300000;
    while (ticks < 2 && esp_timer_get_time() < end) {
        if (can_msg_fresh(SWITCH_MSG, CAR_FRESH_MS) && can_follow_due(SWITCH_MSG, &follow)) {
            can_send(BUS, SWITCH_MSG, "VCLEFT_swcLeftScrollTicks", -1, false);
            ticks++;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    ESP_LOGI(WIPER_OFF_TAG, "sequence done");
    s_seq_running = false;

    vTaskDelete(NULL);
}

// ---- Automation hooks ----
static void wiper_off_init(automation_t *self)
{
    (void)self;
    load_enabled();
    s_armed = false;
    ESP_LOGI(WIPER_OFF_TAG, "auto wiper-off ready (%s)", s_wiper_off_enabled ? "enabled" : "disabled");
}

static void wiper_off_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;

    // Called for every received frame; only a fresh DAS_bodyControls can
    // change the wiper speed (can_get reads the cached copy by name).
    if (frame->frame.id != DAS_BODY_CONTROLS_ID) {
        return;
    }

    // DAS_wiperSpeed: 0 = AUTO, 1..14 = manual speeds, 15 = OFF.
    double speed;
    if (can_get(frame->bus_id, "DAS_bodyControls", "DAS_wiperSpeed", &speed, false) != ESP_OK) {
        return;
    }
    int s = (int)speed;

    if (s == 15) {
        s_armed = true;
        return;
    }

    if (s > 0) {
        s_armed = false;
        return;
    }

    if (s_armed) {
        s_armed = false;
        double lss;
        bool adas_on = can_get(0, "DAS_status2", "DAS_lssState", &lss, false) == ESP_OK
                       && lss >= 2.0;
        if (s_wiper_off_enabled && adas_on && !s_seq_running) {
            ESP_LOGW(WIPER_OFF_TAG, "DAS_wiperSpeed OFF->AUTO with ADAS on, triggering");
            s_seq_running = true;
            if (xTaskCreatePinnedToCore(wiper_off_seq_task, "wiper_off", 4096, NULL, 5, NULL, 0) != pdPASS) {
                s_seq_running = false;
            }
        } else {
            ESP_LOGI(WIPER_OFF_TAG, "DAS_wiperSpeed OFF->AUTO, skipping (enabled=%d adas=%d)",
                     s_wiper_off_enabled, adas_on);
        }
    }
}

static void wiper_off_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode != VC_CMD_WIPER_OFF_ENABLE) {
        return;
    }
    bool enabled = (value != 0);
    if (enabled != s_wiper_off_enabled) {
        ESP_LOGW(WIPER_OFF_TAG, "automation %s", enabled ? "enabled" : "disabled");
        s_wiper_off_enabled = enabled;
        save_enabled(enabled);
    }
}

automation_t wiper_off_automation = {
    .name           = "wiper_off",
    .tick_period_ms = 0,
    .init           = wiper_off_init,
    .on_frame       = wiper_off_on_frame,
    .on_config      = wiper_off_on_config,
    AUTOMATION_OPCODES(VC_CMD_WIPER_OFF_ENABLE),
};

// ======== auto high beam ========

static const char *AUTO_HIGH_BEAM_TAG = "touch_enable_auto_high_beam";

#define AUTO_HIGH_BEAM_NVS_NAMESPACE       "auto_high_beam"
#define NVS_KEY_ENABLED     "en"
#define HOLD_US             1500000
#define MAX_GAP_US          500000  // Allow for interleaved switch-status mux pages.
#define CONTROL_MAX_AGE_MS  1000
#define LIGHTING_MSG        "VCFRONT_lightingJuniper"
#define HIGH_BEAM_DAS_AUTO  3
#define BODY_CONTROL_MSG    "DAS_bodyControls"
#define UI_CONTROL_MSG      "UI_vehicleControl"

typedef enum {
    WAIT_FOR_INACTIVE,
    INACTIVE,
    HOLDING,
} hold_state_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_auto_high_beam_enabled;
static volatile bool s_pending;  // a hold was detected, its frame not sent yet
static hold_state_t s_state;
static int64_t s_last_sample_us;
static int64_t s_hold_start_us;
static const dbc_message_t *s_switch_msg;
static dbc_sig_t s_button_sig;
static dbc_sig_t s_mux_sig;
static const dbc_message_t *s_lighting_msg;
static dbc_sig_t s_high_beam_state_sig;
static const dbc_message_t *s_body_control_msg;
static dbc_sig_t s_override_sig;
static const dbc_message_t *s_ui_control_msg;
static dbc_sig_t s_ui_enable_sig;

static void auto_high_beam_init(automation_t *self)
{
    (void)self;
    dbc_msg_t msg = dbc_msg("VCLEFT_switchStatus");
    s_button_sig = dbc_sig(msg, "VCLEFT_swcHighBeamButtonState");
    dbc_msg_t control = dbc_msg(BODY_CONTROL_MSG);
    s_override_sig = dbc_sig(control, "DAS_ahlbOverride");
    if (s_button_sig >= 0 && s_override_sig >= 0) {
        s_mux_sig = g_dbc_signals[s_button_sig].mux_sel_sig;
        if (s_mux_sig >= 0) {
            s_switch_msg = &g_dbc_messages[msg];
            s_body_control_msg = &g_dbc_messages[control];
        }
    }

    dbc_msg_t lighting = dbc_msg(LIGHTING_MSG);
    s_high_beam_state_sig = dbc_sig(lighting, "VCFRONT_highBeamControlState");
    if (s_high_beam_state_sig >= 0) {
        s_lighting_msg = &g_dbc_messages[lighting];
    }

    dbc_msg_t ui_control = dbc_msg(UI_CONTROL_MSG);
    s_ui_enable_sig = dbc_sig(ui_control, "UI_autoHighBeamEnabled");
    if (s_ui_enable_sig >= 0) {
        s_ui_control_msg = &g_dbc_messages[ui_control];
    }

    nvs_handle_t nvs;
    if (nvs_open(AUTO_HIGH_BEAM_NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        uint8_t enabled = 0;
        if (nvs_get_u8(nvs, NVS_KEY_ENABLED, &enabled) == ESP_OK) {
            s_auto_high_beam_enabled = enabled != 0;
        }
        nvs_close(nvs);
    }
    ESP_LOGI(AUTO_HIGH_BEAM_TAG, "auto high beam ready (%s)", s_auto_high_beam_enabled ? "enabled" : "disabled");
}

static void auto_high_beam_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;
    if (!s_switch_msg || frame->bus_id != s_switch_msg->default_bus ||
        frame->frame.id != s_switch_msg->id || frame->frame.extended ||
        frame->frame.dlc != s_switch_msg->dlc) {
        return;
    }
    const uint8_t *data = frame->frame.data;
    if (dbc_unpack(data, s_mux_sig) != g_dbc_signals[s_button_sig].mux_val) {
        return;
    }

    const int64_t button = dbc_unpack(data, s_button_sig);
    const int64_t now = esp_timer_get_time();
    bool send = false;
    portENTER_CRITICAL(&s_lock);
    if (s_auto_high_beam_enabled) {
        if (now - s_last_sample_us > MAX_GAP_US) {
            s_state = WAIT_FOR_INACTIVE;
        }
        s_last_sample_us = now;

        if (button == 0) {  // INACTIVE
            s_state = INACTIVE;
        } else if (button != 1) {  // HARD_PRESS or FAULT
            s_state = WAIT_FOR_INACTIVE;
        } else if (s_state == INACTIVE) {
            s_hold_start_us = now;
            s_state = HOLDING;
        } else if (s_state == HOLDING && now - s_hold_start_us >= HOLD_US) {
            s_state = WAIT_FOR_INACTIVE;
            send = true;
        }
    }
    portEXIT_CRITICAL(&s_lock);

    if (send) {
        s_pending = true;   // sent from the tick, once the car's frames aren't due
    }
}

// Sends the hold's frame once neither message's next car frame is due.
static void auto_high_beam_on_tick(automation_t *self)
{
    (void)self;
    if (!s_pending || !can_msg_clear(BODY_CONTROL_MSG) || !can_msg_clear(UI_CONTROL_MSG)) {
        return;
    }
    s_pending = false;
    if (!s_lighting_msg || !can_msg_fresh(LIGHTING_MSG, CONTROL_MAX_AGE_MS) ||
        !can_msg_fresh(BODY_CONTROL_MSG, CONTROL_MAX_AGE_MS)) {
        ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, skipping: lighting or body controls unavailable");
        return;
    }
    can_frame_t control;
    if (can_frame_live(s_lighting_msg->default_bus, LIGHTING_MSG, &control) != ESP_OK ||
        control.dlc != s_lighting_msg->dlc || control.extended) {
        ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, skipping: invalid lighting frame");
        return;
    }
    if (dbc_unpack(control.data, s_high_beam_state_sig) == HIGH_BEAM_DAS_AUTO) {
        ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, skipping: already in DAS Auto");
        return;
    }

    uint8_t bus = s_body_control_msg->default_bus;
    if (can_frame_live(bus, BODY_CONTROL_MSG, &control) != ESP_OK ||
        control.dlc != s_body_control_msg->dlc || control.extended) {
        ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, skipping: invalid body controls frame");
        return;
    }

    esp_err_t err;
    const char *signal;
    if (dbc_unpack(control.data, s_override_sig) == 1) {
        signal = "DAS_ahlbOverride";
        err = dbc_counter_seed_from_bus(bus, BODY_CONTROL_MSG);
        if (err == ESP_OK) {
            dbc_pack(control.data, s_override_sig, 0);
            err = can_frame_send(bus, BODY_CONTROL_MSG, &control);
        }
    } else {
        if (!s_ui_control_msg || !can_msg_fresh(UI_CONTROL_MSG, CONTROL_MAX_AGE_MS)) {
            ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, skipping: UI vehicle control unavailable");
            return;
        }
        bus = s_ui_control_msg->default_bus;
        if (can_frame_live(bus, UI_CONTROL_MSG, &control) != ESP_OK ||
            control.dlc != s_ui_control_msg->dlc || control.extended) {
            ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, skipping: invalid UI vehicle control frame");
            return;
        }
        signal = "UI_autoHighBeamEnabled";
        dbc_pack(control.data, s_ui_enable_sig, 0);
        err = can_frame_send(bus, UI_CONTROL_MSG, &control);
    }
    if (err != ESP_OK) {
        ESP_LOGW(AUTO_HIGH_BEAM_TAG, "hold detected, failed to clear %s: %s", signal, esp_err_to_name(err));
    } else {
        ESP_LOGI(AUTO_HIGH_BEAM_TAG, "hold detected, sent %s=0", signal);
    }
}

static void auto_high_beam_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode != VC_CMD_TOUCH_AUTO_HIGH_BEAM_ENABLE || value > 1) {
        return;
    }

    bool enabled = value != 0;
    portENTER_CRITICAL(&s_lock);
    bool changed = s_auto_high_beam_enabled != enabled;
    if (changed) {
        s_auto_high_beam_enabled = enabled;
        s_state = WAIT_FOR_INACTIVE;
    }
    portEXIT_CRITICAL(&s_lock);
    if (!changed) {
        return;
    }

    ESP_LOGW(AUTO_HIGH_BEAM_TAG, "automation %s", enabled ? "enabled" : "disabled");
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(AUTO_HIGH_BEAM_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, NVS_KEY_ENABLED, enabled);
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(AUTO_HIGH_BEAM_TAG, "failed to persist enabled flag: %s", esp_err_to_name(err));
    }
}

automation_t auto_high_beam_automation = {
    .name      = "auto_high_beam",
    .init      = auto_high_beam_init,
    .tick_period_ms = 2,
    .on_frame  = auto_high_beam_on_frame,
    .on_tick   = auto_high_beam_on_tick,
    .on_config = auto_high_beam_on_config,
    AUTOMATION_OPCODES(VC_CMD_TOUCH_AUTO_HIGH_BEAM_ENABLE),
};

// ======== battery preheat ========

// Battery-preheat automation. Fakes a UI_tripPlanning (0x347) frame so the car
// thinks it is navigating to a Supercharger and preconditions/heats the battery.
//
// CAN ID history: UI_tripPlanning lived at 0x082 until the 2026 Tesla firmware
// update moved it to 0x347 (839). The byte layout is unchanged. The car sends
// an idle frame `00 7F FF 80 FF 03 00 80` at 1 Hz; while preheating, a frame
// `AE 50 C8 28 FF 03 00 80` appears right after it, and the BMS/VCFRONT waste-heat
// request (0x241/0x268) starts ~1 s later (comma rlog, 2026-09-06).
//
// Runs on the shared automation timer (2 ms tick). After each of the car's
// UI_tripPlanning frames it rewrites the frame with the preheat fields set.

static const char *BATTERY_PREHEAT_TAG = "bat_preheat";

#define BUS  1

// Log every other frame sent (one a second) so the bus log isn't flooded.
#define PREHEAT_LOG_EVERY  2

// Captured 0x347 payload from a real car (post-2026 firmware) while its battery
// was preheating. The pre-update 0x082 capture was AE 50 C5 80 FF 03 00 80; only
// UI_someValueB (0xC5 -> 0xC8) and byte 3 (0x80 -> 0x28) differ.
static const uint8_t PREHEAT_DEFAULT[8] = {
    0xAE, 0x50, 0xC8, 0x28, 0xFF, 0x03, 0x00, 0x80,
};

// Values forced into the live frame every tick (see PREHEAT_DEFAULT).
#define PREHEAT_SC_TYPE       3      // UI_navSuperchargerType
#define PREHEAT_PRECOND_STATE 1      // UI_batteryPreconditioningState
#define PREHEAT_SOME_VALUE_A  0x50   // byte 1
#define PREHEAT_SOME_VALUE_B  0xC8   // byte 2
#define PREHEAT_SOME_VALUE_C  0x28   // byte 3

static volatile bool s_battery_preheat_enabled = false;

static bool battery_preheat_enabled(void)
{
    return s_battery_preheat_enabled;
}

// ---- Automation hooks ----
static void battery_preheat_init(automation_t *self)
{
    (void)self;
    s_battery_preheat_enabled = false;
    // The DBC value cache keeps the live UI_tripPlanning frame automatically
    // (used as the read-modify-write base in on_tick); no watch needed.
    ESP_LOGI(BATTERY_PREHEAT_TAG, "battery preheat injector ready (disabled)");
}

static void battery_preheat_on_tick(automation_t *self)
{
    (void)self;
    // Send right after each of the car's frames (every 1 s).
    static can_follow_t follow;
    if (!s_battery_preheat_enabled) {
        follow = (can_follow_t){ 0 };
        return;
    }
    if (!can_follow_due("UI_tripPlanning", &follow)) {
        return;
    }

    can_frame_t f;
    bool live = (can_frame_live(BUS, "UI_tripPlanning", &f) == ESP_OK);
    if (!live) {
        if (can_frame_init("UI_tripPlanning", &f) != ESP_OK) {
            return;
        }
        memcpy(f.data, PREHEAT_DEFAULT, sizeof(PREHEAT_DEFAULT));
    }

    // Force the preheat fields so the frame matches the real car's active
    // 0x347 frame byte-for-byte in bytes 0..3 (AE 50 C8 28); bytes 4..7 are
    // kept from the live frame (FF 03 00 80 in both idle and active captures).
    // Original 0x082 reference: https://www.teslaownersonline.com/threads/diagnostic-port-and-data-access.7502/page-37
    dbc_msg_t m = dbc_msg("UI_tripPlanning");
    dbc_pack(f.data, dbc_sig(m, "UI_tripPlanningActive"),          0);
    dbc_pack(f.data, dbc_sig(m, "UI_navToSupercharger"),           1);
    dbc_pack(f.data, dbc_sig(m, "UI_navSuperchargerType"),         PREHEAT_SC_TYPE);
    dbc_pack(f.data, dbc_sig(m, "UI_batteryPreconditioningState"), PREHEAT_PRECOND_STATE);
    dbc_pack(f.data, dbc_sig(m, "UI_requestBatteryHeating"),       1);
    dbc_pack(f.data, dbc_sig(m, "UI_someValueA"),                  PREHEAT_SOME_VALUE_A);
    dbc_pack(f.data, dbc_sig(m, "UI_someValueB"),                  PREHEAT_SOME_VALUE_B);
    dbc_pack(f.data, dbc_sig(m, "UI_someValueC"),                  PREHEAT_SOME_VALUE_C);

    esp_err_t err = can_frame_send(BUS, "UI_tripPlanning", &f);

    static uint32_t count = 0;
    if ((count++ % PREHEAT_LOG_EVERY) == 0) {
        ESP_LOGI(BATTERY_PREHEAT_TAG, "TX 0x347 %02X %02X %02X %02X %02X %02X %02X %02X (%s, %s)",
                 f.data[0], f.data[1], f.data[2],
                 f.data[3], f.data[4], f.data[5],
                 f.data[6], f.data[7],
                 live ? "live" : "synth",
                 err == ESP_OK ? "ok" : "SEND-FAIL");
    }
}

static void battery_preheat_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode != VC_CMD_BATTERY_PREHEAT) {
        return;
    }
    bool enable = (value != 0);
    if (enable != s_battery_preheat_enabled) {
        ESP_LOGW(BATTERY_PREHEAT_TAG, "UI_tripPlanning preheat injection %s",
                 enable ? "ENABLED" : "disabled");
    }
    s_battery_preheat_enabled = enable;
}

automation_t battery_preheat_automation = {
    .name           = "battery_preheat",
    .tick_period_ms = 2,
    .init           = battery_preheat_init,
    .on_tick        = battery_preheat_on_tick,
    .on_config      = battery_preheat_on_config,
    AUTOMATION_OPCODES(VC_CMD_BATTERY_PREHEAT),
};

// ======== climate keep ========

// Keeps climate on for KEEP_DURATION after the driver leaves, so the cabin is
// still conditioned on return. Trigger: UI_userPresent 1->0. Control: replay the
// last climate-on UI_hvacRequest at 100Hz (dedicated task, mirroring the proven
// rear-fan injector) with power ON + KeepClimateOn.

static const char *CLIMATE_KEEP_TAG = "climate_keep";

#define BUS  1

#define PRESENCE_MSG   "UI_vehicleControl2"
#define PRESENCE_SIG   "UI_userPresent"
#define PRESENCE_ID    0x3B3

#define HVAC_MSG       "UI_hvacRequest"
#define HVAC_ID        0x2F3

#define KEEP_DEFAULT_MIN   5
#define KEEP_MIN_MINUTES   1
#define KEEP_MAX_MINUTES   60

#define HVAC_POWER_ON      1  // UI_hvacReqUserPowerState: 1 = ON, 0 = OFF
#define HVAC_POWER_OFF     0
#define HVAC_KEEP_OFF      0
// UI_hvacReqKeepClimateOn: no VAL_ table; guessed 1=Keep/2=Dog/3=Camp, unverified.
#define HVAC_KEEP_MODE     1

#define INJECT_MS      2    // ours goes out within 2 ms of the car's frame
#define TX_LOG_EVERY   4    // log every 4th frame sent (about every 2 s)
#define SHUTOFF_REPS   3    // climate-off frames sent at the deadline, one after each car frame

// Reject a snapshot older than this: only keep climate that was running as you left.
#define SNAPSHOT_FRESH_US  (30LL * 1000 * 1000)  // 30 s

#define CLIMATE_KEEP_NVS_NAMESPACE   "climate_keep"
#define NVS_KEY_ENABLED "en"
#define NVS_KEY_MINUTES "min"

static volatile bool s_climate_keep_enabled = false;

static volatile uint16_t s_keep_minutes = KEEP_DEFAULT_MIN;

static volatile int s_present = -1;  // -1 = unknown

static can_frame_t       s_snapshot;
static volatile bool     s_snapshot_valid = false;
static volatile int64_t  s_snapshot_us = 0;

static volatile bool     s_climate_keep_active = false;
static volatile int64_t  s_deadline_us = 0;

static void climate_keep_inject_task(void *arg);

static void climate_keep_save_config(void)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(CLIMATE_KEEP_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(CLIMATE_KEEP_TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_u8(nvs, NVS_KEY_ENABLED, s_climate_keep_enabled ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_set_u16(nvs, NVS_KEY_MINUTES, s_keep_minutes);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(CLIMATE_KEEP_TAG, "failed to persist config: %s", esp_err_to_name(err));
    }
    nvs_close(nvs);
}

static void climate_keep_load_config(void)
{
    nvs_handle_t nvs;
    if (nvs_open(CLIMATE_KEEP_NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return;
    }
    uint8_t enabled = 0;
    if (nvs_get_u8(nvs, NVS_KEY_ENABLED, &enabled) == ESP_OK) {
        s_climate_keep_enabled = (enabled != 0);
    }
    uint16_t minutes = 0;
    if (nvs_get_u16(nvs, NVS_KEY_MINUTES, &minutes) == ESP_OK
        && minutes >= KEEP_MIN_MINUTES && minutes <= KEEP_MAX_MINUTES) {
        s_keep_minutes = minutes;
    }
    nvs_close(nvs);
}

static void climate_keep_stop_injection(const char *why)
{
    if (!s_climate_keep_active) {
        return;
    }
    s_climate_keep_active = false;
    ESP_LOGW(CLIMATE_KEEP_TAG, "STOP injection (%s)", why);
}

static void climate_keep_start_injection(void)
{
    if (!s_snapshot_valid) {
        ESP_LOGE(CLIMATE_KEEP_TAG, "no climate-on snapshot -- cannot keep, aborting");
        return;
    }

    int64_t now = esp_timer_get_time();
    int64_t age_us = now - s_snapshot_us;
    if (age_us > SNAPSHOT_FRESH_US) {
        ESP_LOGW(CLIMATE_KEEP_TAG, "last climate-on was %llds ago (>%llds) -- treating as OFF",
                 age_us / 1000000, SNAPSHOT_FRESH_US / 1000000);
        return;
    }
    ESP_LOGI(CLIMATE_KEEP_TAG, "snapshot fresh (%llds old)", age_us / 1000000);

    s_deadline_us = now + (int64_t)s_keep_minutes * 60 * 1000 * 1000;
    s_climate_keep_active = true;
    ESP_LOGW(CLIMATE_KEEP_TAG, "START keeping climate ON for %umin (L=0x%02X R=0x%02X power=0x%02X)",
             s_keep_minutes,
             s_snapshot.data[0], s_snapshot.data[1], s_snapshot.data[3]);
}

static void climate_keep_init(automation_t *self)
{
    (void)self;
    climate_keep_load_config();
    s_present = -1;
    s_snapshot_valid = false;
    s_climate_keep_active = false;
    xTaskCreatePinnedToCore(climate_keep_inject_task, "climate_keep_inj", 4096,
                            NULL, 5, NULL, 0);
    ESP_LOGI(CLIMATE_KEEP_TAG, "climate-keep ready (%s), window=%umin, keep-mode=%d",
             s_climate_keep_enabled ? "ENABLED" : "disabled",
             s_keep_minutes, HVAC_KEEP_MODE);
}

static void climate_keep_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;

    // Snapshot the live frame while climate is ON. Post-exit OFF frames have
    // power != ON so they never clobber it -- we keep the last running state.
    if (frame->frame.id == HVAC_ID) {
        double power;
        if (can_get(BUS, HVAC_MSG, "UI_hvacReqUserPowerState", &power, false) == ESP_OK
            && (int)power == HVAC_POWER_ON) {
            can_frame_t f;
            if (can_frame_live(BUS, HVAC_MSG, &f) == ESP_OK) {
                s_snapshot = f;
                s_snapshot_us = esp_timer_get_time();
                if (!s_snapshot_valid) {
                    ESP_LOGI(CLIMATE_KEEP_TAG, "captured climate-on snapshot (L=0x%02X R=0x%02X)",
                             f.data[0], f.data[1]);
                }
                s_snapshot_valid = true;
            }
        }
    }

    if (frame->frame.id != PRESENCE_ID) {
        return;
    }
    double p;
    if (can_get(BUS, PRESENCE_MSG, PRESENCE_SIG, &p, false) != ESP_OK) {
        return;
    }
    int present = (int)p ? 1 : 0;
    if (present == s_present) {
        return;
    }

    int prev = s_present;
    s_present = present;
    ESP_LOGI(CLIMATE_KEEP_TAG, "UI_userPresent %s -> %d",
             prev < 0 ? "(init)" : (prev ? "1" : "0"), present);

    if (prev == 1 && present == 0) {
        if (!s_climate_keep_enabled) {
            ESP_LOGI(CLIMATE_KEEP_TAG, "user left, but disabled -- ignoring");
            return;
        }
        if (!s_climate_keep_active) {
            climate_keep_start_injection();
        }
    } else if (present == 1 && s_climate_keep_active) {
        climate_keep_stop_injection("user returned");
    }
}

static void climate_keep_inject_task(void *arg)
{
    (void)arg;
    dbc_msg_t m = dbc_msg(HVAC_MSG);
    dbc_sig_t sig_power = dbc_sig(m, "UI_hvacReqUserPowerState");
    dbc_sig_t sig_keep  = dbc_sig(m, "UI_hvacReqKeepClimateOn");
    uint32_t count = 0;
    can_follow_t follow = { 0 };

    while (true) {
        if (!s_climate_keep_active) {
            follow = (can_follow_t){ 0 };
        } else {
            int64_t now = esp_timer_get_time();
            if (now >= s_deadline_us) {
                // Deadline: actively command climate OFF instead of going silent,
                // so a latched KeepClimateOn mode doesn't linger past the window.
                for (int i = 0; i < SHUTOFF_REPS; ) {
                    if (can_follow_due(HVAC_MSG, &follow)) {
                        can_frame_t f = s_snapshot;
                        dbc_pack(f.data, sig_power, HVAC_POWER_OFF);
                        dbc_pack(f.data, sig_keep,  HVAC_KEEP_OFF);
                        can_frame_send(BUS, HVAC_MSG, &f);
                        i++;
                    }
                    vTaskDelay(pdMS_TO_TICKS(INJECT_MS));
                }
                ESP_LOGW(CLIMATE_KEEP_TAG, "shutoff sent (%d frames)", SHUTOFF_REPS);
                climate_keep_stop_injection("keep window elapsed");
            } else if (!s_snapshot_valid) {
                climate_keep_stop_injection("snapshot lost");
            } else if (can_follow_due(HVAC_MSG, &follow)) {
                can_frame_t f = s_snapshot;
                dbc_pack(f.data, sig_power, HVAC_POWER_ON);
                dbc_pack(f.data, sig_keep,  HVAC_KEEP_MODE);
                esp_err_t err = can_frame_send(BUS, HVAC_MSG, &f);

                if ((count++ % TX_LOG_EVERY) == 0) {
                    int remaining_s = (int)((s_deadline_us - now) / 1000000);
                    ESP_LOGI(CLIMATE_KEEP_TAG, "TX 0x2F3 %02X %02X %02X %02X %02X  %ds left (%s)",
                             f.data[0], f.data[1], f.data[2], f.data[3], f.data[4],
                             remaining_s, err == ESP_OK ? "ok" : "SEND-FAIL");
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(INJECT_MS));
    }
}

static void climate_keep_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode == VC_CMD_CLIMATE_KEEP_ENABLE) {
        bool enabled = (value != 0);
        if (enabled != s_climate_keep_enabled) {
            ESP_LOGW(CLIMATE_KEEP_TAG, "automation %s", enabled ? "ENABLED" : "disabled");
            s_climate_keep_enabled = enabled;
            climate_keep_save_config();
            if (!enabled) {
                climate_keep_stop_injection("automation disabled");
            }
        }
    } else if (opcode == VC_CMD_CLIMATE_KEEP_DURATION) {
        uint16_t minutes = value;
        if (minutes < KEEP_MIN_MINUTES) {
            minutes = KEEP_MIN_MINUTES;
        } else if (minutes > KEEP_MAX_MINUTES) {
            minutes = KEEP_MAX_MINUTES;
        }
        if (minutes != s_keep_minutes) {
            ESP_LOGW(CLIMATE_KEEP_TAG, "keep window set to %umin", minutes);
            s_keep_minutes = minutes;
            climate_keep_save_config();
        }
    }
}

automation_t climate_keep_automation = {
    .name           = "climate_keep",
    .tick_period_ms = 0,
    .init           = climate_keep_init,
    .on_frame       = climate_keep_on_frame,
    .on_config      = climate_keep_on_config,
    AUTOMATION_OPCODES(VC_CMD_CLIMATE_KEEP_ENABLE, VC_CMD_CLIMATE_KEEP_DURATION),
};

// ======== sport kickdown ========

// Sport kick-down: RMW UI_pedalMap=SPORT onto the car's live frame while the
// pedal is past the threshold in Drive.

static const char *SPORT_KICKDOWN_TAG = "sport_kd";

#define PEDAL_BUS      0
#define PEDAL_MSG      "DI_systemStatus"
#define PEDAL_ID       0x118
#define PEDAL_SNA      255

#define GEAR_DRIVE     4

#define PT_BUS         1
#define PT_MSG         "UI_powertrainControl"
#define PT_ID          0x334   // 0x313 before Tesla FW 2026.x
#define PT_SIG         "UI_pedalMap"

#define MAP_CHILL      0
#define MAP_SPORT      1

#define THRESHOLD_DEFAULT_PCT  80
#define THRESHOLD_MIN_PCT      10
#define THRESHOLD_MAX_PCT      95
#define RELEASE_HYST_PCT       10

#define INJECT_MS      2    // ours goes out within 2 ms of the car's frame
#define TX_LOG_EVERY   4

#define SPORT_KICKDOWN_NVS_NAMESPACE     "sport_kd"
#define NVS_KEY_ENABLED   "en"
#define NVS_KEY_THRESHOLD "thr"

static volatile bool    s_sport_kickdown_enabled = false;
static volatile uint8_t s_threshold_pct = THRESHOLD_DEFAULT_PCT;

static volatile bool s_above = false;
static volatile bool s_sport_kickdown_active = false;
static volatile int  s_baseline = -1;

static void sport_kickdown_inject_task(void *arg);

static void sport_kickdown_save_config(void)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(SPORT_KICKDOWN_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(SPORT_KICKDOWN_TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_u8(nvs, NVS_KEY_ENABLED, s_sport_kickdown_enabled ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, NVS_KEY_THRESHOLD, s_threshold_pct);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(SPORT_KICKDOWN_TAG, "failed to persist config: %s", esp_err_to_name(err));
    }
    nvs_close(nvs);
}

static void sport_kickdown_load_config(void)
{
    nvs_handle_t nvs;
    if (nvs_open(SPORT_KICKDOWN_NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return;
    }
    uint8_t v = 0;
    if (nvs_get_u8(nvs, NVS_KEY_ENABLED, &v) == ESP_OK) {
        s_sport_kickdown_enabled = (v != 0);
    }
    if (nvs_get_u8(nvs, NVS_KEY_THRESHOLD, &v) == ESP_OK
        && v >= THRESHOLD_MIN_PCT && v <= THRESHOLD_MAX_PCT) {
        s_threshold_pct = v;
    }
    nvs_close(nvs);
}

static void sport_kickdown_stop_injection(const char *why)
{
    if (!s_sport_kickdown_active) {
        return;
    }
    s_sport_kickdown_active = false;
    ESP_LOGW(SPORT_KICKDOWN_TAG, "STOP injection (%s)", why);
}

static void sport_kickdown_start_injection(double pedal_pct)
{
    can_frame_t f;
    if (can_frame_live(PT_BUS, PT_MSG, &f) != ESP_OK) {
        ESP_LOGW(SPORT_KICKDOWN_TAG, "pedal %.0f%% but no live 0x334 frame seen yet -- cannot inject",
                 pedal_pct);
        return;
    }
    double map;
    if (can_get(PT_BUS, PT_MSG, PT_SIG, &map, false) != ESP_OK) {
        return;
    }
    if ((int)map == MAP_SPORT) {
        ESP_LOGI(SPORT_KICKDOWN_TAG, "pedal %.0f%% but car already in SPORT -- nothing to do", pedal_pct);
        return;
    }
    dbc_counter_seed_from_bus(PT_BUS, PT_MSG);
    s_baseline = (int)map;
    s_sport_kickdown_active = true;
    ESP_LOGW(SPORT_KICKDOWN_TAG, "START injection: pedal %.0f%% >= %u%%, car map=%d -> SPORT",
             pedal_pct, s_threshold_pct, s_baseline);
}

static void sport_kickdown_init(automation_t *self)
{
    (void)self;
    sport_kickdown_load_config();
    s_above = false;
    s_sport_kickdown_active = false;
    xTaskCreatePinnedToCore(sport_kickdown_inject_task, "sport_kd_inj", 4096, NULL, 5, NULL, 0);
    ESP_LOGI(SPORT_KICKDOWN_TAG, "sport kick-down READY (%s), threshold=%u%% release=%u%%",
             s_sport_kickdown_enabled ? "ENABLED" : "disabled",
             s_threshold_pct, s_threshold_pct - RELEASE_HYST_PCT);
}

static void on_pedal_frame(void)
{
    double raw, gear;
    if (can_get(PEDAL_BUS, PEDAL_MSG, "DI_accelPedalPos", &raw, false) != ESP_OK
        || can_get(PEDAL_BUS, PEDAL_MSG, "DI_gear", &gear, false) != ESP_OK) {
        return;
    }
    if ((int)raw == PEDAL_SNA) {
        return;
    }
    double pct = raw * 0.4;
    bool in_drive = ((int)gear == GEAR_DRIVE);

    if (s_sport_kickdown_active && !in_drive) {
        sport_kickdown_stop_injection("left Drive");
    }

    if (!s_above) {
        if (pct >= s_threshold_pct) {
            s_above = true;
            if (!s_sport_kickdown_enabled) {
                ESP_LOGI(SPORT_KICKDOWN_TAG, "pedal %.0f%% >= %u%%, but disabled -- ignoring", pct, s_threshold_pct);
            } else if (!in_drive) {
                ESP_LOGI(SPORT_KICKDOWN_TAG, "pedal %.0f%% >= %u%%, but gear=%d (not D) -- ignoring",
                         pct, s_threshold_pct, (int)gear);
            } else {
                sport_kickdown_start_injection(pct);
            }
        }
    } else if (pct < s_threshold_pct - RELEASE_HYST_PCT) {
        s_above = false;
        if (s_sport_kickdown_active) {
            ESP_LOGI(SPORT_KICKDOWN_TAG, "pedal %.0f%% < %u%%", pct, s_threshold_pct - RELEASE_HYST_PCT);
            sport_kickdown_stop_injection("pedal released");
        }
    }
}

// Decodes the frame itself: the value cache only holds the bus-1 copy.
static void log_pt_change(uint8_t bus, const can_frame_t *f)
{
    static uint8_t last[2][7];
    static bool    have_last[2];
    if (bus > 1) return;
    uint8_t cur[7];
    memcpy(cur, f->data, 7);
    cur[6] &= 0x0F;
    if (have_last[bus] && memcmp(cur, last[bus], sizeof(cur)) == 0) {
        return;
    }
    memcpy(last[bus], cur, sizeof(cur));
    have_last[bus] = true;
    static const char *names[] = { "CHILL", "SPORT", "PERFORMANCE", "?" };
    int map = (int)dbc_unpack(f->data, dbc_sig(dbc_msg(PT_MSG), PT_SIG));
    ESP_LOGI(SPORT_KICKDOWN_TAG, "RX bus%u 0x334 %02X %02X %02X %02X %02X %02X %02X %02X  UI_pedalMap=%d (%s)",
             bus, f->data[0], f->data[1], f->data[2], f->data[3],
             f->data[4], f->data[5], f->data[6], f->data[7],
             map, names[map & 3]);
}

static void sport_kickdown_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;
    if (frame->bus_id == PEDAL_BUS && frame->frame.id == PEDAL_ID) {
        on_pedal_frame();
        return;
    }
    if (frame->frame.id == PT_ID) {
        log_pt_change(frame->bus_id, &frame->frame);
        double map;
        if (s_sport_kickdown_active && can_get(PT_BUS, PT_MSG, PT_SIG, &map, false) == ESP_OK
            && (int)map != s_baseline) {
            ESP_LOGI(SPORT_KICKDOWN_TAG, "car map %d -> %d", s_baseline, (int)map);
            sport_kickdown_stop_injection("driver changed pedal map");
        }
    }
}

static void sport_kickdown_inject_task(void *arg)
{
    (void)arg;
    dbc_msg_t m = dbc_msg(PT_MSG);
    dbc_sig_t sig_map = dbc_sig(m, PT_SIG);
    uint32_t count = 0;
    can_follow_t follow = { 0 };

    while (true) {
        if (s_sport_kickdown_active && can_follow_due(PT_MSG, &follow)) {
            can_frame_t f;
            if (can_frame_live(PT_BUS, PT_MSG, &f) != ESP_OK) {
                sport_kickdown_stop_injection("live frame lost");
            } else {
                dbc_pack(f.data, sig_map, MAP_SPORT);
                esp_err_t err = can_frame_send(PT_BUS, PT_MSG, &f);
                if ((count++ % TX_LOG_EVERY) == 0) {
                    ESP_LOGI(SPORT_KICKDOWN_TAG, "TX 0x334 %02X %02X %02X %02X %02X %02X %02X %02X (%s)",
                             f.data[0], f.data[1], f.data[2], f.data[3],
                             f.data[4], f.data[5], f.data[6], f.data[7],
                             err == ESP_OK ? "ok" : "SEND-FAIL");
                }
            }
        } else if (!s_sport_kickdown_active) {
            count = 0;
            follow = (can_follow_t){ 0 };
        }
        vTaskDelay(pdMS_TO_TICKS(INJECT_MS));
    }
}

static void sport_kickdown_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode == VC_CMD_SPORT_KICKDOWN_ENABLE) {
        bool enabled = (value != 0);
        if (enabled != s_sport_kickdown_enabled) {
            ESP_LOGW(SPORT_KICKDOWN_TAG, "automation %s", enabled ? "ENABLED" : "disabled");
            s_sport_kickdown_enabled = enabled;
            sport_kickdown_save_config();
            if (!enabled) {
                sport_kickdown_stop_injection("automation disabled");
            }
        }
    } else if (opcode == VC_CMD_SPORT_KICKDOWN_THRESHOLD) {
        uint8_t pct = (value < THRESHOLD_MIN_PCT) ? THRESHOLD_MIN_PCT
                    : (value > THRESHOLD_MAX_PCT) ? THRESHOLD_MAX_PCT
                    : (uint8_t)value;
        if (pct != s_threshold_pct) {
            ESP_LOGW(SPORT_KICKDOWN_TAG, "threshold %u%% -> %u%% (release %u%%)",
                     s_threshold_pct, pct, pct - RELEASE_HYST_PCT);
            s_threshold_pct = pct;
            sport_kickdown_save_config();
        }
    }
}

automation_t sport_kickdown_automation = {
    .name           = "sport_kickdown",
    .tick_period_ms = 0,
    .init           = sport_kickdown_init,
    .on_frame       = sport_kickdown_on_frame,
    .on_config      = sport_kickdown_on_config,
    AUTOMATION_OPCODES(VC_CMD_SPORT_KICKDOWN_ENABLE, VC_CMD_SPORT_KICKDOWN_THRESHOLD),
};

// ======== ac swing ========

// AC swing: RMW of the car's live UI_ventPanelControlRequest mux-0 frame.
// Left vent = driver (no RHD handling). Injected frames don't come back on RX,
// so a change in the car's own frame while swinging is the user moving a vent.
// On/off is never persisted: swing only starts on an explicit toggle.

static const char *AC_SWING_TAG = "ac_swing";

#define VENT_BUS      1
#define VENT_MSG      "UI_ventPanelControlRequest"
#define VENT_ID       0x253
#define VENT_MUX_POS  0
#define SIG_MUX       "UI_ventPanelMultiplex"

#define X_MIN_RAW     0
#define X_MAX_RAW     200
#define SWEEP_MS      8000   // full intensity, one direction
#define INJECT_MS     2      // ours goes out within 2 ms of the car's frame
#define BASE_STALE_US (5 * 1000 * 1000)
#define MAX_ON_US     (30LL * 60 * 1000 * 1000)

#define PRESENCE_MSG  "UI_vehicleControl2"
#define PRESENCE_SIG  "UI_userPresent"
#define PRESENCE_ID   0x3B3
#define HVAC_MSG      "UI_hvacRequest"
#define HVAC_POWER    "UI_hvacReqUserPowerState"
#define HVAC_ID       0x2F3
#define HVAC_POWER_ON 1

#define AC_SWING_NVS_NAMESPACE     "ac_swing"
#define NVS_KEY_SIDE      "side"
#define NVS_KEY_INTENSITY "int"

enum { SIDE_DRIVER, SIDE_PASSENGER, SIDE_BOTH, SIDE_COUNT };
enum { INTENSITY_LOW, INTENSITY_MEDIUM, INTENSITY_FULL, INTENSITY_COUNT };

static const char *const VENT_SIGS[] = {
    "UI_ventPanelLeftPositionX", "UI_ventPanelLeftPositionY", "UI_ventPanelLeftLateralSplit",
    "UI_ventPanelRightPositionX", "UI_ventPanelRightPositionY", "UI_ventPanelRightLateralSplit",
};
#define VENT_SIG_COUNT (sizeof(VENT_SIGS) / sizeof(VENT_SIGS[0]))
#define LEFT_X  0
#define RIGHT_X 3

static const uint8_t LOW_STEPS[]    = { 50, 100, 150 };
#define LOW_DWELL_MS    4000
static const uint8_t MEDIUM_STEPS[] = { 20, 52, 84, 116, 148, 180 };
#define MEDIUM_DWELL_MS 2000

static volatile bool    s_on;
static volatile int64_t s_on_since_us;
static volatile uint8_t s_side = SIDE_DRIVER;
static volatile uint8_t s_intensity = INTENSITY_FULL;
static volatile bool    s_ac_swing_active;
static int64_t          s_start_us;

static portMUX_TYPE s_base_lock = portMUX_INITIALIZER_UNLOCKED;
static can_frame_t  s_base;
static bool         s_have_base;
static int64_t      s_base_us;
static bool         s_ready;
static dbc_sig_t    s_sig_mux;
static dbc_sig_t    s_vent_sigs[VENT_SIG_COUNT];

static void ac_swing_inject_task(void *arg);

static void ac_swing_save_config(void)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(AC_SWING_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(AC_SWING_TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_u8(nvs, NVS_KEY_SIDE, s_side);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, NVS_KEY_INTENSITY, s_intensity);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(AC_SWING_TAG, "failed to persist config: %s", esp_err_to_name(err));
    }
    nvs_close(nvs);
}

static void ac_swing_load_config(void)
{
    nvs_handle_t nvs;
    if (nvs_open(AC_SWING_NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return;
    }
    uint8_t v = 0;
    if (nvs_get_u8(nvs, NVS_KEY_SIDE, &v) == ESP_OK && v < SIDE_COUNT) {
        s_side = v;
    }
    if (nvs_get_u8(nvs, NVS_KEY_INTENSITY, &v) == ESP_OK && v < INTENSITY_COUNT) {
        s_intensity = v;
    }
    nvs_close(nvs);
}

static void ac_swing_init(automation_t *self)
{
    (void)self;
    ac_swing_load_config();
    dbc_msg_t msg = dbc_msg(VENT_MSG);
    s_sig_mux = dbc_sig(msg, SIG_MUX);
    bool resolved = s_sig_mux != DBC_SIG_INVALID;
    for (size_t i = 0; i < VENT_SIG_COUNT; i++) {
        s_vent_sigs[i] = dbc_sig(msg, VENT_SIGS[i]);
        resolved = resolved && s_vent_sigs[i] != DBC_SIG_INVALID;
    }
    if (!resolved) {
        ESP_LOGE(AC_SWING_TAG, "vent signals missing from the DBC, AC swing disabled");
        return;
    }
    s_ready = true;
    xTaskCreatePinnedToCore(ac_swing_inject_task, "ac_swing_inj", 4096, NULL, 5, NULL, 0);
    ESP_LOGI(AC_SWING_TAG, "AC swing READY, side %u, intensity %u", s_side, s_intensity);
}

static void turn_off(const char *why)
{
    if (s_on) {
        s_on = false;
        ESP_LOGW(AC_SWING_TAG, "OFF (%s)", why);
    }
}

static bool signal_is(const char *msg, const char *sig, int expected)
{
    double v;
    return can_get(VENT_BUS, msg, sig, &v, false) == ESP_OK && (int)v == expected;
}

static bool base_fresh(void)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_base_lock);
    bool fresh = s_have_base && now - s_base_us < BASE_STALE_US;
    portEXIT_CRITICAL(&s_base_lock);
    return fresh;
}

static void toggle(void)
{
    if (s_on) {
        turn_off("toggled");
        return;
    }
    const char *refuse = NULL;
    if (!s_ready) {
        refuse = "not ready";
    } else if (!signal_is(PRESENCE_MSG, PRESENCE_SIG, 1)) {
        refuse = "driver not present";
    } else if (!signal_is(HVAC_MSG, HVAC_POWER, HVAC_POWER_ON)) {
        refuse = "climate off";
    } else if (!base_fresh()) {
        refuse = "no fresh vent frame";
    }
    if (refuse) {
        ESP_LOGW(AC_SWING_TAG, "toggle ignored: %s", refuse);
        return;
    }
    s_on_since_us = esp_timer_get_time();
    s_on = true;
    ESP_LOGW(AC_SWING_TAG, "ON");
}

static void ac_swing_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;
    if (!s_ready || frame->bus_id != VENT_BUS) {
        return;
    }
    if (s_on && frame->frame.id == PRESENCE_ID && signal_is(PRESENCE_MSG, PRESENCE_SIG, 0)) {
        turn_off("driver left");
        return;
    }
    if (s_on && frame->frame.id == HVAC_ID && !signal_is(HVAC_MSG, HVAC_POWER, HVAC_POWER_ON)) {
        turn_off("climate off");
        return;
    }
    if (frame->frame.id != VENT_ID || dbc_unpack(frame->frame.data, s_sig_mux) != VENT_MUX_POS) {
        return;
    }
    int64_t now = esp_timer_get_time();
    bool moved = false;
    portENTER_CRITICAL(&s_base_lock);
    if (s_have_base && now - s_base_us < BASE_STALE_US) {
        for (size_t i = 0; i < VENT_SIG_COUNT && !moved; i++) {
            moved = dbc_unpack(s_base.data, s_vent_sigs[i]) != dbc_unpack(frame->frame.data, s_vent_sigs[i]);
        }
    }
    s_base = frame->frame;
    s_have_base = true;
    s_base_us = now;
    portEXIT_CRITICAL(&s_base_lock);

    if (moved && s_ac_swing_active) {
        turn_off("vent moved on the screen");
    }
}

static uint8_t stepped_x(const uint8_t *steps, int count, int dwell_ms, int64_t elapsed_ms)
{
    int cycle = 2 * count - 2;
    int i = (int)((elapsed_ms / dwell_ms) % cycle);
    return steps[i < count ? i : cycle - i];
}

static uint8_t swing_x(int64_t elapsed_us)
{
    int64_t ms = elapsed_us / 1000;
    switch (s_intensity) {
    case INTENSITY_LOW:
        return stepped_x(LOW_STEPS, sizeof(LOW_STEPS), LOW_DWELL_MS, ms);
    case INTENSITY_MEDIUM:
        return stepped_x(MEDIUM_STEPS, sizeof(MEDIUM_STEPS), MEDIUM_DWELL_MS, ms);
    default: {
        int64_t t = ms % (2 * SWEEP_MS);
        if (t >= SWEEP_MS) {
            t = 2 * SWEEP_MS - t;
        }
        return (uint8_t)(X_MIN_RAW + (X_MAX_RAW - X_MIN_RAW) * t / SWEEP_MS);
    }
    }
}

static void set_active(bool active, const char *why, int64_t now)
{
    if (active == s_ac_swing_active) {
        return;
    }
    if (active) {
        s_start_us = now;
    }
    s_ac_swing_active = active;
    ESP_LOGW(AC_SWING_TAG, "%s swing (%s)", active ? "START" : "STOP", why);
}

static void ac_swing_inject_task(void *arg)
{
    (void)arg;
    can_follow_t follow = { 0 };
    while (true) {
        const char *why = NULL;
        can_frame_t f;
        int64_t now = esp_timer_get_time();

        if (s_on && now - s_on_since_us >= MAX_ON_US) {
            turn_off("max duration reached");
        }
        if (!s_on) {
            why = "off";
        } else {
            bool fresh = false;
            portENTER_CRITICAL(&s_base_lock);
            if (s_have_base) {
                f = s_base;
                fresh = (now - s_base_us) < BASE_STALE_US;
            }
            portEXIT_CRITICAL(&s_base_lock);
            if (!fresh) {
                why = "no fresh vent frame";
            }
        }

        if (why) {
            set_active(false, why, now);
            follow = (can_follow_t){ 0 };
        } else if (can_follow_due(VENT_MSG, &follow)) {
            set_active(true, "on, live vent frame", now);
            uint8_t x = swing_x(now - s_start_us);
            if (s_side != SIDE_PASSENGER) {
                dbc_pack(f.data, s_vent_sigs[LEFT_X], x);
            }
            if (s_side != SIDE_DRIVER) {
                dbc_pack(f.data, s_vent_sigs[RIGHT_X], x);
            }
            can_frame_send(VENT_BUS, VENT_MSG, &f);
        }
        vTaskDelay(pdMS_TO_TICKS(INJECT_MS));
    }
}

static void ac_swing_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode == VC_CMD_AC_SWING_TOGGLE) {
        toggle();
        return;
    }
    if (opcode == VC_CMD_AC_SWING_SIDE) {
        uint8_t side = value < SIDE_COUNT ? (uint8_t)value : SIDE_DRIVER;
        if (side == s_side) {
            return;
        }
        ESP_LOGW(AC_SWING_TAG, "side %u -> %u", s_side, side);
        s_side = side;
    } else if (opcode == VC_CMD_AC_SWING_INTENSITY) {
        uint8_t intensity = value < INTENSITY_COUNT ? (uint8_t)value : INTENSITY_FULL;
        if (intensity == s_intensity) {
            return;
        }
        ESP_LOGW(AC_SWING_TAG, "intensity %u -> %u", s_intensity, intensity);
        s_intensity = intensity;
    } else {
        return;
    }
    ac_swing_save_config();
}

automation_t ac_swing_automation = {
    .name           = "ac_swing",
    .tick_period_ms = 0,
    .init           = ac_swing_init,
    .on_frame       = ac_swing_on_frame,
    .on_config      = ac_swing_on_config,
    AUTOMATION_OPCODES(VC_CMD_AC_SWING_TOGGLE, VC_CMD_AC_SWING_SIDE, VC_CMD_AC_SWING_INTENSITY),
};

// ======== signal off ========

// Turn signal off in Park: shifting into P with one turn signal blinking cancels it, the way Autopilot cancels
// its own (DAS_bodyControls.DAS_turnIndicatorRequest = CANCEL, one frame). Both sides blinking is the hazards:
// left alone. Off by default; enabled over BLE, persisted in NVS.

static const char *SIGNAL_OFF_TAG = "signal_off";

#define GEAR_BUS     0
#define LAMP_BUS     1
#define GEAR_P       1
#define LIT_HOLD_US  (1000 * 1000)   // a blinking lamp is dark ~0.35 s at a time
#define TRIES        3               // cancels, 1 s apart, while the lamp keeps blinking
#define NVS_NS       "signal_off"

static bool    s_signal_off_enabled;
static int     s_gear = -1;
static int64_t s_lit_us[2];          // last time each side's lamp was seen lit (0 left, 1 right)
static int     s_tries;              // cancels still to send for this shift into P
static int64_t s_next_us;

static void lamp(int side, const char *msg, const char *sig, int64_t now)
{
    double v;
    if (can_get(LAMP_BUS, msg, sig, &v, false) == ESP_OK && v == 1.0) s_lit_us[side] = now;
}

static void signal_off_init(automation_t *self)
{
    (void)self;
    nvs_handle_t nvs;
    uint8_t en = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_u8(nvs, "en", &en);
        nvs_close(nvs);
    }
    s_signal_off_enabled = en;
    ESP_LOGI(SIGNAL_OFF_TAG, "ready (%s)", s_signal_off_enabled ? "enabled" : "disabled");
}

static void signal_off_tick(automation_t *self)
{
    (void)self;
    int64_t now = esp_timer_get_time();
    lamp(0, "VCLEFT_lightStatus", "VCLEFT_turnSignalStatus", now);
    lamp(1, "VCRIGHT_lightStatus", "VCRIGHT_turnSignalStatus", now);
    bool left = now - s_lit_us[0] < LIT_HOLD_US, right = now - s_lit_us[1] < LIT_HOLD_US;

    double g;
    int gear = can_msg_fresh("DI_systemStatus", 500)
               && can_get(GEAR_BUS, "DI_systemStatus", "DI_gear", &g, false) == ESP_OK ? (int)g : -1;
    if (gear == GEAR_P && s_gear >= 2 && s_gear <= 4) {   // R, N or D -> P
        s_tries = s_signal_off_enabled ? TRIES : 0;
        s_next_us = now;
    }
    if (gear >= 0) s_gear = gear;
    if (gear != GEAR_P || left == right) s_tries = 0;     // moved off P, signal stopped, or hazards
    if (s_tries == 0 || now < s_next_us) return;
    if (!can_msg_clear("DAS_bodyControls")) return;   // the car's frame is due: try again next tick

    // Continue the car's own counter so the frame isn't dropped as a repeat; the live frame keeps every other
    // request (headlights, wipers, hazards) as Autopilot last sent it.
    dbc_counter_seed_from_bus(LAMP_BUS, "DAS_bodyControls");
    esp_err_t err = can_send_live(LAMP_BUS, "DAS_bodyControls", "DAS_turnIndicatorRequest", 3, false);
    ESP_LOGI(SIGNAL_OFF_TAG, "in Park with the %s signal on: cancel %d/%d (%s)", left ? "left" : "right",
             TRIES - s_tries + 1, TRIES, esp_err_to_name(err));
    s_tries--;
    s_next_us = now + 1000 * 1000;
}

static void signal_off_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode != VC_CMD_SIGNAL_OFF_ENABLE || s_signal_off_enabled == (value != 0)) return;
    s_signal_off_enabled = value != 0;
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS, NVS_READWRITE, &nvs) == ESP_OK) {
        if (nvs_set_u8(nvs, "en", s_signal_off_enabled) == ESP_OK) nvs_commit(nvs);
        nvs_close(nvs);
    }
    ESP_LOGW(SIGNAL_OFF_TAG, "automation %s", s_signal_off_enabled ? "enabled" : "disabled");
}

automation_t signal_off_automation = {
    .name           = "signal_off",
    .tick_period_ms = 100,
    .init           = signal_off_init,
    .on_tick        = signal_off_tick,
    .on_config      = signal_off_on_config,
    AUTOMATION_OPCODES(VC_CMD_SIGNAL_OFF_ENABLE),
};

// ======== door unlatch ========

// Pops one door latch like the Tesla app's "Unlatch Door". Refused in R/N/D or
// while moving.
//
// VCSEC held OPEN for 8 consecutive 100 ms frames in captures, but it keeps
// sending its own all-zero 0x1F9 while we inject. Phase-lock to the car: send
// ours right after each of its frames (so its NONE is overwritten within ~1 ms)
// plus a 20 ms fill, for the same ~800 ms hold. Measured on a 2023 Model Y; a
// plain 20 ms burst also worked but less consistently.
// Reason RKE = remote keyless entry (what the Tesla app's request carries).

static const char *DOOR_UNLATCH_TAG = "door_unlatch";

#define GEAR_NEUTRAL        3
#define EPB_PARK            3   // EPB{L,R}_unitStatus
#define UNLATCH_FILL_MS     20
#define UNLATCH_HOLD_MS     800
#define CLOSURE_OPEN        3
#define REASON_RKE          1

static SemaphoreHandle_t s_unlatch_sem;       // given on each car 0x1F9 while unlatching
static volatile uint32_t s_unlatch_id = 0;    // 0 = no unlatch in progress

// DI_systemStatus and DI_speed arrive at 50-100 Hz while the drive inverter is
// awake; older than this, the cached gear/speed no longer describes the car.
#define DI_FRESH_MS 500

// Pop one door latch. Builds a zero frame (never the car's live bytes, which
// may carry other requests), sets that door's ClosureRequest + RequestReason
// and repeats at the car's own cadence; the car's zero frames act as release.
static void door_unlatch(uint16_t door)
{
    static const char *const kClosure[4] = {
        "VCSEC_frontLeftClosureRequest", "VCSEC_frontRightClosureRequest",
        "VCSEC_rearLeftClosureRequest",  "VCSEC_rearRightClosureRequest" };
    static const char *const kReason[4] = {
        "VCSEC_frontLeftRequestReason", "VCSEC_frontRightRequestReason",
        "VCSEC_rearLeftRequestReason",  "VCSEC_rearRightRequestReason" };
    if (door > 3) return;
    // With live DI data: refuse in R/N/D or when moving (not "must be P": a
    // parked car's DI goes to standby and stops reporting P). Without fresh DI
    // frames (DI asleep, DashKit restarted while it sleeps, or the chassis bus
    // gone quiet), fail closed unless both parking-brake calipers report PARK.
    double g = -1, kph = -1, l = -1, r = -1;
    bool di = can_msg_fresh("DI_systemStatus", DI_FRESH_MS)
           && can_msg_fresh("DI_speed", DI_FRESH_MS)
           && can_get(GEAR_BUS, "DI_systemStatus", "DI_gear", &g, false) == ESP_OK
           && can_get(GEAR_BUS, "DI_speed", "DI_vehicleSpeed", &kph, true) == ESP_OK;
    bool refuse = di ? ((int)g == GEAR_REVERSE || (int)g == GEAR_NEUTRAL || (int)g == GEAR_DRIVE || kph > 0.5)
                     : !(can_get(BUS, "EPBL_internalStatus", "EPBL_unitStatus", &l, false) == ESP_OK
                         && can_get(BUS, "EPBR_internalStatus", "EPBR_unitStatus", &r, false) == ESP_OK
                         && (int)l == EPB_PARK && (int)r == EPB_PARK);
    if (refuse) {
        ESP_LOGW(DOOR_UNLATCH_TAG, "door unlatch %u ignored: gear %d, %.1f kph, EPB %d/%d", door, (int)g, kph, (int)l, (int)r);
        return;
    }
    dbc_msg_t m = dbc_msg("VCSEC_requests");
    dbc_sig_t sc = dbc_sig(m, kClosure[door]), sr = dbc_sig(m, kReason[door]);
    if (sc < 0 || sr < 0) return;
    can_frame_t f;
    if (can_frame_init("VCSEC_requests", &f) != ESP_OK) return;
    dbc_pack(f.data, sc, CLOSURE_OPEN);
    dbc_pack(f.data, sr, REASON_RKE);
    ESP_LOGI(DOOR_UNLATCH_TAG, "door unlatch %u", door);
    xSemaphoreTake(s_unlatch_sem, 0);   // drop a stale give
    s_unlatch_id = f.id;
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(UNLATCH_HOLD_MS);
    while ((int32_t)(end - xTaskGetTickCount()) > 0) {
        // Not while the car's next frame is due. A full TX FIFO (busy bus) just
        // costs one frame; keep the hold going.
        if (can_msg_clear("VCSEC_requests")) {
            can_frame_send(BUS, "VCSEC_requests", &f);
        }
        xSemaphoreTake(s_unlatch_sem, pdMS_TO_TICKS(UNLATCH_FILL_MS));
    }
    s_unlatch_id = 0;
}

static void door_unlatch_init(automation_t *self)
{
    (void)self;
    s_unlatch_sem = xSemaphoreCreateBinary();
}

static void door_unlatch_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;
    if (s_unlatch_id && frame->bus_id == BUS && frame->frame.id == s_unlatch_id) {
        xSemaphoreGive(s_unlatch_sem);
    }
}

// Runs on the command worker, like the commands above, so it may block.
static void door_unlatch_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    (void)opcode;
    if (s_unlatch_sem) {
        door_unlatch(value);
    }
}

automation_t door_unlatch_automation = {
    .name      = "door_unlatch",
    .init      = door_unlatch_init,
    .on_frame  = door_unlatch_on_frame,
    .on_config = door_unlatch_on_config,
    AUTOMATION_OPCODES(VC_CMD_DOOR_UNLATCH),
};

// ======== The automations that run ========
extern automation_t multi_finger_automation;   // automation/multi_finger.c: runs the taps above
extern automation_t rules_automation;          // automation/rules.c: runs the rules above

automation_t *const g_automations[] = {
    &wiper_off_automation,
    &auto_high_beam_automation,
    &multi_finger_automation,
    &battery_preheat_automation,
    &climate_keep_automation,
    &sport_kickdown_automation,
    &ac_swing_automation,
    &signal_off_automation,
    &door_unlatch_automation,
    &rules_automation,
};
const size_t g_automation_count = COUNT(g_automations);
