// All commands, holds, rules and automations. To add one, edit this file only.
//
// A CAN message named here that dbc/used_messages.txt doesn't list is decoded
// from the vehicle bus (bus 1); the build regenerates the DBC tables. For the
// chassis bus, or a period the DBC lacks, add a line like:
//   // dbc: <message> <bus> [<period in ms>]     e.g. bus 0, period 100
//
// The app side of a feature is a row in dashkit-features.json in the dashpilot
// repo, with the same opcode. Use an opcode from 0x60 up that nothing else takes.

#include "feature_rows.h"
#include "vehicle_control.h"
#include "battery_preheat.h"
#include "dbc.h"
#include "automation.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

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
// Anything a rule can't express: write an automation_t here (or in its own
// file under automation/) and list it below. feature_setting_get/set keep its
// settings across reboots.
extern automation_t wiper_off_automation;
extern automation_t auto_high_beam_automation;
extern automation_t multi_finger_automation;
extern automation_t battery_preheat_automation;
extern automation_t climate_keep_automation;
extern automation_t sport_kickdown_automation;
extern automation_t ac_swing_automation;
extern automation_t signal_off_automation;
extern automation_t rules_automation;

automation_t *const g_automations[] = {
    &wiper_off_automation,
    &auto_high_beam_automation,
    &multi_finger_automation,
    &battery_preheat_automation,
    &climate_keep_automation,
    &sport_kickdown_automation,
    &ac_swing_automation,
    &signal_off_automation,
    &rules_automation,
};
const size_t g_automation_count = COUNT(g_automations);
