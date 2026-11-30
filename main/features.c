// All commands and holds. To add one, add a row here.
// The messages they use must be in dbc/used_messages.txt.

#include "feature_rows.h"
#include "vehicle_control.h"
#include "dbc.h"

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
