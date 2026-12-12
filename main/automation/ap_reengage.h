#pragma once

// Re-engage stock Autosteer after a full-detent lane change drops it.
// Host tests call the state machine directly; the .c file reads CAN and sends.

#include <stdbool.h>
#include <stdint.h>

#define AP_REENGAGE_MIN_KPH       10.0
#define AP_REENGAGE_GLITCH_MS     1000  // watch only: unavailable with no full-detent blinker
#define AP_REENGAGE_SETTLE_MS     400   // ap == AVAILABLE must hold this long before a pull
#define AP_REENGAGE_ARM_MS        20000 // give up if the blinker never finishes
#define AP_REENGAGE_PULL_DOWN1_MS 80    // DOWN_1, then DOWN_2: one 200 ms pull
#define AP_REENGAGE_PULL_DOWN2_MS 120
#define AP_REENGAGE_PULL_GAP_MS   120   // idle between the two pulls
#define AP_REENGAGE_STALK_LATCH_MS 2000  // remember a full detent after it returns to idle
#define AP_REENGAGE_CANCEL_LATCH_MS 750   // recent brake apply or right-stalk up
#define AP_REENGAGE_MAX_RETRIES     3     // pull attempts per armed cycle
#define AP_REENGAGE_RETRY_WAIT_MS   700   // pause between attempts
#define AP_REENGAGE_RETRY_BUDGET_MS 6000  // from the first pull of the cycle

// |SCCM_steeringAngleSpeed|, deg/s. Scale 0.5, offset -4096. Not the raw angle.
#define AP_REENGAGE_MAX_STEER_RATE_DPS    20.0

// Freshness. 0x370 is about 100 Hz on the Model Y chassis bus (155600, 161238).
#define AP_REENGAGE_EPAS_FRESH_MS    80   // 0x370 bus 0, about 10 ms
#define AP_REENGAGE_STEER_FRESH_MS   80   // 0x129 bus 0, median ~9.5 ms, p99 ~49
#define AP_REENGAGE_ESP_FRESH_MS     100  // 0x145 bus 0, median ~20 ms, p99 ~66
#define AP_REENGAGE_DAS_CH_FRESH_MS  1500 // chassis 0x399, median ~489 ms
#define AP_REENGAGE_ACT_FRESH_MS     1500 // 0x389 bus 0, median ~494 ms
#define AP_REENGAGE_BODY_FRESH_MS    1500 // 0x3E9 bus 1, median ~492 ms
#define AP_REENGAGE_LIGHT_FRESH_MS   800  // 0x3F1 bus 1, median ~249 ms, p99 ~372 (DBC says 100)
#define AP_REENGAGE_DOOR_FRESH_MS    400  // 0x102 bus 1, median ~100 ms, p99 ~208
#define AP_REENGAGE_MUX_FRESH_MS     500  // 0x3C2 mux 0, same gap the high-beam hold allows

typedef enum {
    AP_ST_WATCH = 0,
    AP_ST_ARMED,
    AP_ST_SETTLE,
    AP_ST_FIRE,
    AP_ST_RETRY,
    AP_ST_COOLDOWN,
} ap_reengage_st_t;

typedef enum {
    AP_WHY_NONE = 0,
    AP_WHY_ACC,
    AP_WHY_GEAR,
    AP_WHY_SPEED,
    AP_WHY_BLIND,
    AP_WHY_HANDS,
    AP_WHY_LSS,
    AP_WHY_BRAKE,
    AP_WHY_STALE,
    AP_WHY_TIMEOUT,
    AP_WHY_ACTIVE, // driver re-engaged
    AP_WHY_AP,     // left AVAILABLE and stayed there
    AP_WHY_STALK,
    AP_WHY_TX,     // 0x229 not fresh enough to send beside the car
    AP_WHY_DONE,
    AP_WHY_HAZARD,
    AP_WHY_EAC,
    AP_WHY_COLLISION,
    AP_WHY_ESP,
    AP_WHY_ABS,
    AP_WHY_ACT,
    AP_WHY_BUCKLE,
    AP_WHY_DOOR,
    AP_WHY_AUTOPARK,
} ap_reengage_why_t;

// -1 (or speed_kph < 0) means missing or stale. turn 4 = stalk up = right, 8 = stalk down = left.
// hazard_sw is the button (1 pressed). hazard_das is DAS_hazardLightRequest (1 ON; 3 SNA is stale).
// hazard_front is VCFRONT_hazardLightRequest (any nonzero reason). eac is EPAS3S_eacStatus
// from chassis 0x370. fcw, side_warn, and side_inhibit are chassis DAS_status.
// side collision avoid and lane departure are not gates (stuck on this car).
// steer_valid is 1 only when 0x129 is fresh and SCCM_steeringAngleValidity is VALID.
// brake is ESP_driverBrakeApply: 1 = not applied. Anything else is braking.
// gear_stalk is the car's 0x229 SCCM_gearStalkStatus (RX only). 1 and 2 are stalk up.
// autopark is 0 when chassis DAS autopark flags are idle. esp_stab 2 = engaged, 3 = faulted.
// buckle 2 = buckled. door 2 = closed.
typedef struct {
    int ap, acc, gear, stalk, blind_l, blind_r, hands, lss, brake, lamp_l, lamp_r;
    int gear_stalk, autopark;
    double speed_kph;
    bool stalk_tx_ok;
    int hazard_sw, hazard_das, hazard_front;
    int eac;
    int fcw, side_warn, side_inhibit;
    int steer_valid;
    double steer_rate_dps;
    int esp_stab, abs_evt, act_fail, buckle, door;
} ap_reengage_in_t;

typedef struct {
    ap_reengage_st_t st;
    ap_reengage_why_t why;
    int mode; // 0 off, 1 single pull, 2 double pull
    int turn; // 4 or 8, latched at arm
    bool was_active;
    int stalk_latched; // 4 or 8 while Autosteer was active, else 0
    int attempts;      // finished pull attempts this arm
    int64_t stalk_latched_us, cancel_brake_us, cancel_stalk_us;
    int64_t glitch_us, arm_us, settle_us, fire_us, retry_us, budget_us;
} ap_reengage_sm_t;

void ap_reengage_sm_init(ap_reengage_sm_t *sm);
void ap_reengage_sm_reset(ap_reengage_sm_t *sm);
// Gear to send this step: 0 idle, 3 DOWN_1, 4 DOWN_2.
int ap_reengage_sm_step(ap_reengage_sm_t *sm, int64_t now_us, const ap_reengage_in_t *in);
