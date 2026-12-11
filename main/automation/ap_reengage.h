#pragma once

// Re-engage stock Autosteer after a full-detent lane change drops it.
// Host tests call the state machine directly; the .c file reads CAN and sends.

#include <stdbool.h>
#include <stdint.h>

#define AP_REENGAGE_MIN_KPH       10.0
#define AP_REENGAGE_GLITCH_MS     1000  // one 0x39B sample (~490 ms) of UNAVAILABLE still counts
#define AP_REENGAGE_SETTLE_MS     400   // ap == AVAILABLE must hold this long before a pull
#define AP_REENGAGE_ARM_MS        20000 // give up if the blinker never finishes
#define AP_REENGAGE_PULL_DOWN1_MS 80    // DOWN_1, then DOWN_2: one 200 ms pull
#define AP_REENGAGE_PULL_DOWN2_MS 120
#define AP_REENGAGE_PULL_GAP_MS   120   // idle between the two pulls

typedef enum {
    AP_ST_WATCH = 0,
    AP_ST_ARMED,
    AP_ST_SETTLE,
    AP_ST_FIRE,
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
} ap_reengage_why_t;

// -1 (or speed_kph < 0) means missing or stale. turn 4 = stalk up = right, 8 = stalk down = left.
typedef struct {
    int ap, acc, gear, stalk, blind_l, blind_r, hands, lss, brake, lamp_l, lamp_r;
    double speed_kph;
    bool stalk_tx_ok;
} ap_reengage_in_t;

typedef struct {
    ap_reengage_st_t st;
    ap_reengage_why_t why;
    int mode; // 0 off, 1 single pull, 2 double pull
    int turn; // 4 or 8, latched at arm
    bool was_active;
    int64_t glitch_us, arm_us, settle_us, fire_us;
} ap_reengage_sm_t;

void ap_reengage_sm_init(ap_reengage_sm_t *sm);
void ap_reengage_sm_reset(ap_reengage_sm_t *sm);
// Gear to send this step: 0 idle, 3 DOWN_1, 4 DOWN_2.
int ap_reengage_sm_step(ap_reengage_sm_t *sm, int64_t now_us, const ap_reengage_in_t *in);
