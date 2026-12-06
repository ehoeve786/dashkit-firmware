#pragma once

// Row types for main/features.c. Each row only says what to do; commands and
// holds run in controls/vehicle_control.c, rules in automation/rules.c.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// An app button that sets one signal to the value the app sends.
// hold_ms 0: a short burst. Otherwise held for hold_ms, then set back to 0.
typedef struct {
    uint8_t     opcode;
    const char *name;
    const char *msg;
    const char *sig;
    uint16_t    hold_ms;
} feature_command_t;

// An app button that toggles holding one signal at a value, after each of the
// car's frames. It stops on the next press, when the driver changes the signal
// on the screen, or when `keep` turns false.
typedef struct {
    uint8_t     opcode;
    const char *name;
    const char *msg;
    const char *sig;
    int  (*pick)(int car);   // value to hold, from the car's (-1 = unknown); -1 = don't
    bool (*keep)(void);      // NULL = always
} feature_hold_t;

// A condition on one signal: `sig` of `msg` compared with `value` (raw, as in
// the DBC). op: '=' equal, '!' not equal, '>' greater, '<' less.
// False while the car isn't sending `msg`.
typedef struct {
    const char *msg;
    const char *sig;
    char        op;
    double      value;
} feature_cond_t;

// When all of `when` become true, sets `sig` of `msg` to `value`, `repeat`
// times (0 = once) one car period apart, while they stay true. On and off with
// the `opcode` setting from the app (1 = on, 0 = off, saved; off by default).
#define RULE_MAX_CONDS 3
typedef struct {
    uint8_t        opcode;
    const char    *name;
    feature_cond_t when[RULE_MAX_CONDS];   // unused: { 0 }
    const char    *msg;
    const char    *sig;
    double         value;
    uint8_t        repeat;
} feature_rule_t;

// What a multi-finger tap bound to `action` does: the same as the app sending
// `opcode` with `value`. With alt_opcode set, taps alternate between that and
// the alt command, starting with opcode/value; `is_on`, if set, picks instead
// (true = send the alt command).
typedef struct {
    uint8_t     action;      // the code the app binds; unique, not 0
    const char *name;
    uint8_t     opcode;
    uint16_t    value;
    uint8_t     alt_opcode;  // 0 = none
    uint16_t    alt_value;
    bool      (*is_on)(void);
} feature_tap_t;

// A setting saved across reboots, by opcode. For automations written in
// features.c; rules use it for their on/off.
uint16_t feature_setting_get(uint8_t opcode, uint16_t fallback);
void     feature_setting_set(uint8_t opcode, uint16_t value);

struct automation;
extern struct automation *const g_automations[];
extern const size_t              g_automation_count;

extern const feature_rule_t    g_feature_rules[];
extern const size_t            g_feature_rule_count;

extern const feature_command_t g_feature_commands[];
extern const size_t            g_feature_command_count;
extern const feature_hold_t    g_feature_holds[];
extern const size_t            g_feature_hold_count;
extern const feature_tap_t     g_feature_taps[];
extern const size_t            g_feature_tap_count;
