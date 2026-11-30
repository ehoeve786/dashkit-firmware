#pragma once

// Row types for main/features.c. The engines that run them are in
// controls/vehicle_control.c; each row only says what to send.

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

extern const feature_command_t g_feature_commands[];
extern const size_t            g_feature_command_count;
extern const feature_hold_t    g_feature_holds[];
extern const size_t            g_feature_hold_count;
