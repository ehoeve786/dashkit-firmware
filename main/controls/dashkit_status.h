#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// DASHKIT_status: an app-only frame (bus 1, 0x7F3, never sent on CAN) with the DashKit's own state, once a second
// and at once on every change, so the app is right after a reconnect or an app restart. One bit per owner.
#define DASHKIT_STATUS_PREHEAT   0x01   // battery preheat injection on
#define DASHKIT_STATUS_KICKDOWN  0x02   // sport kick-down injecting Standard
#define DASHKIT_STATUS_COMMA     0x04   // a comma 3X is sending its status over USB (none for 2 s: off)

void dashkit_status_init(void);
// Sets or clears one bit; reports at once when it changed.
void dashkit_status_set(uint8_t bit, bool on);

#ifdef __cplusplus
}
#endif
