#pragma once

// The firmware log, copied to the USB port as "G,<line>" lines ("g,<rest>" continues the line before) while the
// comma 3X or the app reads it. Call first thing, right after nvs_flash_init, so the boot is in it.
// Lines that could not be copied (another task was logging, or the USB buffer was full) are counted, and the next
// line copied is preceded by "G,usb_log: <n> log lines lost (<b> busy, <f> buffer full)". A logging task waits up to
// 2 ms for another task's line before it counts its own as lost.
void usb_log_init(void);

// fn runs on the esp_timer task each time a USB reader appears, so it can log again what the reader missed
// (the boot line comes before the comma 3X is heard). Call once, after usb_log_init.
void usb_log_set_banner(void (*fn)(void));

// Logs the banner again (on the esp_timer task): called when the comma 3X or a USB host is first heard (again) and
// when diagnostic records switch on (a CANLens recording starts, maybe long after the boot).
void usb_log_banner_again(void);
