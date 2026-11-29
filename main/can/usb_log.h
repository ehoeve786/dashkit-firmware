#pragma once

// The firmware log, copied to the USB port as "G,<line>" lines ("g,<rest>" continues the line before) while the
// comma 3X or the app reads it. Call first thing, right after nvs_flash_init, so the boot is in it.
void usb_log_init(void);
