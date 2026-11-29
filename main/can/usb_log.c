#include "usb_log.h"
#include "can_manager.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdarg.h>
#include <stdio.h>

#define LOG_MAX 300   // longer log lines are cut

static bool              s_open;   // the last log piece didn't end its line: the next one continues it
static SemaphoreHandle_t s_lock;   // the line buffer: one task at a time, a busy one skips (also a log from within)

static int log_hook(const char *fmt, va_list args)
{
    // a copy for whoever reads the USB port (comma 3X, app), as whole lines: the frame lines come between them
    if (can_manager_usb_listener() && xSemaphoreTake(s_lock, 0) == pdTRUE) {
        static char line[LOG_MAX + 3];
        va_list copy;
        va_copy(copy, args);
        int n = vsnprintf(line + 2, LOG_MAX + 1, fmt, copy);
        va_end(copy);
        if (n > 0) {
            if (n > LOG_MAX) n = LOG_MAX;
            line[0] = s_open ? 'g' : 'G'; line[1] = ',';   // "g" continues the line before, "G" starts one
            s_open = line[n + 1] != '\n';
            if (!s_open) line[n + 1] = ' ';
            line[n + 2] = '\n';
            usb_serial_jtag_write_bytes(line, n + 3, 0);
        }
        xSemaphoreGive(s_lock);
    }
    return vprintf(fmt, args);  // the console as before
}

void usb_log_init(void)
{
    if ((s_lock = xSemaphoreCreateMutex())) esp_log_set_vprintf(log_hook);
}
