#include "usb_log.h"
#include "can_manager.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdarg.h>
#include <stdio.h>

#define LOG_MAX 300   // longer log lines are cut

static bool              s_open;   // the last log piece didn't end its line: the next one continues it
static SemaphoreHandle_t s_lock;   // the line buffer: one task at a time, a busy one skips (also a log from within)
static uint32_t          s_lost;   // pieces not copied while a reader was there, not yet reported (atomic)
static void            (*s_banner_fn)(void);
static esp_timer_handle_t s_banner;

// Writes all of buf or counts it lost (0 wait: a log call must never block on the USB host).
static void put(const char *buf, int len)
{
    if (usb_serial_jtag_write_bytes(buf, len, 0) != len) __atomic_fetch_add(&s_lost, 1, __ATOMIC_RELAXED);
}

static int log_hook(const char *fmt, va_list args)
{
    // a copy for whoever reads the USB port (comma 3X, app), as whole lines: the frame lines come between them
    if (can_manager_usb_listener()) {
        if (xSemaphoreTake(s_lock, 0) == pdTRUE) {
            static char line[LOG_MAX + 3];
            uint32_t lost = __atomic_exchange_n(&s_lost, 0, __ATOMIC_RELAXED);
            if (lost && !s_open) {   // reported between whole lines only
                put(line, snprintf(line, sizeof(line), "G,usb_log: %lu log lines lost\n", (unsigned long)lost));
            } else if (lost) {
                __atomic_fetch_add(&s_lost, lost, __ATOMIC_RELAXED);
            }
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
                put(line, n + 3);
            }
            xSemaphoreGive(s_lock);
        } else {
            __atomic_fetch_add(&s_lost, 1, __ATOMIC_RELAXED);
        }
    }
    return vprintf(fmt, args);  // the console as before
}

static void banner_cb(void *arg)
{
    (void)arg;
    if (s_banner_fn) s_banner_fn();
}

void usb_log_init(void)
{
    if ((s_lock = xSemaphoreCreateMutex())) esp_log_set_vprintf(log_hook);
}

void usb_log_set_banner(void (*fn)(void))
{
    s_banner_fn = fn;
    const esp_timer_create_args_t args = { .callback = banner_cb, .name = "usb_log_banner" };
    if (esp_timer_create(&args, &s_banner) != ESP_OK) s_banner = NULL;
}

void usb_log_banner_again(void)
{
    // On the esp_timer task: the USB link's own task has too little stack for a log call.
    if (s_banner) esp_timer_start_once(s_banner, 0);   // already pending: ESP_ERR_INVALID_STATE, fine
}
