#include "usb_log.h"
#include "usb_link.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdarg.h>
#include <stdio.h>

#define LOG_MAX 300   // longer log lines are cut

static bool              s_open;   // the last log piece didn't end its line: the next one continues it
static SemaphoreHandle_t s_lock;   // the line buffer: one task at a time; a log from within the hook skips
static uint32_t          s_lost_busy;   // pieces not copied while a reader was there, not yet reported (atomic):
static uint32_t          s_lost_full;   //   the line lock stayed busy / the USB buffer was full
#define LOCK_WAIT_MS 2     // another task's line takes well under 1 ms (format + a non-blocking copy); keep a logging task's delay small
static void            (*s_banner_fn)(void);
static esp_timer_handle_t s_banner;

// Writes all of buf or counts it lost. 1 ms covers the frame-line task holding the driver's TX lock (a 0 wait lost
// the line then, reported as "buffer full"); a full buffer still costs a log call at most 1 ms.
static void put(const char *buf, int len)
{
    if (usb_serial_jtag_write_bytes(buf, len, pdMS_TO_TICKS(1)) != len) __atomic_fetch_add(&s_lost_full, 1, __ATOMIC_RELAXED);
}

static int log_hook(const char *fmt, va_list args)
{
    // a copy for whoever reads the USB port (comma 3X, app), as whole lines: the frame lines come between them
    if (usb_link_listener()) {
        // Wait a little for another task's line (a log from within this hook, by the holder itself, skips at once).
        bool mine = xSemaphoreGetMutexHolder(s_lock) == xTaskGetCurrentTaskHandle();
        if (!mine && xSemaphoreTake(s_lock, pdMS_TO_TICKS(LOCK_WAIT_MS)) == pdTRUE) {
            static char line[LOG_MAX + 3];
            if (!s_open) {   // reported between whole lines only
                uint32_t busy = __atomic_exchange_n(&s_lost_busy, 0, __ATOMIC_RELAXED);
                uint32_t full = __atomic_exchange_n(&s_lost_full, 0, __ATOMIC_RELAXED);
                if (busy + full) {
                    put(line, snprintf(line, sizeof(line), "G,usb_log: %lu log lines lost (%lu busy, %lu buffer full)\n",
                                       (unsigned long)(busy + full), (unsigned long)busy, (unsigned long)full));
                }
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
            __atomic_fetch_add(&s_lost_busy, 1, __ATOMIC_RELAXED);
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
