#include "dashkit_status.h"
#include "can_manager.h"

#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "dashkit_status";

static uint8_t s_bits;   // DASHKIT_STATUS_* bits, changed atomically

static void report(void)
{
    can_tagged_frame_t t = { .bus_id = 1, .frame = { .id = 0x7F3, .dlc = 1,
                                                     .data = { __atomic_load_n(&s_bits, __ATOMIC_RELAXED) } } };
    can_manager_inject(&t);
}

static void report_cb(void *arg)
{
    (void)arg;
    report();
}

void dashkit_status_init(void)
{
    const esp_timer_create_args_t args = { .callback = report_cb, .name = "dashkit_status" };
    esp_timer_handle_t timer;
    if (esp_timer_create(&args, &timer) != ESP_OK || esp_timer_start_periodic(timer, 1000 * 1000) != ESP_OK) {
        ESP_LOGE(TAG, "report timer failed");
    }
}

void dashkit_status_set(uint8_t bit, bool on)
{
    uint8_t was = on ? __atomic_fetch_or(&s_bits, bit, __ATOMIC_RELAXED) : __atomic_fetch_and(&s_bits, (uint8_t)~bit, __ATOMIC_RELAXED);
    if (!(was & bit) != !on) report();
}
