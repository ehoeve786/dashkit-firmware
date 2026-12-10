#pragma once
// The one idle rule for the injector tasks (ac_swing, climate_keep, sport_kickdown, vehicle_control's inject_task):
// while active they poll every few ms; otherwise they block until whatever arms them calls injector_wake(). The
// notification latches, so a wake that comes before the task reaches its wait is not lost.
// Tick-based automations use automation_tick_start/stop (automation.h) instead: they run on the esp_timer task.
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Block until injector_wake().
static inline void injector_idle(void)
{
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

// Active: wait period_ms before the next poll. Idle: injector_idle().
static inline void injector_wait(bool active, uint32_t period_ms)
{
    if (active) {
        vTaskDelay(pdMS_TO_TICKS(period_ms));
    } else {
        injector_idle();
    }
}

// Wake an injector task that has just been armed (NULL: not started yet, nothing to wake).
static inline void injector_wake(TaskHandle_t task)
{
    if (task) {
        xTaskNotifyGive(task);
    }
}
