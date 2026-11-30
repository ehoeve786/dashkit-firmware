#include "automation_manager.h"
#include "automation.h"
#include "feature_rows.h"
#include "can_manager.h"

#include "esp_log.h"
#include "esp_timer.h"
#include <inttypes.h>

static const char *TAG = "auto_mgr";

// The list of automations is g_automations in main/features.c.
#define AUTOMATION_COUNT ((int)g_automation_count)

#define AM_MAX_AUTOMATIONS  16

static bool automation_takes(const automation_t *au, uint8_t opcode)
{
    for (int i = 0; i < au->opcode_count; i++) {
        if (au->opcodes[i] == opcode) return true;
    }
    return false;
}

bool automation_manager_takes(uint8_t opcode)
{
    for (int a = 0; a < AUTOMATION_COUNT; a++) {
        if (automation_takes(g_automations[a], opcode)) return true;
    }
    return false;
}

static void tick_cb(void *arg)
{
    automation_t *au = (automation_t *)arg;
    if (au->on_tick) {
        au->on_tick(au);
    }
}

esp_err_t automation_manager_init(void)
{
    if (CAN_LISTEN_ONLY) {
        ESP_LOGW(TAG, "listen-only build: automations disabled");
        return ESP_OK;
    }

    if (AUTOMATION_COUNT > AM_MAX_AUTOMATIONS) {
        ESP_LOGE(TAG, "too many automations (%d > %d)",
                 AUTOMATION_COUNT, AM_MAX_AUTOMATIONS);
        return ESP_ERR_NO_MEM;
    }

    for (int a = 0; a < AUTOMATION_COUNT; a++) {
        automation_t *au = g_automations[a];

        if (au->init) {
            au->init(au);
        }

        if (au->tick_period_ms > 0 && au->on_tick) {
            const esp_timer_create_args_t args = {
                .callback = tick_cb,
                .arg = au,
                .name = au->name,
                .dispatch_method = ESP_TIMER_TASK,
            };
            esp_timer_handle_t timer;
            esp_err_t err = esp_timer_create(&args, &timer);
            if (err == ESP_OK) {
                esp_timer_start_periodic(timer, (uint64_t)au->tick_period_ms * 1000);
            } else {
                ESP_LOGE(TAG, "%s: esp_timer_create failed: %s",
                         au->name, esp_err_to_name(err));
            }
        }

        ESP_LOGI(TAG, "automation '%s' (tick %" PRIu32 "ms)",
                 au->name, au->tick_period_ms);
    }

    // Two automations taking one opcode would both act on it.
    for (int a = 0; a < AUTOMATION_COUNT; a++) {
        for (int i = 0; i < g_automations[a]->opcode_count; i++) {
            for (int b = a + 1; b < AUTOMATION_COUNT; b++) {
                if (automation_takes(g_automations[b], g_automations[a]->opcodes[i])) {
                    ESP_LOGE(TAG, "opcode 0x%02X is taken by %s and %s", g_automations[a]->opcodes[i],
                             g_automations[a]->name, g_automations[b]->name);
                }
            }
        }
    }

    ESP_LOGI(TAG, "initialized %d automations", AUTOMATION_COUNT);
    return ESP_OK;
}

void automation_manager_on_frame(const can_tagged_frame_t *frame)
{
    if (CAN_LISTEN_ONLY) return;
    for (int a = 0; a < AUTOMATION_COUNT; a++) {
        automation_t *au = g_automations[a];
        if (au->on_frame) {
            au->on_frame(au, frame);
        }
    }
}

void automation_manager_config(uint8_t opcode, uint16_t value)
{
    if (CAN_LISTEN_ONLY) return;
    for (int a = 0; a < AUTOMATION_COUNT; a++) {
        automation_t *au = g_automations[a];
        if (au->on_config && automation_takes(au, opcode)) {
            au->on_config(au, opcode, value);
        }
    }
}
