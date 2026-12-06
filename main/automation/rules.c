// Runs the rule rows in main/features.c (see feature_rule_t), and keeps the
// saved settings behind feature_setting_get/set.

#include "automation.h"
#include "feature_rows.h"
#include "dbc.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include <stdio.h>

static const char *TAG = "rules";

#define MAX_RULES      16
#define TICK_MS        2      // ours goes out within 2 ms after the car's frame
#define FRESH_MIN_MS   200    // a condition's message must be newer than 2 periods, at least this
#define NVS_NS         "features"

// ---- Saved settings ----
static void key(uint8_t opcode, char out[4])
{
    snprintf(out, 4, "%02x", opcode);
}

uint16_t feature_setting_get(uint8_t opcode, uint16_t fallback)
{
    nvs_handle_t nvs;
    uint16_t v = fallback;
    char k[4];
    key(opcode, k);
    if (nvs_open(NVS_NS, NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_u16(nvs, k, &v);
        nvs_close(nvs);
    }
    return v;
}

void feature_setting_set(uint8_t opcode, uint16_t value)
{
    nvs_handle_t nvs;
    char k[4];
    key(opcode, k);
    if (nvs_open(NVS_NS, NVS_READWRITE, &nvs) != ESP_OK) return;
    if (nvs_set_u16(nvs, k, value) == ESP_OK) nvs_commit(nvs);
    nvs_close(nvs);
}

// ---- Rules ----
typedef struct {
    bool    on;        // the app setting
    bool    was_true;  // `when` on the last tick
    int     left;      // frames still to send
    int64_t next_us;   // not before this
} rule_state_t;

static rule_state_t s_rules[MAX_RULES];
static uint8_t      s_opcodes[MAX_RULES];

static int rule_count(void)
{
    return g_feature_rule_count < MAX_RULES ? (int)g_feature_rule_count : MAX_RULES;
}

static uint32_t period_ms(const char *msg)
{
    dbc_msg_t m = dbc_msg(msg);
    return m < 0 ? 0 : g_dbc_messages[m].period_ms;
}

static uint8_t bus_of(const char *msg)
{
    dbc_msg_t m = dbc_msg(msg);
    return m < 0 ? 0 : g_dbc_messages[m].default_bus;
}

static bool cond_true(const feature_cond_t *c)
{
    uint32_t fresh = 2 * period_ms(c->msg);
    if (fresh < FRESH_MIN_MS) fresh = FRESH_MIN_MS;
    double v;
    if (!can_msg_fresh(c->msg, fresh) || can_get(bus_of(c->msg), c->msg, c->sig, &v, false) != ESP_OK) {
        return false;
    }
    switch (c->op) {
    case '=': return v == c->value;
    case '!': return v != c->value;
    case '>': return v > c->value;
    case '<': return v < c->value;
    default:  return false;
    }
}

static bool when_true(const feature_rule_t *r)
{
    for (int i = 0; i < RULE_MAX_CONDS && r->when[i].msg; i++) {
        if (!cond_true(&r->when[i])) return false;
    }
    return true;
}

static void rules_init(automation_t *self)
{
    for (int i = 0; i < rule_count(); i++) {
        const feature_rule_t *r = &g_feature_rules[i];
        s_opcodes[i] = r->opcode;
        s_rules[i] = (rule_state_t){ .on = feature_setting_get(r->opcode, 0) != 0 };
        if (dbc_msg(r->msg) < 0) ESP_LOGE(TAG, "%s: no DBC table for %s (regenerate with tools/gen_dbc.py)", r->name, r->msg);
        ESP_LOGI(TAG, "%s (%s)", r->name, s_rules[i].on ? "on" : "off");
    }
    if (g_feature_rule_count > MAX_RULES) {
        ESP_LOGE(TAG, "too many rules (%u > %d)", (unsigned)g_feature_rule_count, MAX_RULES);
    }
    self->opcodes = s_opcodes;
    self->opcode_count = (uint8_t)rule_count();
    if (rule_count() == 0) self->tick_period_ms = 0;   // nothing to run
}

static void rules_tick(automation_t *self)
{
    (void)self;
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < rule_count(); i++) {
        const feature_rule_t *r = &g_feature_rules[i];
        rule_state_t *st = &s_rules[i];
        if (!st->on) continue;
        bool t = when_true(r);
        if (t && !st->was_true) {
            st->left = r->repeat ? r->repeat : 1;
            st->next_us = now;
        }
        st->was_true = t;
        if (!t) st->left = 0;
        if (st->left == 0 || now < st->next_us || !can_msg_clear(r->msg)) continue;

        // Continue the car's counter, and keep the other signals of its live frame.
        uint8_t bus = bus_of(r->msg);
        dbc_counter_seed_from_bus(bus, r->msg);
        esp_err_t err = can_send_live(bus, r->msg, r->sig, r->value, false);
        st->left--;
        uint32_t p = period_ms(r->msg);
        st->next_us = now + (int64_t)(p ? p : 100) * 1000;   // after the car's next frame
        ESP_LOGI(TAG, "%s: %s.%s = %g (%s)", r->name, r->msg, r->sig, r->value, esp_err_to_name(err));
    }
}

static void rules_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    for (int i = 0; i < rule_count(); i++) {
        if (g_feature_rules[i].opcode != opcode) continue;
        s_rules[i].on = value != 0;
        s_rules[i].left = 0;
        feature_setting_set(opcode, value != 0);
        ESP_LOGW(TAG, "%s %s", g_feature_rules[i].name, value ? "on" : "off");
    }
}

automation_t rules_automation = {
    .name           = "rules",
    .tick_period_ms = TICK_MS,
    .init           = rules_init,
    .on_tick        = rules_tick,
    .on_config      = rules_on_config,
};
