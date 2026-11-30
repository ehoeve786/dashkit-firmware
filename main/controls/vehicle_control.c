#include "vehicle_control.h"
#include "feature_rows.h"
#include "dbc.h"
#include "automation_manager.h"
#include "ble_server.h"

#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "veh_ctrl";

#define VC_BUS  1

#define VC_BURST_REPEATS   10
#define VC_BURST_GAP_MS    20

#define VC_RMW_GAP_MS        20
#define VC_RMW_RELEASE_REPS   5

#define HOLD_TICK_MS        2   // check every 2 ms, so ours goes out within 2 ms after the car's frame

#define GEAR_BUS      0
#define GEAR_REVERSE  2
#define GEAR_NEUTRAL  3
#define GEAR_DRIVE    4
#define EPB_PARK      3   // EPB{L,R}_unitStatus

// Door unlatch: VCSEC held OPEN for 8 consecutive 100 ms frames in captures,
// but it keeps sending its own all-zero 0x1F9 while we inject. Phase-lock to
// the car: send ours right after each of its frames (so its NONE is overwritten
// within ~1 ms) plus a 20 ms fill, for the same ~800 ms hold. Measured on a
// 2023 Model Y; a plain 20 ms burst also worked but less consistently.
// Reason RKE = remote keyless entry (what the Tesla app's request carries).
#define UNLATCH_FILL_MS     20
#define UNLATCH_HOLD_MS     800
#define CLOSURE_OPEN        3
#define REASON_RKE          1

typedef struct {
    uint8_t  opcode;
    uint16_t value;
} vc_request_t;

static QueueHandle_t s_queue = NULL;
static SemaphoreHandle_t s_unlatch_sem = NULL;   // given on each car 0x1F9 while unlatching
static volatile uint32_t s_unlatch_id = 0;      // 0 = no unlatch in progress

// State of each row in g_feature_holds.
#define MAX_HOLDS 8
typedef struct {
    can_follow_t follow;
    volatile int target;    // -1 = idle
    volatile int baseline;  // car's value when the hold started, -1 = unknown
} hold_state_t;
static hold_state_t s_holds[MAX_HOLDS];

// Config opcodes are not CAN frames: they route to an automation's on_config.
static bool is_config_opcode(uint8_t opcode)
{
    return opcode == VC_CMD_BATTERY_PREHEAT ||
           opcode == VC_CMD_MULTI_FINGER_ACTION ||
           opcode == VC_CMD_WIPER_OFF_ENABLE ||
           opcode == VC_CMD_TOUCH_AUTO_HIGH_BEAM_ENABLE ||
           opcode == VC_CMD_CLIMATE_KEEP_ENABLE ||
           opcode == VC_CMD_CLIMATE_KEEP_DURATION ||
           opcode == VC_CMD_SPORT_KICKDOWN_ENABLE ||
           opcode == VC_CMD_SPORT_KICKDOWN_THRESHOLD ||
           opcode == VC_CMD_AC_SWING_TOGGLE ||
           opcode == VC_CMD_AC_SWING_SIDE ||
           opcode == VC_CMD_AC_SWING_INTENSITY ||
           opcode == VC_CMD_SIGNAL_OFF_ENABLE;
}

static const feature_command_t *find_command(uint8_t opcode)
{
    for (size_t i = 0; i < g_feature_command_count; i++) {
        if (g_feature_commands[i].opcode == opcode) {
            return &g_feature_commands[i];
        }
    }
    return NULL;
}

static int find_hold(uint8_t opcode)
{
    for (size_t i = 0; i < g_feature_hold_count && i < MAX_HOLDS; i++) {
        if (g_feature_holds[i].opcode == opcode) {
            return (int)i;
        }
    }
    return -1;
}

// Wait while the car's next frame of `msg` is due, so ours doesn't overlap it.
static void wait_clear(const char *msg)
{
    while (!can_msg_clear(msg)) {
        vTaskDelay(1);
    }
}

// On the car's live frame, so its other signals keep their values (zeroed until one is seen).
static void send_burst(const feature_command_t *cmd, uint16_t value)
{
    ESP_LOGI(TAG, "cmd 0x%02X -> %s.%s = %u", cmd->opcode, cmd->msg, cmd->sig, value);
    for (int i = 0; i < VC_BURST_REPEATS; i++) {
        wait_clear(cmd->msg);
        if (can_send_live(VC_BUS, cmd->msg, cmd->sig, value, false) == ESP_ERR_NOT_FOUND) {
            can_send(VC_BUS, cmd->msg, cmd->sig, value, false);
        }
        vTaskDelay(pdMS_TO_TICKS(VC_BURST_GAP_MS));
    }
}

// Hold the asserted value on the car's live frame for ~hold_ms (read-modify-
// write, so unrelated bits in the frame are preserved), then drive it back to 0.
// With no live frame seen yet (quiet bus), fall back to from-scratch frames.
static void send_rmw_pulse(const feature_command_t *cmd, uint16_t value)
{
    int hold_reps = cmd->hold_ms / VC_RMW_GAP_MS;
    if (hold_reps < 1) {
        hold_reps = 1;
    }

    can_frame_t probe;
    bool live = (can_frame_live(VC_BUS, cmd->msg, &probe) == ESP_OK);
    if (!live) {
        ESP_LOGW(TAG, "%s: no live %s frame, sending from scratch",
                 cmd->sig, cmd->msg);
    }

    for (int i = 0; i < hold_reps; i++) {
        wait_clear(cmd->msg);
        esp_err_t err = live ? can_send_live(VC_BUS, cmd->msg, cmd->sig, value, false)
                             : can_send(VC_BUS, cmd->msg, cmd->sig, value, false);
        if (err != ESP_OK) return;
        vTaskDelay(pdMS_TO_TICKS(VC_RMW_GAP_MS));
    }
    for (int i = 0; i < VC_RMW_RELEASE_REPS; i++) {
        wait_clear(cmd->msg);
        esp_err_t err = live ? can_send_live(VC_BUS, cmd->msg, cmd->sig, 0, false)
                             : can_send(VC_BUS, cmd->msg, cmd->sig, 0, false);
        if (err != ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(VC_RMW_GAP_MS));
    }
    ESP_LOGI(TAG, "%s.%s pulse (val=%u, held %ums, released, live=%d)",
             cmd->msg, cmd->sig, value, cmd->hold_ms, live);
}

// A press stops a running hold, else starts one at the row's pick().
static void hold_toggle(int h)
{
    const feature_hold_t *row = &g_feature_holds[h];
    hold_state_t *st = &s_holds[h];
    if (st->target >= 0) {
        ESP_LOGI(TAG, "%s: stop (was %d)", row->name, st->target);
        st->target = -1;
        return;
    }
    if (row->keep && !row->keep()) {
        ESP_LOGI(TAG, "%s: not now, ignoring", row->name);
        return;
    }
    double cur;
    int car = can_get(VC_BUS, row->msg, row->sig, &cur, false) == ESP_OK ? (int)cur : -1;
    int target = row->pick(car);
    if (target < 0 || target == car) {
        ESP_LOGW(TAG, "%s: nothing to hold (car %d)", row->name, car);
        return;
    }
    st->baseline = car;   // -1: taken from the first frame seen
    st->follow = (can_follow_t){ 0 };
    st->target = target;
    ESP_LOGI(TAG, "%s: car %d, hold %d", row->name, car, target);
}

// DI_systemStatus and DI_speed arrive at 50-100 Hz while the drive inverter is
// awake; older than this, the cached gear/speed no longer describes the car.
#define DI_FRESH_MS 500

// Pop one door latch. Builds a zero frame (never the car's live bytes, which
// may carry other requests), sets that door's ClosureRequest + RequestReason
// and repeats at the car's own cadence; the car's zero frames act as release.
static void door_unlatch(uint16_t door)
{
    static const char *const kClosure[4] = {
        "VCSEC_frontLeftClosureRequest", "VCSEC_frontRightClosureRequest",
        "VCSEC_rearLeftClosureRequest",  "VCSEC_rearRightClosureRequest" };
    static const char *const kReason[4] = {
        "VCSEC_frontLeftRequestReason", "VCSEC_frontRightRequestReason",
        "VCSEC_rearLeftRequestReason",  "VCSEC_rearRightRequestReason" };
    if (door > 3) return;
    // With live DI data: refuse in R/N/D or when moving (not "must be P": a
    // parked car's DI goes to standby and stops reporting P). Without fresh DI
    // frames (DI asleep, DashKit restarted while it sleeps, or the chassis bus
    // gone quiet), fail closed unless both parking-brake calipers report PARK.
    double g = -1, kph = -1, l = -1, r = -1;
    bool di = can_msg_fresh("DI_systemStatus", DI_FRESH_MS)
           && can_msg_fresh("DI_speed", DI_FRESH_MS)
           && can_get(GEAR_BUS, "DI_systemStatus", "DI_gear", &g, false) == ESP_OK
           && can_get(GEAR_BUS, "DI_speed", "DI_vehicleSpeed", &kph, true) == ESP_OK;
    bool refuse = di ? ((int)g == GEAR_REVERSE || (int)g == GEAR_NEUTRAL || (int)g == GEAR_DRIVE || kph > 0.5)
                     : !(can_get(VC_BUS, "EPBL_internalStatus", "EPBL_unitStatus", &l, false) == ESP_OK
                         && can_get(VC_BUS, "EPBR_internalStatus", "EPBR_unitStatus", &r, false) == ESP_OK
                         && (int)l == EPB_PARK && (int)r == EPB_PARK);
    if (refuse) {
        ESP_LOGW(TAG, "door unlatch %u ignored: gear %d, %.1f kph, EPB %d/%d", door, (int)g, kph, (int)l, (int)r);
        return;
    }
    dbc_msg_t m = dbc_msg("VCSEC_requests");
    dbc_sig_t sc = dbc_sig(m, kClosure[door]), sr = dbc_sig(m, kReason[door]);
    if (sc < 0 || sr < 0) return;
    can_frame_t f;
    if (can_frame_init("VCSEC_requests", &f) != ESP_OK) return;
    dbc_pack(f.data, sc, CLOSURE_OPEN);
    dbc_pack(f.data, sr, REASON_RKE);
    ESP_LOGI(TAG, "door unlatch %u", door);
    xSemaphoreTake(s_unlatch_sem, 0);   // drop a stale give
    s_unlatch_id = f.id;
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(UNLATCH_HOLD_MS);
    while ((int32_t)(end - xTaskGetTickCount()) > 0) {
        // Not while the car's next frame is due. A full TX FIFO (busy bus) just
        // costs one frame; keep the hold going.
        if (can_msg_clear("VCSEC_requests")) {
            can_frame_send(VC_BUS, "VCSEC_requests", &f);
        }
        xSemaphoreTake(s_unlatch_sem, pdMS_TO_TICKS(UNLATCH_FILL_MS));
    }
    s_unlatch_id = 0;
}

void vehicle_control_on_frame(const can_tagged_frame_t *frame)
{
    if (s_unlatch_id && frame->bus_id == VC_BUS && frame->frame.id == s_unlatch_id) {
        xSemaphoreGive(s_unlatch_sem);
    }
}

// True when the driver changed the signal on the screen since the hold started.
static bool hold_overridden(const feature_hold_t *row, hold_state_t *st)
{
    double cur;
    if (can_get(VC_BUS, row->msg, row->sig, &cur, false) != ESP_OK) {
        return false;
    }
    int v = (int)cur;
    if (st->baseline < 0) {
        st->baseline = v;
        return false;
    }
    return v != st->baseline;
}

static void hold_step(int h)
{
    const feature_hold_t *row = &g_feature_holds[h];
    hold_state_t *st = &s_holds[h];
    int target = st->target;
    if (target < 0) return;
    if (row->keep && !row->keep()) {
        ESP_LOGI(TAG, "%s: condition ended, stop", row->name);
        st->target = -1;
        return;
    }
    if (!can_follow_due(row->msg, &st->follow)) return;
    if (hold_overridden(row, st)) {
        ESP_LOGI(TAG, "%s: changed on the car from %d, stop", row->name, st->baseline);
        st->target = -1;
        return;
    }
    can_send_live(VC_BUS, row->msg, row->sig, target, false);
}

static void hold_task(void *arg)
{
    (void)arg;
    while (true) {
        for (size_t h = 0; h < g_feature_hold_count && h < MAX_HOLDS; h++) {
            hold_step((int)h);
        }
        vTaskDelay(pdMS_TO_TICKS(HOLD_TICK_MS));
    }
}

static void vehicle_control_task(void *arg)
{
    (void)arg;
    vc_request_t req;
    while (true) {
        if (xQueueReceive(s_queue, &req, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (req.opcode == VC_CMD_ENTER_PAIRING) {
            ble_server_enter_pairing_mode();
            continue;
        }
        int h = find_hold(req.opcode);
        if (h >= 0) {
            hold_toggle(h);
            continue;
        }
        if (req.opcode == VC_CMD_DOOR_UNLATCH) {
            door_unlatch(req.value);
            continue;
        }
        if (req.opcode == VC_CMD_REBOOT) {
            ESP_LOGW(TAG, "reboot requested, restarting");
            vTaskDelay(pdMS_TO_TICKS(200));  // let the BLE write ack flush
            esp_restart();
        }
        if (is_config_opcode(req.opcode)) {
            automation_manager_config(req.opcode, req.value);
            continue;
        }
        const feature_command_t *cmd = find_command(req.opcode);
        if (!cmd) {
            ESP_LOGW(TAG, "unknown opcode 0x%02X", req.opcode);
            continue;
        }
        if (cmd->hold_ms) {
            send_rmw_pulse(cmd, req.value);
        } else {
            send_burst(cmd, req.value);
        }
    }
}

// Two rows with one opcode: only the first would ever run.
static bool opcodes_unique(void)
{
    bool ok = true;
    for (size_t i = 0; i < g_feature_command_count + g_feature_hold_count; i++) {
        uint8_t a = i < g_feature_command_count ? g_feature_commands[i].opcode
                                                : g_feature_holds[i - g_feature_command_count].opcode;
        if (is_config_opcode(a)) {
            ESP_LOGE(TAG, "opcode 0x%02X in features.c is also an automation setting", a);
            ok = false;
        }
        for (size_t j = i + 1; j < g_feature_command_count + g_feature_hold_count; j++) {
            uint8_t b = j < g_feature_command_count ? g_feature_commands[j].opcode
                                                    : g_feature_holds[j - g_feature_command_count].opcode;
            if (a == b) {
                ESP_LOGE(TAG, "opcode 0x%02X is in features.c twice", a);
                ok = false;
            }
        }
    }
    return ok;
}

esp_err_t vehicle_control_init(void)
{
    if (g_feature_hold_count > MAX_HOLDS) {
        ESP_LOGE(TAG, "too many holds in features.c (%u > %d)", (unsigned)g_feature_hold_count, MAX_HOLDS);
    }
    opcodes_unique();
    for (int h = 0; h < MAX_HOLDS; h++) {
        s_holds[h].target = -1;
        s_holds[h].baseline = -1;
    }
    s_queue = xQueueCreate(8, sizeof(vc_request_t));
    s_unlatch_sem = xSemaphoreCreateBinary();
    if (!s_queue || !s_unlatch_sem) {
        return ESP_ERR_NO_MEM;
    }
    xTaskCreatePinnedToCore(vehicle_control_task, "veh_ctrl", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(hold_task, "vc_hold", 4096, NULL, 5, NULL, 0);
    if (CAN_LISTEN_ONLY) {
        ESP_LOGW(TAG, "listen-only build: vehicle controls disabled");
        return ESP_OK;
    }
    ESP_LOGI(TAG, "vehicle control initialized (%u commands, %u holds)",
             (unsigned)g_feature_command_count, (unsigned)g_feature_hold_count);
    return ESP_OK;
}

esp_err_t vehicle_control_submit(uint8_t opcode, uint16_t value)
{
    if (!s_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    // Listen-only: only device management gets through; the rest is accepted and dropped.
    if (CAN_LISTEN_ONLY && opcode != VC_CMD_ENTER_PAIRING && opcode != VC_CMD_REBOOT) {
        return ESP_OK;
    }
    if (opcode != VC_CMD_ENTER_PAIRING &&
        opcode != VC_CMD_REBOOT &&
        opcode != VC_CMD_DOOR_UNLATCH &&
        !is_config_opcode(opcode) &&
        !find_command(opcode) &&
        find_hold(opcode) < 0) {
        ESP_LOGW(TAG, "reject unknown opcode 0x%02X", opcode);
        return ESP_ERR_INVALID_ARG;
    }
    vc_request_t req = { .opcode = opcode, .value = value };
    if (xQueueSend(s_queue, &req, 0) != pdTRUE) {
        ESP_LOGW(TAG, "queue full, dropping cmd 0x%02X", opcode);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
