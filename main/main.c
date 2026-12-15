#include "board.h"
#include "led.h"
#include "can_interface.h"
#include "can_manager.h"
#ifdef CONFIG_DASHKIT_USB_STREAM
#include "usb_serial.h"
#endif
#include "can_filter.h"
#include "dbc.h"
#include "automation_manager.h"
#include "vehicle_control.h"
#include "dashkit_status.h"
#include "mcp251xfd.h"
#include "ble_server.h"
#include "ble_stream.h"
#include "can_diag.h"
#include "ble_ota.h"
#include "ble_appchan.h"
#ifdef CONFIG_DASHKIT_WIFI
#include "wifi_ap.h"
#endif
#include "tesla_ble_adapter.h"
#include "tesla_ble_client.h"
#include "tesla_pairing.h"
#include "usb_log.h"

#include "esp_log.h"
#include "esp_app_desc.h"
#include "git_sha.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#if !defined(CONFIG_BT_NIMBLE_NVS_PERSIST) || (CONFIG_BT_NIMBLE_NVS_PERSIST != 1)
#error "CONFIG_BT_NIMBLE_NVS_PERSIST must be enabled (bonds would be RAM-only)"
#endif

#if !defined(CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE) || (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE != 1)
#error "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE must be enabled (a crashing OTA image would brick the device)"
#endif

// Tesla BLE central client relies on the NimBLE central role (connect,
// discovery, write/indicate against the vehicle). No observer: the app
// provisions the car's address over the app channel.
#if defined(CONFIG_DASHKIT_TESLA_BLE) && \
    (!defined(CONFIG_BT_NIMBLE_ROLE_CENTRAL) || (CONFIG_BT_NIMBLE_ROLE_CENTRAL != 1))
#error "CONFIG_DASHKIT_TESLA_BLE requires CONFIG_BT_NIMBLE_ROLE_CENTRAL (set CONFIG_BT_NIMBLE_ROLE_CENTRAL=y)"
#endif

static const char *TAG = "main";

// Commit the running image after it has survived a stable boot window (OTA
// rollback: PENDING_VERIFY -> VALID, so the next reboot does not roll back).
#define MARK_VALID_DELAY_MS  10000

static const char *ota_state_name(const esp_partition_t *p)
{
    esp_ota_img_states_t st;
    if (!p || esp_ota_get_state_partition(p, &st) != ESP_OK) return "none";
    switch (st) {
    case ESP_OTA_IMG_NEW:            return "new";
    case ESP_OTA_IMG_PENDING_VERIFY: return "pending";
    case ESP_OTA_IMG_VALID:          return "valid";
    case ESP_OTA_IMG_INVALID:        return "invalid";
    case ESP_OTA_IMG_ABORTED:        return "aborted";
    default:                         return "undefined";
    }
}

static const char *reset_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "poweron";
    case ESP_RST_EXT:       return "ext";
    case ESP_RST_SW:        return "sw";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    case ESP_RST_USB:       return "usb";
    case ESP_RST_JTAG:      return "jtag";
    case ESP_RST_EFUSE:     return "efuse";
    case ESP_RST_PWR_GLITCH: return "pwr_glitch";
    case ESP_RST_CPU_LOCKUP: return "cpu_lockup";
    default:                return "unknown";
    }
}

// Uptime of the run before this boot. RTC no-init memory keeps it through a panic, a watchdog or a software reset;
// a power loss clears it (the magic no longer matches), so "prev_uptime=lost" means the power went.
#define UPTIME_MAGIC        0xDA5C0DE5u
#define UPTIME_SAVE_MS      10000   // so prev_uptime is at most this much short
static RTC_NOINIT_ATTR uint32_t s_rtc_magic;
static RTC_NOINIT_ATTR uint32_t s_rtc_uptime_s;
static uint32_t s_prev_uptime_s;    // UINT32_MAX: lost
static int64_t  s_boot_us;          // when this run's boot line was first logged

static void uptime_save_cb(void *arg)
{
    (void)arg;
    s_rtc_uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
    static uint8_t ticks;   // once a minute: how much heap is left, and the lowest it has been since boot
    if (++ticks >= 60000 / UPTIME_SAVE_MS) {
        ticks = 0;
        ESP_LOGI(TAG, "heap: free %u KB, lowest %u KB, largest block %u KB",
                 (unsigned)(esp_get_free_heap_size() / 1024), (unsigned)(esp_get_minimum_free_heap_size() / 1024),
                 (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) / 1024));
    }
}

static void uptime_init(void)
{
    s_prev_uptime_s = s_rtc_magic == UPTIME_MAGIC ? s_rtc_uptime_s : UINT32_MAX;
    s_rtc_uptime_s = 0;
    s_rtc_magic = UPTIME_MAGIC;
    const esp_timer_create_args_t args = { .callback = uptime_save_cb, .name = "uptime_save" };
    esp_timer_handle_t t;
    if (esp_timer_create(&args, &t) != ESP_OK || esp_timer_start_periodic(t, UPTIME_SAVE_MS * 1000ULL) != ESP_OK) {
        ESP_LOGE(TAG, "uptime save timer failed");
    }
}

// Which slot runs and in what state, and whether the bootloader went back from an update ("last_invalid"): the
// bootloader's own messages and any panic go to the UART, so this line is what a host on USB sees of an update.
// Logged at boot and again each time a USB reader appears (usb_log_set_banner): at boot nobody reads it yet.
static void log_boot_slots(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *boot = esp_ota_get_boot_partition();
    const esp_partition_t *invalid = esp_ota_get_last_invalid_partition();
    const esp_app_desc_t *app = esp_app_get_description();
    esp_reset_reason_t r = esp_reset_reason();
    char prev[16] = "lost";
    if (s_prev_uptime_s != UINT32_MAX) snprintf(prev, sizeof(prev), "%lus", (unsigned long)s_prev_uptime_s);
    if (!s_boot_us) s_boot_us = esp_timer_get_time();
    ESP_LOGI(TAG, "boot: reset=%d (%s) prev_uptime=%s running=%s state=%s boot=%s last_invalid=%s V=%s %s %s, "
             "%lu ms ago",
             (int)r, reset_name(r), prev, running ? running->label : "?", ota_state_name(running),
             boot ? boot->label : "?", invalid ? invalid->label : "none", app->date, app->time, DASHKIT_GIT_SHA,
             (unsigned long)((esp_timer_get_time() - s_boot_us) / 1000));
}

static void mark_app_valid_cb(void *arg)
{
    (void)arg;
    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mark app valid failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "app confirmed valid (OTA rollback cleared)");
    }
}

#define BLE_BATCH_MAX_FRAMES  28   // 28 x 18 bytes fill a 512-byte MTU
#define BLE_BATCH_TIMEOUT_MS  20   // from a batch's first frame, so no frame waits longer

// Which frames a device gets: the ids in its own CAN filter.
static bool want_frame(const can_tagged_frame_t *f, void *ctx)
{
    const ble_receiver_t *r = ctx;
    // The firmware's diagnostic records go to the primary device, which switched them on.
    if (f->bus_id & CAN_DIAG_BUS_FLAG) return r->primary;
    return can_filter_wants(r->slot, f->bus_id, f->frame.id);
}

// What each device still has to get: the latest frame per id it wants (ble_coalesce_t), per stream slot.
typedef struct {
    uint16_t       conn;   // the connection the waiting frames are for; another one in the slot starts empty
    ble_coalesce_t c;
} stream_queue_t;
static stream_queue_t s_queue[CAN_FILTER_SLOTS];

// Merges the frames of the batch this device wants into its queue, then sends what waits, in packets that fit
// its MTU (NimBLE would truncate a longer notification), for as long as the device has room. A device whose link
// is behind keeps the newest value of each id until it has room, and costs the other devices nothing.
static void send_to(const ble_receiver_t *r, const can_tagged_frame_t *batch, int count, uint8_t *buf, size_t max)
{
    if (r->slot >= CAN_FILTER_SLOTS) return;
    stream_queue_t *q = &s_queue[r->slot];
    if (q->conn != r->conn) {
        q->conn = r->conn;
        q->c.n = 0;
    }
    for (int i = 0; i < count; i++) {
        if (want_frame(&batch[i], (void *)r)) ble_coalesce_put(&q->c, &batch[i]);
    }
    static bool packed[BLE_COALESCE_MAX];
    while (q->c.n && ble_server_can_notify(r)) {   // check first: a packet the device can't take is not built
        size_t len = ble_coalesce_pack(&q->c, packed, buf, max, r->compact);
        if (!len || ble_server_notify_to(r, buf, len) != ESP_OK) return;  // not sent: it stays and is merged into
        ble_coalesce_remove(&q->c, packed);
    }
}

// Frames merged and lost (table full) per slot since the last call, for the minute summary.
void stream_queue_stats(uint8_t slot, uint32_t *merged, uint32_t *overflow)
{
    *merged = *overflow = 0;
    if (slot >= CAN_FILTER_SLOTS) return;
    *merged = s_queue[slot].c.merged;
    *overflow = s_queue[slot].c.overflow;
    s_queue[slot].c.merged = s_queue[slot].c.overflow = 0;
}

// Task that bridges CAN frames to BLE notifications
static void can_to_ble_task(void *arg)
{
    (void)arg;
    static can_tagged_frame_t batch[BLE_BATCH_MAX_FRAMES];
    static uint8_t ble_buf[512];
    static ble_receiver_t rx[CAN_FILTER_SLOTS];

    while (true) {
        if (can_manager_receive(&batch[0], 100) != ESP_OK) {
            continue;
        }
        int count = 1;
        int64_t deadline = esp_timer_get_time() + BLE_BATCH_TIMEOUT_MS * 1000;
        while (count < BLE_BATCH_MAX_FRAMES) {
            int64_t left_us = deadline - esp_timer_get_time();
            if (left_us <= 0 ||
                can_manager_receive(&batch[count], (uint32_t)((left_us + 999) / 1000)) != ESP_OK) {
                break;
            }
            count++;
        }

        // Each device that gets the stream, at its own MTU. The first one rotates each batch, so no device always
        // gets the shared buffers first.
        size_t n = ble_server_receivers(rx, CAN_FILTER_SLOTS);
        static size_t first;
        first = n ? (first + 1) % n : 0;
        for (size_t k = 0; k < n; k++) {
            size_t i = (first + k) % n;
            size_t max = ble_server_payload(rx[i].conn);
            if (max > sizeof(ble_buf)) {
                max = sizeof(ble_buf);
            }
            if (max) {
                send_to(&rx[i], batch, count, ble_buf, max);
            }
        }
    }
}

// Commit this image once it has survived the boot window (OTA rollback).
static void start_mark_valid_timer(void)
{
    const esp_timer_create_args_t mv_args = {
        .callback = mark_app_valid_cb,
        .name = "ota_mark_valid",
    };
    esp_timer_handle_t mv_timer;
    ESP_ERROR_CHECK(esp_timer_create(&mv_args, &mv_timer));
    ESP_ERROR_CHECK(esp_timer_start_once(mv_timer, MARK_VALID_DELAY_MS * 1000ULL));
}

void app_main(void)
{
    // Initialize NVS (required for BLE)
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Erases the bond store: a bonded phone then hits the iOS stale-bond wall
        // and can't re-pair to this address on its own. Loud on purpose.
        ESP_LOGE(TAG, "NVS re-init (%s): erasing — all bonds will be lost",
                 esp_err_to_name(err));
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    // First, so the log on USB has the whole boot
    usb_log_init();
    uptime_init();
    ESP_LOGI(TAG, "DashKit firmware starting... (reset reason=%d)",
             (int)esp_reset_reason());
    log_boot_slots();
    usb_log_set_banner(log_boot_slots);

    ESP_ERROR_CHECK(led_init());
    led_set_color(LED_COLOR_BLUE);

    ESP_ERROR_CHECK(can_manager_init());

    ESP_ERROR_CHECK(can_filter_init());

    dbc_init();

    ESP_ERROR_CHECK(automation_manager_init());
    dashkit_status_init();

    ESP_ERROR_CHECK(vehicle_control_init());

    // CAN interface 0 (MCP2518FD)
    mcp251xfd_config_t can0_cfg = {
        .spi_host     = CAN0_SPI_HOST,
        .pin_mosi     = CAN0_PIN_MOSI,
        .pin_sclk     = CAN0_PIN_SCLK,
        .pin_miso     = CAN0_PIN_MISO,
        .pin_cs       = CAN0_PIN_CS,
        .pin_int      = CAN0_PIN_INT,
        .spi_clock_hz = CAN0_SPI_CLOCK_HZ,
        .osc_freq_hz  = CAN0_OSC_FREQ_HZ,
        .bitrate      = CAN_NOMINAL_BITRATE,
        .bitrate_data = 0,
        .bus_id       = 0,
    };
    can_interface_t *can0 = mcp251xfd_create(&can0_cfg);
    if (!can0) {
        ESP_LOGE(TAG, "Failed to create CAN0 interface");
        led_set_color(LED_COLOR_RED);
        return;
    }
    ESP_ERROR_CHECK(can_manager_add_interface(can0));

    // CAN interface 1 (MCP2518FD, shares SPI2 bus with CAN0)
    mcp251xfd_config_t can1_cfg = {
        .spi_host     = CAN1_SPI_HOST,
        .pin_mosi     = CAN1_PIN_MOSI,
        .pin_sclk     = CAN1_PIN_SCLK,
        .pin_miso     = CAN1_PIN_MISO,
        .pin_cs       = CAN1_PIN_CS,
        .pin_int      = CAN1_PIN_INT,
        .spi_clock_hz = CAN1_SPI_CLOCK_HZ,
        .osc_freq_hz  = CAN1_OSC_FREQ_HZ,
        .bitrate      = CAN_NOMINAL_BITRATE,
        .bitrate_data = 0,
        .bus_id       = 1,
    };
    can_interface_t *can1 = mcp251xfd_create(&can1_cfg);
    if (!can1) {
        ESP_LOGE(TAG, "Failed to create CAN1 interface");
        led_set_color(LED_COLOR_RED);
        return;
    }
    ESP_ERROR_CHECK(can_manager_add_interface(can1));

    // Start CAN
    err = can_manager_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CAN manager start failed");
        led_set_color(LED_COLOR_RED);
        return;
    }

#ifdef CONFIG_DASHKIT_WIFI
    // WiFi and BLE don't fit in RAM together: this boot runs one or the other.
    if (wifi_ap_boot_mode()) {
        ESP_LOGW(TAG, "WiFi mode: BLE is off until no WiFi client has been connected for %d min",
                 WIFI_AP_IDLE_TIMEOUT_MIN);
        ESP_ERROR_CHECK(wifi_ap_run());
        start_mark_valid_timer();
        led_set_color(LED_COLOR_GREEN);
        return;
    }
#endif

    // BLE
    ESP_ERROR_CHECK(ble_server_init());
    ESP_ERROR_CHECK(ble_ota_init());
    ESP_ERROR_CHECK(ble_appchan_init());
    ESP_ERROR_CHECK(ble_server_start());

#if defined(CONFIG_DASHKIT_TESLA_BLE)
    // Boot canary for the Tesla link: role state must be visible and a missing
    // key/link must not be silent. The app provisions the car (opcode 0x04)
    // and starts enrollment (0x01); until then the firmware only reports
    // "never enrolled".
    ESP_LOGI(TAG, "Tesla BLE: enabled (central=%d). Persistent VCSEC status "
                  "poll; enrollment is provisioned + started from the app.",
             CONFIG_BT_NIMBLE_ROLE_CENTRAL);
    ESP_ERROR_CHECK(tesla_pairing_init());
    ESP_ERROR_CHECK(tesla_ble_client_init());
#endif

#ifdef CONFIG_DASHKIT_WIFI
    ESP_ERROR_CHECK(wifi_ap_init());
#endif

    // Bridge task: CAN -> BLE
    xTaskCreatePinnedToCore(can_to_ble_task, "can2ble", 8192, NULL, 5, NULL, 0);

    ESP_LOGI(TAG, "DashKit firmware ready");

    start_mark_valid_timer();

    led_set_color(LED_COLOR_GREEN);
}
