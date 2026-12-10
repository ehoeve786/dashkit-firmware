#include "usb_link.h"
#include "can_manager.h"
#include "can_diag.h"
#include "can_filter.h"
#include "host_tx.h"
#include "mcp251xfd.h"
#include "firmware_update.h"
#include "dashkit_status.h"
#include "usb_log.h"
#include "board.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "git_sha.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/idf_additions.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "usb_link";

// USB serial link with the comma 3X (USB-Serial-JTAG driver, not the log console: its no-driver path can wedge
// for good when the host drops mid-line). Writes never block; a line that doesn't fit is dropped whole.
//  out: "A,<bus>,<id>,<hex>" (id: 3 hex digits, 8 if extended), batched; while the C3X is not up, the app's get
//       ",<µs since boot, 8 hex digits>" added: when the frame came off the bus.
//       - always: the chassis-bus (0) frames the C3X can't see: DAS_lanes 0x239, DAS_carLog 0x5D9,
//         DAS_autopilotDebug 0x247, UI_gpsVehicleSpeed 0x2F8, APP_frontParkAssistData 0x34B (~35 frames/s);
//       - while the app takes a whole bus ("Log every frame") and the C3X is up, or the C3X sends "L,1" (CANLens is
//         recording): every frame of bus 0 (the C3X records it). Never bus 1 to the C3X: its panda is on that bus and
//         dashkitd drops "A,1" lines. BLE still gets the ids the app asked for by id.
//       Once a second while the C3X is up: "S,<queue drops>,<write drops>" (totals since boot).
//       The CAN RX path only queues (never blocks; dropped if the queue is full).
//  in:  "C,<bus>,<id>,<hex>" frames for the app only (never sent on CAN): bus 1 id 0x7F0 = openpilot state
//       (COMMA_status), bus 2 = the C3X's party bus, bus 3 = its Autopilot side. Anything else, or a line that isn't
//       exactly one frame (a write cut short on the C3X), is dropped. While statuses come, DASHKIT_status has
//       DASHKIT_STATUS_COMMA set; none for 2 s (C3X off or unplugged) clears it, and whole buses go back to BLE.
//
// The same port serves the CanPilot app on a phone, plugged in instead of the C3X (its transmit lines can also
// come over BLE, see usb_link_host_line; then the C3X stays on this port and sees none of the "H" and "D" lines):
//  in:  "L,1" once a second: send every frame of both buses ("L,0", or 2 s without it: stop).
//       "X,1" once a second and "T,<bus>,<id>,<hex>": transmit a frame on CAN, under the rules in host_tx.h.
//  out: the "A" lines; "D,<bus>,<id>,<hex>" for the diagnostic records of can_diag.h (bus error counters among
//       them), which are switched on while the app is there; and once a second
//       "H,<armed>,<sent>,<refused>,<expired>,<queue drops>,<write drops>". To the comma 3X and the app: "E,<bus>,<id>,<hex>"
//       for each frame the DashKit sent (its controllers don't hear their own), and once a second the metrics
//       ("M,<cpu0 %>,<cpu1 %>,<bus0 load %>,<bus1 load %>,<bus0 fps>,<bus1 fps>,<bus0 FIFO overflows>,<bus1 FIFO
//       overflows>,<capture queue drops>,<USB write drops>,0,0,<free heap KB>": the totals since boot; the zeros were Wi-Fi's) and the build ("V,<date> <time> <short commit>"), with the
//       firmware log as "G"/"g" lines (usb_log.c).
#define SENT_BUS_FLAG 0x20   // c3x_frame_t.bus: a frame the DashKit sent
#define COMMA_ID 0x7F0
typedef struct { uint32_t id, time; uint8_t bus, dlc, ext, data[8]; } c3x_frame_t;
static QueueHandle_t    s_c3x_q = NULL;
static volatile bool    s_c3x_up;
static volatile bool    s_c3x_all[2];  // C3X up and a device asked for this whole bus
static volatile uint32_t s_c3x_qdrop, s_c3x_wdrop;
static volatile bool    s_host_all;    // the CanPilot app asked for every frame
static volatile bool    s_host_up;     // it is there: streaming or armed to transmit
static volatile bool    s_host_usb;    // it is on the USB port: the "H" and "D" lines go there
static volatile uint32_t s_bus_frames[2], s_bus_bits[2];  // for the metrics: frames and their bits on the wire
static volatile bool    s_host_armed;
typedef struct { char text[32]; } host_line_t;
static QueueHandle_t    s_host_line_q; // transmit lines from BLE, for the lanes task
static volatile uint8_t s_bus_err[2][3];   // TEC, REC, flags of the last CAN_DIAG_ID_BUS_ERR record
static volatile bool    s_bus_err_seen[2];
static int metrics_now(char *out, size_t size);

static bool c3x_line(const char *in)
{
    unsigned bus;
    unsigned long id;
    can_tagged_frame_t t = { 0 };
    if (!host_frame_parse(in, 'C', &bus, &id, &t.frame) || id > 0x7FF ||
        !((bus == 1 && id == COMMA_ID) || bus == 2 || bus == 3)) return false;
    t.bus_id = bus;
    can_manager_inject(&t);
    return bus == 1;
}

static int a_line(char *o, const c3x_frame_t *f)
{
    static const char hx[] = "0123456789abcdef";
    char *p = o;
    *p++ = f->bus & CAN_DIAG_BUS_FLAG ? 'D' : f->bus & SENT_BUS_FLAG ? 'E' : 'A'; *p++ = ','; *p++ = '0' + (f->bus & 0x0F); *p++ = ',';
    int nd = f->ext ? 8 : 3;
    for (int i = nd - 1; i >= 0; i--) p[i] = hx[(f->id >> (4 * (nd - 1 - i))) & 15];
    p += nd;
    *p++ = ',';
    for (int i = 0; i < f->dlc; i++) { *p++ = hx[f->data[i] >> 4]; *p++ = hx[f->data[i] & 15]; }
    // The app's frames carry the time they came off the bus (µs since boot, 32 bits, hex), so network delays
    // don't move them. Not while the C3X is up: its reader takes exactly the fields above.
    if (!(f->bus & CAN_DIAG_BUS_FLAG) && !s_c3x_up) {
        *p++ = ',';
        for (int i = 7; i >= 0; i--) *p++ = hx[(f->time >> (4 * i)) & 15];
    }
    *p++ = '\n';
    return p - o;
}

/*
 * The USB driver keeps 1 KB and loses what comes past it (and flash writes stall the reader), so the app sends the
 * image USB_CHUNK bytes at a time, each after a "K" line: one before the first read, then one per chunk taken.
 */
#define USB_CHUNK 512
static int s_usb_taken;

static int usb_read(char *buf, int max)
{
    if (s_usb_taken >= USB_CHUNK) { usb_serial_jtag_write_bytes("K\n", 2, pdMS_TO_TICKS(500)); s_usb_taken = 0; }
    if (max > USB_CHUNK - s_usb_taken) max = USB_CHUNK - s_usb_taken;
    int r = usb_serial_jtag_read_bytes(buf, max, pdMS_TO_TICKS(10000));
    if (r > 0) s_usb_taken += r;
    return r;
}

typedef struct {
    unsigned long size;
    const char *why;
    TaskHandle_t waiter;
} usb_update_job_t;

// The update runs in its own task: checking the image (esp_ota_end) needs more stack than lanes' 3 KB, and lanes
// would otherwise need that much for its whole life.
#define USB_UPDATE_STACK 8192

static void usb_update_task(void *arg)
{
    usb_update_job_t *job = arg;
    job->why = firmware_update(job->size, usb_read);
    ESP_LOGI(TAG, "USB update: %u bytes of stack to spare", (unsigned)uxTaskGetStackHighWaterMark(NULL));
    xTaskNotifyGive(job->waiter);
    vTaskDelete(NULL);
}

/** "O,<size>" on USB, then the image in chunks (see usb_read): no key, a cable is in reach already. */
static void usb_flash(const char *line)
{
    char answer[64];
    usb_update_job_t job = { .size = 0, .why = "no size", .waiter = xTaskGetCurrentTaskHandle() };
    s_usb_taken = USB_CHUNK;   // the first read asks for the first chunk; bytes after the line are not the image
    if (sscanf(line, "O,%lu", &job.size) == 1) {
        if (xTaskCreate(usb_update_task, "usb_update", USB_UPDATE_STACK, &job, 2, NULL) == pdPASS) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        } else {
            job.why = "no memory for the update";
        }
    }
    const char *why = job.why;
    int n = snprintf(answer, sizeof(answer), why ? "O,error %s\n" : "O,ok\n", why);
    // The answer must reach the host before the restart takes the port away: a longer wait for room in the
    // driver's buffer, and a second for it to drain.
    int sent = usb_serial_jtag_write_bytes(answer, n, pdMS_TO_TICKS(2000));
    ESP_LOGI(TAG, "USB update: %s%s", why ? why : "done, restarting", sent < n ? " (answer not sent)" : "");
    if (!why) { vTaskDelay(pdMS_TO_TICKS(1000)); esp_restart(); }
}

static void lanes_task(void *arg)
{
    static char out[1024];
    c3x_frame_t f;
    char b[48], in[48];
    int il = 0;
    int64_t last_c = 0, last_s = 0, last_a = 0, last_l = 0, last_h = 0, last_u = 0, last_m = 0;
    host_line_t ble_line;
    for (;;) {
        int r;
        while ((r = usb_serial_jtag_read_bytes(b, sizeof(b), 0)) > 0) {
            for (int i = 0; i < r; i++) {
                if (b[i] != '\n') { if (il < (int)sizeof(in) - 1) in[il++] = b[i]; continue; }
                in[il] = 0;
                uint32_t line_ms = (uint32_t)(esp_timer_get_time() / 1000);
                if (il && in[il - 1] == '\r') in[--il] = 0;
                if (in[0] == 'O' && in[1] == ',') { usb_flash(in); il = 0; break; }
                if (!strcmp(in, "L,1")) last_u = last_l = esp_timer_get_time();
                else if (!strcmp(in, "L,0")) last_l = 0;
                else if (host_tx_line(in, line_ms)) last_u = esp_timer_get_time();
                else if (c3x_line(in)) {
                    last_c = esp_timer_get_time();
                    if (!s_c3x_up) dashkit_status_set(DASHKIT_STATUS_COMMA, true);
                    s_c3x_up = true;
                }
                il = 0;
            }
        }
        int64_t now = esp_timer_get_time();
        if (last_c && now - last_c > 2000000) {   // the comma went quiet
            last_c = 0;
            s_c3x_up = false;
            dashkit_status_set(DASHKIT_STATUS_COMMA, false);
        }
        if (now - last_a >= 100000) {  // can_filter_all takes the filter lock: sampled, not per frame
            last_a = now;
            s_host_all = last_l && now - last_l < 2000000;
            // Bus 1 never to the comma: dashkitd keeps only bus 0 ("A,0") and its panda is on bus 1 itself. Half the
            // USB load while CANLens records (both whole buses ≈130 KB/s overflowed the TX buffer). A CanPilot phone
            // on this port (no comma) still gets both.
            s_c3x_all[0] = s_host_all || (s_c3x_up && can_filter_all(0));
            s_c3x_all[1] = !s_c3x_up && s_host_all;
            // The app is there: it also gets the diagnostic records, as "D" lines.
            s_host_armed = host_tx_armed((uint32_t)(now / 1000));
            s_host_usb = last_u && now - last_u < 2000000;
            static bool listener;   // a reader came (back): it gets the boot line it missed
            if (usb_link_listener() != listener && (listener = !listener)) usb_log_banner_again();
            bool up = s_host_all || s_host_armed;
            if (up != s_host_up) can_diag_set(CAN_DIAG_BY_USB, up);
            s_host_up = up;
        }
        while (xQueueReceive(s_host_line_q, &ble_line, 0) == pdTRUE) host_tx_line(ble_line.text, (uint32_t)(now / 1000));
        // Frames the app asked to have transmitted, each at a moment that is safe for it.
        uint8_t tx_bus;
        can_frame_t tx_frame;
        while (host_tx_due((uint32_t)(now / 1000), &tx_bus, &tx_frame)) host_tx_result(can_manager_send(tx_bus, &tx_frame) == ESP_OK);
        int n = 0, lines = 0;
        if (s_c3x_up && now - last_s >= 1000000) {
            last_s = now;
            n = snprintf(out, sizeof(out), "S,%lu,%lu\n", (unsigned long)s_c3x_qdrop, (unsigned long)s_c3x_wdrop);
        }
        if (s_host_usb && now - last_h >= 1000000) {
            last_h = now;
            const host_tx_stats_t *tx = host_tx_stats();
            n += snprintf(out + n, sizeof(out) - n, "H,%d,%lu,%lu,%lu,%lu,%lu\n", host_tx_armed((uint32_t)(now / 1000)), (unsigned long)tx->sent,
                          (unsigned long)tx->refused, (unsigned long)tx->expired, (unsigned long)s_c3x_qdrop, (unsigned long)s_c3x_wdrop);
        }
        if (now - last_m >= 1000000) {   // the metrics, once a second for whoever asks
            last_m = now;
            char m[160];
            metrics_now(m, sizeof(m));   // every second even with nobody listening: the next line covers one second
            if (usb_link_listener()) {
                const esp_app_desc_t *app = esp_app_get_description();
                n += snprintf(out + n, sizeof(out) - n, "%s,0,%u\nV,%s %s %s\n", m, (unsigned)(esp_get_free_heap_size() / 1024), app->date, app->time,
                              DASHKIT_GIT_SHA);
            }
        }
        // 10 ms wait when idle: ~350 C3X lines/s come in
        if (xQueueReceive(s_c3x_q, &f, n ? 0 : pdMS_TO_TICKS(10)) == pdTRUE) {
            do {
                n += a_line(out + n, &f);
                lines++;
            } while (n < (int)sizeof(out) - 48 && xQueueReceive(s_c3x_q, &f, 0) == pdTRUE);
        }
        // 2 ms: the driver's TX lock is shared with usb_log, and a 0 wait drops the whole batch when a log line is
        // being copied at that instant (field 10 drops with the comma reading every <=124 ms, 2026-12-10)
        if (n && usb_serial_jtag_write_bytes(out, n, pdMS_TO_TICKS(2)) != n) s_c3x_wdrop += lines;
    }
}

static void c3x_queue(const can_tagged_frame_t *t)
{
    c3x_frame_t f = { .id = t->frame.id, .time = (uint32_t)esp_timer_get_time(), .bus = t->bus_id, .dlc = t->frame.dlc > 8 ? 8 : t->frame.dlc,
                      .ext = t->frame.extended };
    memcpy(f.data, t->frame.data, f.dlc);
    if (xQueueSend(s_c3x_q, &f, 0) != pdTRUE) s_c3x_qdrop++;
}

// Chassis-bus frames the comma 3X always gets over USB, while someone reads it (with nobody there the lines would only
// fill the driver's buffer and be dropped).
static inline bool c3x_tap(const can_tagged_frame_t *frame)
{
    if (frame->bus_id != 0 || frame->frame.extended || !usb_link_listener()) return false;
    switch (frame->frame.id) {
    case 0x239: case 0x5D9: case 0x247: case 0x2F8: case 0x34B:
        c3x_queue(frame);
        return true;
    }
    return false;
}

bool usb_link_host_line(const char *line)
{
    host_line_t l;
    size_t len = strlen(line);
    if (!s_host_line_q || len >= sizeof(l.text) || (line[0] != 'X' && line[0] != 'T') || line[1] != ',') return false;
    memcpy(l.text, line, len + 1);
    return xQueueSend(s_host_line_q, &l, 0) == pdTRUE;
}

int usb_link_host_status(char *out, size_t size)
{
    const host_tx_stats_t *tx = host_tx_stats();
    int n = snprintf(out, size, "H,%d,%lu,%lu,%lu", s_host_armed, (unsigned long)tx->sent, (unsigned long)tx->refused, (unsigned long)tx->expired);
    for (int bus = 0; bus < 2 && n > 0 && (size_t)n < size; bus++) {
        if (!s_bus_err_seen[bus]) continue;
        n += snprintf(out + n, size - n, "\nD,%d,%08lx,%02x%02x%02x", bus, (unsigned long)CAN_DIAG_ID_BUS_ERR,
                      s_bus_err[bus][0], s_bus_err[bus][1], s_bus_err[bus][2]);
    }
    return n < 0 ? 0 : (size_t)n < size ? n : (int)size - 1;
}

bool usb_link_listener(void) { return s_c3x_up || s_host_usb; }

static int metrics_now(char *out, size_t size)
{
    static int64_t was_us;
    static uint32_t was_idle[2], was_frames[2], was_bits[2];
    int64_t now = esp_timer_get_time();
    uint64_t us = now - was_us;
    was_us = now;
    if (!us) us = 1;
    unsigned busy[2], load[2], fps[2];
    for (int i = 0; i < 2; i++) {
        uint32_t idle = ulTaskGetIdleRunTimeCounterForCore(i), frames = s_bus_frames[i], bits = s_bus_bits[i];
        uint64_t idle_us = idle - was_idle[i];  // the run-time counter counts microseconds
        busy[i] = idle_us >= us ? 0 : 100 - (unsigned)(idle_us * 100 / us);
        load[i] = (unsigned)((uint64_t)(bits - was_bits[i]) * 100 * 1000000 / ((uint64_t)CAN_NOMINAL_BITRATE * us));
        fps[i] = (unsigned)((uint64_t)(frames - was_frames[i]) * 1000000 / us);
        was_idle[i] = idle; was_frames[i] = frames; was_bits[i] = bits;
    }
    int n = snprintf(out, size, "M,%u,%u,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu", busy[0], busy[1], load[0], load[1], fps[0], fps[1],
                     (unsigned long)mcp251xfd_rx_overflows(0), (unsigned long)mcp251xfd_rx_overflows(1),
                     (unsigned long)s_c3x_qdrop, (unsigned long)s_c3x_wdrop, 0ul);   // Wi-Fi drops: no Wi-Fi any more
    return n < 0 ? 0 : (size_t)n < size ? n : (int)size - 1;
}

esp_err_t usb_link_init(void)
{
    // 16 KB TX: the once-a-minute log burst on top of ~350 C3X frame lines/s filled 8 KB (lost log lines, 2026-12-09)
    usb_serial_jtag_driver_config_t usj = { .tx_buffer_size = 16384, .rx_buffer_size = 1024 };
    s_c3x_q = xQueueCreate(384, sizeof(c3x_frame_t));   // ~70 ms of both buses at full load
    s_host_line_q = xQueueCreate(16, sizeof(host_line_t));
    if (!s_c3x_q || !s_host_line_q || usb_serial_jtag_driver_install(&usj) != ESP_OK ||
        xTaskCreate(lanes_task, "lanes", 3072, NULL, 1, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void usb_link_on_frame(const can_tagged_frame_t *frame)
{
    if (frame->bus_id >= 2) return;
    s_bus_frames[frame->bus_id]++;
    s_bus_bits[frame->bus_id] += (frame->frame.extended ? 67 : 47) + 8 * frame->frame.dlc;
    // Whole bus with the C3X up: every frame of it goes to the C3X; BLE keeps the ids the devices asked for.
    if (!c3x_tap(frame) && s_c3x_all[frame->bus_id]) c3x_queue(frame);
}

void usb_link_on_sent(uint8_t bus_id, const can_frame_t *frame)
{
    // what the DashKit sent, for the comma 3X and the app
    if (bus_id < 2 && (s_c3x_up || s_host_usb)) {
        can_tagged_frame_t sent = { .bus_id = bus_id | SENT_BUS_FLAG, .frame = *frame };
        c3x_queue(&sent);
    }
}

void usb_link_on_diag(const can_tagged_frame_t *frame)
{
    if (frame->frame.id == CAN_DIAG_ID_BUS_ERR && (frame->bus_id & 0x0F) < 2) {
        uint8_t bus = frame->bus_id & 0x0F;
        for (int i = 0; i < 3; i++) s_bus_err[bus][i] = frame->frame.data[i];
        s_bus_err_seen[bus] = true;
    }
    if (s_host_usb && (frame->bus_id & CAN_DIAG_BUS_FLAG)) c3x_queue(frame);
}
