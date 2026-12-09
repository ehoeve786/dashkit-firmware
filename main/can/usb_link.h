#pragma once
// The USB serial link (USB-Serial-JTAG) to a comma 3X or the CanPilot app on a phone: the line protocol is
// described at the top of usb_link.c. can_manager feeds it every received, sent and diagnostic frame.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_interface.h"
#include "esp_err.h"

esp_err_t usb_link_init(void);                                  // driver, queues and the "lanes" task
void usb_link_on_frame(const can_tagged_frame_t *frame);        // from the CAN RX tasks: counts, C3X tap, whole bus
void usb_link_on_sent(uint8_t bus_id, const can_frame_t *frame); // a frame the DashKit put on a bus ("E" lines)
void usb_link_on_diag(const can_tagged_frame_t *frame);         // a diagnostic record ("D" lines, bus error state)
bool usb_link_listener(void);                                   // the comma 3X or a USB host is reading
bool usb_link_host_line(const char *line);                      // "X,"/"T," lines that came over BLE
int  usb_link_host_status(char *out, size_t size);              // the "H" (and "D" bus error) lines for BLE
