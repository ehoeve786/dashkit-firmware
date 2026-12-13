# DashKit firmware (`comma-via-dashkit`)

This file lives on `comma-via-dashkit`, the daily branch (it was first written on `wifi-stream`, since deleted). `main` is the upstream mirror and does not carry it. Do not commit this file onto `main`.

ESP32-S3 firmware for [DashKit](https://cardashkit.com) (CarDashKit): a Tesla controller and dashboard. BLE vehicle-command key plus two CAN buses (chassis and vehicle, each an MCP2518FD). C, ESP-IDF, MIT. Fork of [softwiredtech/dashkit-firmware](https://github.com/softwiredtech/dashkit-firmware). `version.txt` is 0.3.2. The README shows 0.3.2 and SPI 16 MHz (merged `42a891d`, 2026-12-10).

`wifi-stream` tip when this was first written: `832389535a` (branch deleted since). Fork `main` = upstream `main` = `40fa70a` (`#134`, one 20 ms deadline per CAN batch) on 2026-12-13. Check again before treating the mains as the same. Leave shared branches un-rewritten.

## Repository structure

ESP-IDF project. `esp-idf/` is a submodule and stays empty until `git submodule update --init`. Gitignored, and not part of the source tree: `build/`, `sdkconfig`, `sdkconfig.old`, `managed_components/`, `dependencies.lock`. Generated C below is committed; regenerate it, do not hand-edit it.

Paths below are this branch. `main` does not have `ble_stream`, `can_diag`, `host_tx`, `usb_log`, or `firmware_update`.

### Root

- `CMakeLists.txt` — project entry (`project(dashkit-firmware)`). Needs `IDF_PATH`.
- `sdkconfig.defaults` — `esp32s3` at 240 MHz, NimBLE central and peripheral, Tesla BLE on, BTHome off, 16 MB flash, OTA rollback, custom partition table, `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF`). An existing `sdkconfig` keeps its old level until it is deleted or set in `idf.py menuconfig`. `-O2` turns on `-Wmaybe-uninitialized`, which `-Werror=all` makes fatal: initialise a local that a `read_reg32` fills (see `mcp251xfd.c`).
- `partitions.csv` — `nvs`, `otadata`, `phy_init`, `ota_0` and `ota_1` (2 MB each).
- `version.txt` — version string (0.3.2).
- `README.md` — product overview and the macOS/Homebrew build steps.
- `LICENSE` — MIT.
- `AGENTS.md` — this file. Working branch only.
- `.gitmodules` — `esp-idf` from `espressif/esp-idf`.
- `.gitattributes` — `*.sh` stays LF so Windows checkouts do not break bash.
- `.gitignore` — the build outputs above, plus `CLAUDE.md`.
- `.github/workflows/build.yml` — `idf.py build` plus host tests. Triggers are pushes to `main`, pull requests and manual runs (`workflow_dispatch`, how daily builds are started). A green run on `comma-via-dashkit` also updates the rolling `daily` release: https://github.com/ehoeve786/dashkit-firmware/releases/download/daily/dashkit-firmware.bin, plus `.sha256` and `dashkit-firmware.json` (commit, run, sha256, size); the `daily` tag moves to that commit.

### `dbc/`

- `bus_1_tesla_vehicle.dbc` — Tesla DBC the generator reads. Chassis and vehicle messages both live in this file; which bus a message rides on is the column in `used_messages.txt`.
- `used_messages.txt` — whitelist. Columns: name, bus, role, optional `PERIOD_MS`. Roles: `decode` (on-device signals, costs flash, app does not get it), `filter` (forward only), `both` (decode and forward). An app with no list of its own gets `filter` and `both` only. `PERIOD_MS` is how often the car sends a frame the firmware transmits beside, when the DBC cycle time is missing or wrong.

### `components/tesla-protocol/`

ESP-IDF component: client side of Tesla vehicle-command.

- `crypto.c`, `crypto.h` — P-256 ECDH, KDF, HMAC, AES-128-GCM on mbedTLS 3.x.
- `session.c`, `session.h` — session info, command signing, VCSEC responses.
- `protobuf_build.c`, `protobuf_build.h` — fill and serialize the nanopb messages. No crypto.
- `CMakeLists.txt` — component registration. Compiles the VCSEC and handshake bindings.
- `README.md` — layout, licenses, and how the host crypto test is built.
- `protos/` — schemas copied from `teslamotors/vehicle-command`. `VERSION` pins that commit. `vehicle-command.options` is the nanopb options file.
- `generated/` — committed nanopb output (`errors`, `keys`, `signatures`, `universal_message`, `vcsec`) from `tools/gen_proto.py`.
- `nanopb/` — vendored nanopb 0.4.9.1 runtime.

### `main/`

Firmware component. `CMakeLists.txt` lists sources and, when `tools/.venv` exists, regenerates the DBC tables during `idf.py build`. `Kconfig.projbuild` is the DashKit menu (`DASHKIT_TESLA_BLE`, `DASHKIT_BTHOME`, allowed button addresses).

- `main.c` — `app_main`: NVS, LED, both CAN controllers, automations, BLE server, the CAN-to-BLE path, and the OTA mark-valid timer. The boot line `boot: reset=N (name) prev_uptime=…s|lost … V=<date> <time> <short commit>` is logged at boot and again when a USB reader appears or a recording starts (diagnostic records on); `prev_uptime` is the last run's uptime (saved every 10 s in RTC no-init memory): a number after a crash, watchdog or software reset, `lost` after a power loss. Once a minute: `heap: free N KB, lowest N KB, largest block N KB` (lowest = since boot).
- `board.h` — pins and clocks. Both MCP2518FDs share SPI2 at 16 MHz, 40 MHz crystals. LED on GPIO 39/40/41.
- `led.c`, `led.h` — RGB LED, active low.
- `git_sha.cmake` — run by `main/CMakeLists.txt` on every build: writes `build/esp-idf/main/git_sha.h` with `DASHKIT_GIT_SHA` (short commit, `-dirty` with uncommitted tracked changes). Shown in the boot line and the USB `V,` line; the BLE firmware-version characteristic stays `version.txt` (the apps read it).
- `firmware_update.c`, `firmware_update.h` — write an image into the other OTA slot. USB updates call this; BLE OTA uses the same idea.

`can/`

- `can_interface.h` — frame types and the controller vtable.
- `mcp251xfd.c`, `mcp251xfd.h` — SPI driver around the chip. Once a minute per bus: `busN health: spi errors, overflows, TEC, REC, stall max <since boot> ms, last minute <ms>`. The reporter runs on the esp_timer task but does no SPI: at the end of each 5 s report it sets `err_regs_req` (TREC, or TREC + BDIAG0/1 while diagnostic records are on); the RX task (`read_err_regs`, which owns the bus) takes it atomically at its next wakeup or busy break, outside the stall timing, and stores `err_regs_got`. The next report uses those values once (TEC/REC -1 if the read did not happen), so the bus-error record and TEC/REC describe the previous period. The since-boot figure keeps a boot-time spike (13–19 ms seen on several boots, overflows 0); judge the running state by `last minute`.
- `mcp251xfd_stream.c`, `mcp251xfd_stream.h` — receive and transmit core, plain C with no FreeRTOS, so the host test can run it against a chip model.
- `can_manager.c`, `can_manager.h` — CAN interfaces, the RX queue for BLE, the firmware's own frames (DBC cache, automations, vehicle control), routing counters. `can_manager_inject` goes through the app filter. `can_manager_inject_unfiltered` is for diagnostic records only. Hands every received, sent and diagnostic frame to `usb_link`.
- `usb_link.c`, `usb_link.h` — the USB serial link (USB-Serial-JTAG driver, 16 KB TX / 1 KB RX buffers) to a comma 3X or the CanPilot app: the line protocol (described at the top of the file), the "lanes" task (3 KB stack), the USB firmware update, the `M,`/`V,`/`S,`/`H,` lines. Whole-bus frame lines (`A,`) to the comma are bus 0 only: dashkitd drops `A,1` and the panda is on bus 1 itself; a CanPilot phone on USB (no comma) gets both buses. `usb_link_listener()` = the comma or a USB host is reading.
- `can_filter.c`, `can_filter.h` — one whitelist per connected device (up to 8 slots). A device that wrote no list gets the `used_messages.txt` forward set. `can_filter_should_forward` is the union. `CAN_FILTER_ADDR_ALL` means every frame of a bus.
- `can_diag.c`, `can_diag.h` — app CAN-log records (extended ids `0x1DA5xxxx`, bus flag `CAN_DIAG_BUS_FLAG`). They ride the stream and are never sent on a vehicle bus. On while the app's or the USB host's bit is set; each switch logs `diagnostic records on|off (app|usb switched on|off)`.
- `host_tx.c`, `host_tx.h` — frames the USB host asks to transmit (`X,1` to arm, `T,<bus>,<id>,<hex>`). An id the car also sends goes out only just after the car's own frame. Host-tested. The receive path calls `host_tx_saw` only while `host_tx_watching()`, so an unarmed link costs no clock read per frame.
- `usb_log.c`, `usb_log.h` — firmware log copied to USB as `G,` / `g,` lines while the comma 3X or a USB host reads. A task waits up to 2 ms for another task's line, and 1 ms for the USB driver's TX lock (shared with the frame-line task in `usb_link.c`, which waits 2 ms; with a 0 wait a collision dropped a whole frame batch, `M` field 10, and a log line reported as "buffer full", `fix/usb-write-lock`, merged into daily 2026-12-10); lines it still cannot copy are counted and reported as `G,usb_log: N log lines lost (B busy, F buffer full)` before the next line. `usb_log_set_banner` registers what to log again whenever a reader appears or diagnostic records switch on, i.e. a CANLens recording starts (`usb_log_banner_again`; `main.c`: the boot line), run on the esp_timer task because the lanes task has a 3 KB stack.
- `dbc/dbc.c`, `dbc/dbc.h` — signal cache: `can_get`, `can_get_fresh`, `can_msg_fresh`, `can_send`, `can_send_live`, and the beside-the-car follow helper.
- `dbc/dbc_generated.c`, `dbc/dbc_generated.h` — committed tables from the whitelist.

`ble/`

- `ble_server.c`, `ble_server.h` — NimBLE peripheral: advertising, bonding, CAN notifications. Several phones can be connected; one primary drives the car. Each device has its own `STREAM_PKTS`-packet stream pool, and the stream never takes the last `STREAM_MSYS_RESERVE` blocks of NimBLE's ATT pool (MSYS_1: `os_msys_get_pkthdr(0, …)` takes the first pool and chains from it, so every notify's header block, ATT response and prepared write comes from MSYS_1; ACL fragments use NimBLE's own fragment pool; `os_msys_num_free()` sums all pools and hid a drained MSYS_1). The guard (`ble_stream_msys_ok`, host-tested) counts what is left after the packet's own `STREAM_MSYS_PER_NOTIFY` (1) block; the pool is found at init from a `ble_hs_mbuf_att_pkt()`. Without the reserve one streaming phone stalled another phone's GATT discovery in 0.3.2. However many devices stream, the guard does not send below `STREAM_MSYS_MIN` (11; best effort, the host task can allocate between check and notify), which a compile-time check in `ble_server.c` keeps at least two full-MTU ATT responses (`BLE_MSYS_BLOCKS`: 512 B = 5 blocks of 128 B; two devices discovering at once). Keep MSYS_1 in `sdkconfig.defaults` sized for every connection streaming (`STREAM_MSYS_NEEDED`: 6 × `STREAM_PKTS` × 1 + the reserve = 42, also checked at compile time; 44 × 128 B; MSYS_2 16 × 320 B); stream health is logged per device once a minute (`Stream handle=N, last minute: … sent, … held back, … failed, … merged, … lost; interval …; msys ATT pool F/T free (lowest L in that minute), all F/T`). Each subscriber is asked for a 15–30 ms connection interval (Apple-compliant: latency 0, 4 s timeout), and asked again from `CONN_UPDATE` / the minute summary while the interval in force is above 30 ms (`ble_conn_should_reask`, rate-limited; a non-zero CONN_UPDATE status such as 554, a collision, is not a reason by itself); the stream's first receiver rotates each batch. A device whose link is behind is never refused frames: `main.c` merges what it wants into its own latest-value-per-id queue (`ble_coalesce_t` in `ble_stream.c`) and sends from it when it has room, so a slow phone costs the other phone nothing (DashPilot Android keeps HIGH priority even in the background; the queue is the safety net). Only the active (claimed, else last writable subscriber) connection may send control writes; others get `Control write 0x.. from non-active handle N rejected` (ATT 0x08). An old app that never sends 0x4F stays unclaimed and cannot take control from a claimed phone. The msys reserve is per device (a device with nothing in flight may go lower, down to `STREAM_MSYS_MIN`). `STREAM_PKTS` and the msys constants live in `ble_stream.h`.
- `ble_stream.c`, `ble_stream.h` — pack CAN frames for those devices (original or compact) and pick the primary. Plain C, host-tested. A device that writes `0x4F 00` claims control; among claimed devices the one that claimed last is primary (`claim_seq`), so a resubscribe alone does not move it.
- `ble_ota.c`, `ble_ota.h` — OTA GATT service (`CADA01xx`).
- `ble_appchan.c`, `ble_appchan.h` — app-channel GATT (`CADA02xx`): Tesla status and pairing commands.

`automation/` — one `.c` per behaviour. `automation.h` is the `automation_t` hooks (`on_frame`, `on_tick`, `on_config`). `automation_manager.c` is the registry and the tick timers. An automation with `tick_on_demand` gets its timer created stopped and runs it with `automation_tick_start` / `automation_tick_stop` (`auto_high_beam` only while a hold is pending, `battery_preheat` only while preheat is on, `ap_reengage` only while its mode is not off; preheat's 1 s `DASHKIT_status` report has its own timer). The injector tasks (`ac_swing`, `climate_keep`, `sport_kickdown`, `vc_inject`) share one idle rule, `automation/injector.h`: `injector_wait(active, ms)` polls every few ms while active, otherwise `injector_idle()` blocks until `injector_wake(task)`; a new path that arms one must call `injector_wake`.

- `wiper_off.c` — OFF to AUTO wipers while lane keeping is on (`DAS_lssState` LKA/ELK). Sends beside the car's own stalk and switch frames.
- `auto_high_beam.c` — long press of the high-beam button re-enables DAS Auto. Needs a fresh `VCFRONT_lightingJuniper`.
- `signal_off.c` — cancel one turn signal after a shift into Park.
- `ap_reengage.c`, `ap_reengage.h` — after a full-detent lane change drops stock Autosteer to AVAILABLE while ACC stays on, send one down-pull (single) or two (double) on `SCCM_rightStalk` (0x229, bus 1). NVS namespace `ap_reengage`, key `mode`: 0 off (default), 1 single, 2 double. BLE control write `[0x54][mode]` (`VC_CMD_AP_REENGAGE`; a second value byte may be 0). Not a `DASHKIT_status` bit. The extra gates (hazards, EPAS, collision, steering rate, ESP/ABS, buckle, door) are under CAN rules. Host-tested only.
- `sport_kickdown.c` — Sport pedal map while the pedal is past the threshold in Drive.
- `climate_keep.c` — keep HVAC on for a set time after the driver leaves.
- `ac_swing.c` — sweep the driver vent on the live vent-panel frame.
- `multi_finger.c`, `multi_finger.h` — 3-, 4-, or 5-finger taps bound to a vehicle control. A 5-finger hold wipes BLE bonds and reboots.

`controls/`

- `vehicle_control.c`, `vehicle_control.h` — BLE opcodes turned into CAN: closures, mirrors, charge port, glovebox, rear fan, door unlatch, and the automation enable opcodes.
- `battery_preheat.c`, `battery_preheat.h` — faked `UI_tripPlanning` injection. Registered as an automation from `automation_manager.c`.

`tesla/` — compiled only when `CONFIG_DASHKIT_TESLA_BLE` is on.

- `tesla_ble_adapter.c`, `tesla_ble_adapter.h` — NimBLE central link to the car. The app supplies the address; this code does not scan.
- `tesla_ble_client.c`, `tesla_ble_client.h` — VCSEC handshake and the GET_STATUS poll.
- `tesla_pairing.c`, `tesla_pairing.h` — present-key enrollment (card tap, then confirm on the screen). Enrolled role is charging manager.
- `tesla_ble_storage.c`, `tesla_ble_storage.h` — NVS for the keypair, VIN, and car address. The private key is stored in plaintext.

`bthome/` — `bthome.c`, `bthome.h`. Shelly BLU listener. Single press opens the glovebox. Off unless `CONFIG_DASHKIT_BTHOME`.

### `tools/`

- `gen_dbc.py` — DBC plus whitelist to `dbc_generated`, including `both` and `PERIOD_MS`. Little-endian signals, and Motorola signals (`big_endian`; the start bit is the MSB). Needs `cantools` (`requirements.txt`).
- `gen_proto.py` — `protos/` to `components/tesla-protocol/generated/`.
- `check_proto_sync.sh` — CI check that the protos match the pinned vehicle-command commit and the bindings match `gen_proto.py`.
- `publish_ota.sh` — upload a `.bin` and a manifest to Firebase Storage (`dashkit-connect`).
- `requirements.txt` — `cantools`.
- `test/run_can_host_test.sh` — gcc tests: DBC engine, Autosteer re-engage, MCP251xFD stream, app filter, USB host transmit, multi-device BLE stream.
- `test/test_dbc.c`, `test_ap_reengage.c`, `test_can_stream.c`, `test_can_filter.c`, `test_host_tx.c`, `test_ble_stream.c` — those tests.
- `test/shim/` — small ESP-IDF and FreeRTOS stand-ins so the CAN tests compile on the host.
- `test/tesla_host_env.sh` — builds pinned mbedTLS 3.6.2 under `build/tesla-host-test/`.
- `test/run_tesla_crypto_test.sh`, `run_tesla_session_test.sh`, `run_tesla_enrollment_test.sh` — and the matching `test_tesla_*.c`.

### `ota/`

- `manifest.json` — published image URL, sha256, and notes for 0.3.2. `publish_ota.sh` writes the copy that gets uploaded.

### `esp-idf/`

Submodule of `espressif/esp-idf`. Empty in a fresh checkout. The README badge says ESP-IDF 5.4. The Tesla host tests pin mbedTLS 3.6.2 to match the 5.4.1 copy.

## CAN rules

`can_get()` reads a cache that never expires (`main/can/dbc/dbc.h`). Before an automation acts on that value, read it with `can_get_fresh()` (one lookup; `ESP_ERR_TIMEOUT` when older than the limit; limit 0 = three of the message's DBC periods) or call `can_msg_fresh()` first.

Keep `used_messages.txt` decode rows tight. A `decode` row costs flash and, on this branch, is not forwarded.

`SCCM_rightStalk` (0x229) is on bus 0 and bus 1 (DashPilot bus table, 2026-12-11). The pull is sent on bus 1, beside the car, with `can_follow_due`. Its checksum is not the Tesla byte-sum: `gen_dbc.py` marks that message `DBC_CKSUM_SCCM_RIGHT` (idle lookup XOR gear, and XOR `0xE9` when park is not 0). The repo signal is `SCCM_gearStalkStatus` at bits 12|3; the car-fit DBC calls the same bits `SCCM_rightStalkStatus`. Down 1 is 3, down 2 is 4. Every other `*Checksum` stays byte-sum.

Autosteer state for the re-engage comes from `DAS_status_39B` (0x39B, bus 1 only): autopilot at bit 0, blind spots at 4 and 6, hands-on at 42, lane-support at 29. That layout matches the vehicle DBC, including `6 = ACTIVE_FSD`. A frame is trusted for 1.5 s. Comma logs from 2026-12-10 (`084315`, `110129`) show 0x39B on panda can1 about every 490 ms, and the same autopilot value on 0x399 on can3 (DashKit bus 0) at the same rate. Chassis `0x399` (`DAS_status`) is decoded on bus 0 and still forwarded. The can1 copy is about 1 s, and the vehicle DBC names that id `VCSEC_crashStatus`, so a bus 1 frame is not decoded as `DAS_status`. `DAS_control` (0x2B9, `DAS_accState` at bit 12) is on can3 at about 40 ms and not on can1, so the firmware reads it on bus 0. `SCCM_leftStalk` (0x249) is on can1 and can3 at about 50 ms; the turn-stalk status stays bits 16|4. Full detent is 4 or 8, half detent is 2 or 6. `SCCM_rightStalk` on can1 matched the lookup on every frame checked (5,604 frames, 0 mismatches). The can3 copy is about 520 ms and does not match that lookup, so pulls are not taken from it. A down-pull is also shift-to-Drive. `safe_to_pull()` re-reads every gate below immediately before `0x229`, including gear D, brake not applied (`ESP_driverBrakeApply` == 1 on `0x145`), speed at least 10 kph, `ap == 2`, and a fresh can1 0x229. While armed, UNAVAILABLE can last until the 20 s arm timeout (a right lane change in `125437` held `ap == 1` for 1.67 s). The pull starts only after the blinker is off and `ap == 2`, and it stops at once if autopilot leaves AVAILABLE. Up to 3 pulls are tried per arm, 700 ms apart, inside a 6 s budget. Autopilot going active stops the retries. A brake apply or a right-stalk up (`SCCM_gearStalkStatus` 1 or 2 on the car's `0x229`, not our own down-pull) blocks arming and aborts settle or fire for 750 ms after it is released.

These also stop the arm, and the same read runs again in `safe_to_pull()`. Limits are named in `ap_reengage.h`. Periods below are from `110129` (panda can1 = DashKit bus 1, can3 = bus 0). Hazards: `VCLEFT_hazardButtonPressed` on `0x3C2` mux 0 (bus 1; a later mux page keeps the last mux-0 sample for 500 ms), `DAS_hazardLightRequest` on `0x3E9` (ON is 1, UNUSED 2 is ignored, SNA 3 is stale), and `VCFRONT_hazardLightRequest` on `0x3F1` (any value other than NONE; measured about every 250 ms, trusted for 800 ms). EPAS is `EPAS3S_sysStatus` `0x370` on bus 0 only, about 100 Hz on the Model Y (`155600`, `161238`), trusted for 80 ms. `0x372` on bus 1 is a different multiplexed frame and is not decoded. A `0x370` frame on bus 1 is ignored. The pull stops unless `EPAS3S_eacStatus` is AVAILABLE (1), ACTIVE (2), LANE_KEEP_ASSIST (4), or EMERGENCY_LANE_KEEP (5). Torsion-bar torque is not a gate: the `16|12` Motorola layout does not match straight-line `0x370` on this car. Chassis `DAS_status` only: stop when `DAS_forwardCollisionWarning`, `DAS_sideCollisionWarning`, or `DAS_sideCollisionInhibit` is not 0. `DAS_sideCollisionAvoid` and `DAS_laneDepartureWarning` are not gates; on this car they sit at 2/3 and SNA (5) on every chassis `0x399`. `SCCM_steeringAngleSensor` `0x129` is read on bus 0, where the app already gets it; the same layout is on bus 1 at about 10 ms. Settle waits until `SCCM_steeringAngleValidity` is VALID (1) and `|SCCM_steeringAngleSpeed|` is at most 20 deg/s (scale 0.5, offset -4096). A faster or invalid rate resets the 400 ms settle timer, and during the pull it returns to settle instead of cancelling the arm. A full-detent stalk (4 or 8) is remembered for 2 s after it returns to idle, because the stalk often releases before autopilot drops. The opposite stalk clears that memory. Arming only requires ACC 4, Drive, brake released, and a valid speed. Blind spot, EPAS, and the other pull gates apply again in settle, during the pull, and in `safe_to_pull()`. A drop that does not arm logs `watch: no full stalk`, `watch: acc=<value>`, or `watch: brake/gear/speed`, once per drop. `ESP_status` `0x145` bus 0: stop when `ESP_stabilityControlSts2` is ENGAGED (2) or FAULTED (3), or `ESP_absBrakeEvent2` is not NOT_ACTIVE. `DAS_status2` `0x389` bus 0: stop when `DAS_activationFailureStatus` is not IDLE (0). The driver buckle `VCLEFT_frontBuckleSwitch` must be ON (2). The driver door `VCLEFT_frontLatchStatus` on `0x102` bus 1 must be CLOSED (2). The brake gate is `ESP_driverBrakeApply` on `0x145` (bits 29|2): 1 is `Not_Applied`, and 0, 2, or 3 abort. `DI_brakePedalState` on `0x118` is not used; on `155600` it was 2 in every frame. Autopark is chassis `DAS_status` (`0x399`) byte 3 bits 0-2: `DAS_autoparkReady` (0 unavailable, 1 ready), `DAS_autoParked`, and `DAS_autoparkWaitingForBrake`. `0x39B` has no autopark field. Any of those three set aborts. All zero is normal driving. Yaw and lateral accel (`0x101` / `0x111`), lane offset (`0x239`), the cabin camera (`0x3AB`), the accel pedal (`0x118`), and `DAS_warningMatrix` are not gates.

`can_manager_inject` uses `can_filter_should_forward`. An id in neither the forward set nor a device's list never reaches the phone. App-only ids stay off the vehicle buses. Leave them out of the DBC and out of firmware signal bits.

On this branch the comma 3X USB line `C,1,7f0,<hex>` is `COMMA_status`. `can_manager.c` relays it with `can_manager_inject` (the comment says it is never put on CAN). While status lines come, `DASHKIT_status` (0x7F3, `dashkit_status.c`) has bit 2 (`DASHKIT_STATUS_COMMA`) set; two seconds without one (`2000000` µs) clears it and the C3X-up flag. The app reads that bit for "comma connected" (no all-zero marker frame any more); verified on the car 2026-12-09 (c0a16e0 + app 02c1d3a: the Sport badge follows plug/unplug in under 1 s). `0x7F0` is not in `used_messages.txt`, so the app must subscribe or the inject is dropped. This firmware and DBC have no `COMMA_status` and no `COMMA_connected` bit. The DashPilot layout from the Nov 2026 review (not vendored here) is active at bit 0, experimental at 1, laneChange at 2, mads at 3, vCruise in bits 8–15, and its silence comment says 1 s. This code waits 2 s.

## Open work

1. **Pairing cancel: fixed, merged into daily as `28dca85` (2026-12-10).** `tesla_ble_request_disconnect` in `ST_CONNECTING` used to only call `ble_gap_conn_cancel()`, so a connect that won the race was accepted. Now it also advances the generation, sets `ST_IDLE` and fails the waiter (`ready_sem`, `connect_ok` false) without blocking the NimBLE host task; a late connect event is terminated as stale by the existing generation check. Ported from `1573450` on `fix/review-stale-state-and-pairing-cancel` (adapter hunk only; its filter hunk targets `main`'s bitmap and is not needed). Firmware build only; no host test covers the NimBLE adapter, on-car check: cancel a pairing while it is connecting.
2. **Stale `can_get` gates: done.** Wiper-off and signal-off on `fix/automation-fresh-gates` (merged `42a891d`, 2026-12-10). `wiper_off.c` reads `DAS_lssState` with `can_get_fresh(…, 0, …)` (three DBC periods, 1.5 s; recorded rate ≈485 ms) and now counts only LKA/ELK (2–3); upstream's `>= 2` also counted MONITOR, BLINDSPOT, ABORT and OFF (4–7). `signal_off.c` reads the lamp status younger than 1.5 s (`LAMP_FRESH_MS`): those frames come on change (≈0.35 s while blinking, ≈1 s otherwise), not at the DBC's 100 ms, so the DBC-period default would have broken it. The other sites on `fix/stale-gates-rest` (merged `07644de`, 2026-12-10; host tests and build only, on-car checks still open, see HANDOFF): door-unlatch EPB fallback younger than 1 s; rear fan and mirror dip toggles refuse without a UI frame younger than 1 s, and their injector skips ticks while stale and stops after 5 s; kick-down starts only on a 0x334 younger than 1 s and skips stale ticks; AC swing's toggle needs presence and climate younger than 1.5 s, its vent base 1 s (was 5 s) and its sweep phase runs from the toggle; climate keep ignores a presence 1 -> 0 more than 10 s after the previous frame. Two periods (1 s for the 500 ms UI frames) is the limit wherever an injector sends: past it `can_follow_due` sends on its own cadence. Reads inside an `on_frame` of the same message read the frame just received and stay `can_get`. Decide per site; check the real frame rate in a recording before using the DBC-period default.
3. **High-beam touch** (`auto_high_beam.c`, the `#117` path) sends only when `VCFRONT_lightingJuniper` (`0x3F5`) and `DAS_bodyControls` are younger than 1 s. A car that never sends that Juniper message takes the "lighting or body controls unavailable" skip.
4. **README: done.** Badge 0.3.2 and SPI 16 MHz (merged `42a891d`, 2026-12-10). The wiper line ("lane assist") matches the code, which gates on `DAS_lssState`.
5. **USB log copy** (`usb_log.c`): boot line resend, lost-line count, the 2 ms lock wait, the 16 KB TX buffer and no bus 1 to the comma are on daily and verified on the car 2026-12-09 (`c0a16e0`: comma write drops ≈30× fewer). A few `buffer full` lines remain right after the comma's own restarts (its reader catching up); watch a longer drive. Bus 0 reaches the comma complete as `can3` (≈2,460 frames/s, no gaps beyond the car's and comma's own pauses), checked on the phone and again on the canlens-logs release copy 2026-12-09. See HANDOFF.md "c0a16e0 on the car".
6. **Simplify group 3:** one injector idle rule (`injector.h`) and the reporter's SPI reads moved into the RX task, on branch `refactor/idle-and-spi` (**done**, merged `03b507c`, 2026-12-10). NimBLE Service Changed: skipped by the owner (the build-id check works).
7. A full image needs the `esp-idf` submodule and the ESP32-S3 toolchain. The README setup is macOS and Homebrew. Host tests are plain gcc.
8. **BLE stream model, do not undo:** each phone has its own pool of `STREAM_PKTS` = 5 notifies in flight plus a per-device latest-value queue (`ble_coalesce_t`, latest frame per bus+id); msys guard on MSYS_1 (the ATT pool) `STREAM_MSYS_RESERVE` 12 (merged into daily as `79567d3`); MSYS_1 44 blocks for every connection streaming and `STREAM_MSYS_MIN` 11 (two 512-byte responses) (`fix/msys-many-devices`, merged into daily 2026-12-10; needs an on-car check with 3 devices streaming). `STREAM_PKTS` 8 stalled Android's GATT discovery (firmware 0.3.2): do not retry it. Details: HANDOFF "BLE stream to phones" and TODO 0/2.
9. **USB OTA needs the `usb_update` task** (`usb_link.c`, 8 KB, since `c6e62a3`). Never put the DashKit on an older image and then update it over USB/the comma; use BLE OTA then. The comma install path was verified on `c0a16e0` (2026-12-09) and again on `03b507c` (2026-12-10). Since `03b507c` the `V,` line and boot line end in the commit; CANLens's install check needed a fix for that (CANLens session), the install itself was fine.
10. **Autosteer re-engage pull is still unconfirmed on the car.** Model Y logs `155600` and `161238` (2026-12-11, firmware `dc25ab4`) had Autosteer active, but the state machine never left WATCH and sent no `0x229`. The stalk returned to idle 51–332 ms before the drop, chassis `0x399` holds side-avoid and lane-departure at stuck values, and EPAS is `0x370` on the chassis bus rather than `0x372` on bus 1. Those three are fixed here. On the car, confirm a down-pull in Drive does not shift and that a lane change now arms and pulls once. Leave the mode off until that check. DashPilot's matching control is opcode `0x54`, value 0/1/2.

## Conventions

- **Review only for upstream** (owner, 2026-12-10, replaces "review before every code push"): run `/simplify`, then `/code-review`, and trim comments to short one-liners only when getting a branch ready to upstream (an upstream PR branch). Fix what they find (or note why not) and mention the results in the push summary. Daily and fork-only work skips them. The owner's OK is still needed for every push.
- **Always send the owner the `.bin` file itself** after every green firmware build (owner's standing instruction, 2026-12-07): download the CI artifact `dashkit-firmware-<sha>` (`gh api repos/ehoeve786/dashkit-firmware/actions/artifacts/<id>/zip`), unzip, and send `dashkit-firmware.bin` renamed `dashkit-firmware-<shortsha>.bin` with its sha256, plus the run and artifact links. Never flash without the owner's word. The artifact zip is served from an Azure host (`productionresultsNN.blob.core.windows.net`); if the proxy blocks it, name the host so the owner can allow it.
- HANDOFF.md TODO holds only open items; finished ones move to "Done, moved from TODO" with their merge commit (tidied 2026-12-09).
- A dated log of DashKit Firmware Bot work is in `HANDOFF.md` under **DashKit Firmware Bot work log**.

Update this file, on `comma-via-dashkit` (and the work branches merged into it), in the same commit as any change. New paths, behavior, and open work go here before the commit. Do not add it to `main`.

Delete a fork branch only once its work is merged into upstream `main` (owner, 2026-12-11); merged into daily is not enough, and every delete needs the owner's OK.

Short commit subjects. PR body, when there is a PR: the bug, the fix, and how it was tested. Say when the check was host-only. Leave shared branches un-rewritten.

## Upstream PRs
See HANDOFF.md "Upstream-ready Bluetooth speedup". Open (2026-12-13): #103, #111, #121, #132 (build id), #133 (encrypt at connect + 15 ms, `upstream/bluetooth-speedup-2` `c7b4611`), #135, #136. Branches `upstream/bluetooth-speedup` are built from upstream `main` by hand-porting per topic; do not cherry-pick fork-only work (op queue, 0x4F/0x52, per-device stream). Fork only; upstream PRs need the owner's explicit OK.
