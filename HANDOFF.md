# HANDOFF — dashkit-firmware (daily branch `comma-via-dashkit`)

For the next agent or model picking this up with no history.

Last updated: 2026-12-07 15:05Z. Times are UTC (YYYY-MM-DD HH:MMZ), taken from GitHub; "≈" marks times taken from session logs or relayed by the Dispatcher.

Read `AGENTS.md` too: it describes the code layout. It was written on `wifi-stream`, the branch the DashKit ran until 2026-12-07.

## Branches and what runs where

| Branch | Role |
|---|---|
| `comma-via-dashkit` | Daily branch. Merge fix/feat/perf branches here, and only with the owner's go-ahead. Tip at handoff: `c6e62a3` (PR #14). |
| `wifi-stream` | Older working branch. The DashKit ran `0302287` (committed 2026-12-03 22:45Z, boot "V,Dec  3 2026 22:46:48") from it until the flash on 2026-12-07. |
| `main` | Upstream mirror (softwiredtech/dashkit-firmware). Never commit here. |

Flashed ≈2026-12-07 02:04Z by the owner: the CI build of `36429f8` ("V,Dec  7 2026 01:35:00"). It includes the daily perf merges up to `079bf65` (`a60903e`, `34fd889`) and the OTA fix below. Anything merged to daily after `c6e62a3` is not on the device.

## What was done

- **2026-12-07 01:38Z — PR #14, merged as `c6e62a3` (branch `fix/usb-ota-stack-and-boot-log`, commit `36429f8`): USB and BLE OTA hardening.**
  - Commit `36429f8`: 2026-12-07 01:31Z. PR opened 01:37Z, merged 01:38Z. Owner approved the change ≈01:20Z and the merge ≈01:37Z.
  - Why: the first install through the comma (≈2026-12-07 00:31Z) (dashkitd → USB serial) acked every chunk, then sent no `O,` line and rebooted onto the old build. The likely cause is a stack overflow: the update ran in `lanes_task`, which has 3 KB of stack, and `esp_ota_end` → `esp_image_verify` needs more than that. A crash before `esp_ota_set_boot_partition` leaves the old slot selected. Panic and bootloader output go to the UART, so the USB host saw nothing.
  - `main/can/can_manager.c` `usb_flash()` now runs `firmware_update()` in its own 8 KB task, `usb_update`, at priority 2. lanes waits on a task notification.
  - The `O,ok` / `O,error <why>` answer gets 2 s to queue, then 1 s to drain before `esp_restart`. The log says "(answer not sent)" when it could not be queued.
  - `main/firmware_update.c` logs `fw_update: begin: <size> bytes into ota_X`, `all <size> bytes written, verifying` and `verified, next boot: ota_X`, or `stopped at <got> of <size>: <why>`. It also logs the stack left over.
  - `main/main.c` logs one G line at boot, right after "reset reason":
    `boot: reset=<n> running=<ota_X> state=new|pending|valid boot=<ota_Y> last_invalid=<ota_Z|none> V=<date time>`.
    `last_invalid` stays set after a rollback until that slot is rewritten.
  - `main/ble/ble_ota.c`:
    - A BLE update is owned by the connection that began it (`s_ota_conn`).
    - Only that phone's disconnect ends it. Before, it was the *active* phone's, so with two phones a stalled update could stick until reboot. The USB path then refused with "a Bluetooth update is running".
    - Status notifications go to that phone, and only it may send data.
    - 30 s with no data ends the update (error `0x15`). This uses a NimBLE callout on the host task, so it cannot race the GATT writes.
    - `ble_ota_on_disconnect()` now takes the conn handle.
  - CI build and host tests: green. Image 705,040 B, sha256 `de79b5a957a534d68fcd18608a0ce24f952240e5f1d0d669f6815269890351bf` (CI run 47729642072, artifact `dashkit-firmware-36429f8…`, 14-day retention).

## How the pieces work (gotchas and design decisions)

- **OTA rollback.**
  - `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`.
  - `main.c` calls `esp_ota_mark_app_valid_cancel_rollback()` from a one-shot timer `MARK_VALID_DELAY_MS = 10000` after "DashKit firmware ready". Any reset in those 10 s rolls back to the previous slot.
  - An image that runs 10 s but is broken otherwise (for example its USB reader) stays.
  - There is no secure boot, no app signing and no anti-rollback. `esp_ota_end` checks only format and SHA-256, so the sender must verify the file.
- **Partitions.** `ota_0` at 0x20000 and `ota_1` at 0x220000, 2 MB each, on 16 MB flash. The app is about 700 KB.
- **USB OTA protocol** (lanes reads lines from USB-Serial-JTAG):
  1. The host sends `O,<size>\n`.
  2. The firmware erases (`esp_ota_begin`), then sends `K\n` before each 512-byte chunk (`USB_CHUNK`). K means the previous chunk was written to flash. There is no K after the last chunk.
  3. The firmware answers `O,ok\n`, then restarts after about 1 s. Or it answers `O,error <why>\n` and does not restart.
  4. G log lines can appear between K lines.

  Constraints on the host:
  - Image bytes share the port. **Any other line written during the transfer** (sport_kd TX lines, `L,1`, keepalives) becomes part of the image and corrupts it. The host must hold every other writer until the O line.
  - DTR/RTS toggling on USB-Serial-JTAG resets the chip. Reopening the port within 10 s of the new image booting can therefore trigger a rollback. Wait at least 15 s, and open without toggling.
- **"V," line.**
  - It carries only the build date and time: `ble_server.c` ~765 for the stream, `can_manager.c` ~241 for USB.
  - `esp_app_desc_t.version` is always `0.3.2` (from `version.txt`), so the date and time are the only per-build identifier.
- **BLE stream to phones** (`main/main.c` `can_to_ble_task`, `main/ble/ble_server.c`):
  - Frames are batched for up to 20 ms or 28 frames, then sent to each receiver in turn, primary first.
  - Each device has its own pool of `STREAM_PKTS = 3` packets in flight. When the pool is full, `ble_server_notify_to` returns `ESP_ERR_NO_MEM` and the **rest of that batch is silently dropped for that device**. This is the main suspect for intermittent dashboard lag with two phones connected.
  - The firmware never requests connection parameters for phone links.
  - The primary is the claimed device (0x4F 00), else the newest subscriber (`ble_stream_pick_primary`).
- **Task layout:**
  - `can_rx`: core 1, priority 10.
  - `can2ble`, `can2usb`, `veh_ctrl`: core 0, priority 5.
  - `lanes`: unpinned, priority 1, 3 KB stack. Keep large work out of lanes.

## TODO (each needs the owner's go-ahead before code, merge or flash)

1. **Verify an install through the comma with the new firmware.** The OTA fix itself was flashed ≈2026-12-07 02:04Z (running V Dec 7 01:35:00, owner); M lines every ~1 s with no FIFO or queue drops at ≈14:55Z.
   - Use dashkitd fixed as described above.
   - Check the boot G line (`boot: reset=… running=… state=pending … last_invalid=…`), the reset reason, and "app confirmed valid" about 10 s later.
2. **Dashboard lag (two phones):** (raised ≈2026-12-05 01:50Z; turn signals ≈02:05Z, speed ≈02:15Z; fix set proposed ≈02:20Z)
   - 1a. Per-device counters for NO_MEM drops and notify failures, logged once a second in an M/B line. Do this first: it proves or disproves the cause on one drive.
   - 1b. `STREAM_PKTS` 3 → 8 (about 15 KB more static RAM). Check free heap; the M line ends with free heap in KB.
   - 1c. Keep the latest frame per (bus, id) for a full device and send it first next batch, instead of dropping.
   - 1d. After encryption, `ble_gap_update_params` to request a 15–30 ms interval with latency 0, and log the result.
   - 1e. Sticky primary (a newer subscriber does not take over unless it claims), and round-robin send order.
   - Drive test plan:
     - Baseline with both phones.
     - iPhone alone.
     - Android in the foreground.
     - Blinker turn-off: Ambient vs Sport.
     - Wake the phone and signal immediately.
     - Capture the DashKit USB log each time.
3. **Version identity:** (raised ≈2026-12-06 23:30Z) set `PROJECT_VER` to the short sha (CMake `git describe`) and append it to the V line.
4. **Release job:** (raised ≈2026-12-06 23:30Z) publish `dashkit-firmware.bin` plus `.sha256` (tag or a rolling "daily" release) so dashkitd and CANLens can fetch a stable URL. Today only 14-day Actions artifacts exist, plus a stale `test-build` release from October.
5. (raised ≈2026-12-07 02:22Z) Check `0x27D` (CP_dcChargeLimits). Recordings show one constant frame, identical on all 4 buses, for minutes. Find out what sends it.

## Build, test, flash

- **CI:** `.github/workflows/build.yml` runs on pull requests (and on `main` pushes and `workflow_dispatch`), not on pushes to daily. To build a branch, open a PR or run `gh api -X POST repos/ehoeve786/dashkit-firmware/actions/workflows/build.yml/dispatches -f ref=<branch>`. The artifact is `build/dashkit-firmware.bin`, the app-only image that OTA wants.
- **Local build:** needs the ESP-IDF submodule (`git submodule update --init --recursive`, then `./esp-idf/install.sh esp32s3`, then `. ./esp-idf/export.sh`), then `idf.py build`. Cloud sessions have no toolchain, so rely on CI there.
- **Host tests:** see the `test` job in build.yml (Tesla crypto, mbedTLS 3.6.2).
- **Flash:**
  - USB: `idf.py flash monitor`.
  - BLE OTA: from the DashPilot app.
  - Through the comma: dashkitd's `O,` path, with the constraints above.
  - Flashing always needs the owner's word.

---

## Cross-project status (Dispatcher summary, 2026-12-07; corrected by the DashPilot/firmware session the same day)

Times are UTC. "≈" marks times relayed by the Dispatcher or taken from session logs; times for repos this session can't read are unverified.

Projects: CANLens (Android CAN tool), DashPilot (dash apps + bridge; also owns dashkit-firmware), PocketPilot (Android phone MCP), SecureRemote (SSH MCP). Hardware: DashKit (ESP32) on the C3X (comma, IQ.Pilot) by USB; dashkitd at /data/tools/dashkitd.py.

### Done
- Battery and leak review:
  - CANLens #35–#39; PocketPilot #229 (Uber automation loop), #230; SecureRemote #92 (C3X keepalive 5 s).
  - DashPilot #21–#26 (2026-12-04 17:44–18:03Z), #28 (2026-12-04 18:46Z; revert of LeakCanary #27, which crashed release builds), #29–#31 (2026-12-05 00:45–00:57Z).
- PocketPilot device.battery_usage:
  - #231 (merged ≈2026-12-05 20:48Z): compares the estimates with the real drain.
  - #232 (merged ≈2026-12-05 22:43Z): flags impossible per-uid CPU.
  - Finding: on the owner's S23 Ultra (Android 17) the per-uid CPU counters are broken: they survive full-charge resets and jump by thousands of hours. This is a platform bug, not an app bug.
- Phone configuration: Tesla app background location revoked (≈2026-12-05 02:30Z) and its Bluetooth permissions revoked (≈2026-12-06 evening; Tessie handles the phone key); always-on display off (≈2026-12-06).
- DashKit firmware install through the comma:
  - CANLens #41 (merged ≈2026-12-06 23:54Z), #42 (≈2026-12-07 00:07Z), #43 (opened ≈00:17Z): TCP 62402 with token auth, the "S" handshake, progress view and foreground service.
  - dashkitd.py is edited in place on the C3X and is NOT in git. Backups: dashkitd.py.pre-ota, dashkitd.py.ota-v3.
  - The first install failed (≈2026-12-07 00:31Z): all chunks K-acked, no O line, came back on the old build. Likely a 3 KB lanes_task stack overflow in esp_ota_end.
  - Firmware fix 36429f8 (committed 2026-12-07 01:31Z; 8 KB update task, boot/partition G line, O-line flush, BLE-OTA owner plus 30 s timeout) is MERGED to dashkit-firmware daily `comma-via-dashkit` (PR #14, merge c6e62a3, 2026-12-07 01:38Z). FLASHED by the owner ≈2026-12-07 02:04Z: the DashKit runs "V,Dec  7 2026 01:35:00" (the CI build of 36429f8 on top of 079bf65). Read by the Dispatcher over SSH from dashkitd's 62401 stream at ≈14:55Z: M lines every ~1 s, no FIFO or queue drops, uptime ≈46,258 s.
- Charging "Limited by" (DashPilot #34, opened 2026-12-07 02:33Z, MERGED to daily as a8fbf73 at 02:42Z; APK built, not yet tried in the car):
  - Station flag (0x27D) → Charger.
  - Otherwise, pack current within max(3 A, 2%) of BMS_voltageRegCurrentTarget (0x472) → the battery sets the rate:
    - "Cold battery" when cold, judged by the first source available: BMS_chargeCurrentLimitMode (0x472) == 6; else packTMin (0x332 brick thermistor) more than 3 °C under BMS_activeHeatCellTargetT (0x312 page 1); else heating ≥ 0.5 kW (iOS/Juniper only).
    - Otherwise "Battery".
  - Otherwise → Charger.
  - Removes the 20 °C cut-off and the misleading "Up to 259 kW" (BMS_chgPowerAvailable).
  - Recordings (Download/CANLens/comma on the phone):
    - can-log-comma-2026-12-06-191317: 2026-12-07 02:13–02:16Z.
    - -192735: 02:27–02:32Z; cold release at 02:32:15Z.
    - -194027: 02:40Z, taper.

### Open / to do
1. Dashboard lag (two phones on the DashKit; raised ≈2026-12-05 01:50Z) — awaiting owner approval:
   - Firmware: 1a per-device BLE drop counters; 1b STREAM_PKTS 3→8; 1c latest-value-per-ID; 1d 15–30 ms connection interval; 1e sticky primary plus round-robin.
   - Apps: 2a BlinkerHold 1000→500 ms, Ambient blinker on the lamp phase; 2b lightStatus in the background filter.
   - Then the drive test plan (baseline, iPhone alone, Android foreground, blinker off, wake test).
2. DashKit OTA (open since ≈2026-12-06 23:26Z):
   - 36429f8 is on daily (2026-12-07 01:38Z) and flashed (≈02:04Z, running V Dec 7 01:35:00, owner). Done.
   - Remaining: verify an install through the comma with the new firmware (boot G line, reset reason, running/last_invalid).
   - dashkitd must hold all other writers (sport_kd etc.) during the transfer, wait ≥15 s after the restart, reopen without toggling DTR/RTS, and report the boot reset reason.
   - Optional: short sha in PROJECT_VER and the V line; a release job publishing dashkit-firmware.bin plus .sha256.
3. Put /data/tools/dashkitd.py under version control.
4. Charging limits (raised 2026-12-07 02:15–02:41Z):
   - Map the taper. userChargeCurrentLimitMode looks like 2 = cold, 0 = normal, 3 = "Battery Almost Full" (seen once, at 81%); needs a full-session recording.
   - Follow-up PR for wording that matches the car.
   - The no-mode fallback compares the 0x332 brick thermistor min (41 °C at release, against a 39.25 °C target), not 0x312 BMS_minPackTemperature (35 °C at release), so the 3 °C margin released with the car. It is practically unreachable on the legacy Model Y anyway (the mode comes in the same 0x472 frame as the target). No widening needed unless a car without the mode turns up.
   - Investigate 0x27D CP_dcChargeLimits: one constant frame on all 4 buses, so the station-limit flag is suspect.
5. hephaestusd bug: Panda.can_recv() got an unexpected keyword 'timeout_ms'. Not yet routed.
6. DashPilot: residual Activity leak (2 Activities after recreation); optional upstream PRs a–d; LeakCanary option (b).
7. PocketPilot: coordinated Kotlin bump or close dependabot #226; optional folding of isolated uids in battery_usage.
8. Battery follow-up:
   - Screen-off drain ~92 mAh/h vs ~65 baseline.
   - Confirm the Tesla BLE reconnects stay at 0.
   - Optional Samsung bug report on the batterystats counters.

### Working rules
- Pushes, PRs, merges, deletes and firmware flashing need the owner's confirmation in the owning session; relayed approvals don't count.
- Never put personal details (email, location) in commits or external requests.
