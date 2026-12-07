# HANDOFF — dashkit-firmware (daily branch `comma-via-dashkit`)

For the next agent or model picking this up with no history.

Last updated: 2026-12-07 17:30Z. Times are UTC (YYYY-MM-DD HH:MMZ), taken from GitHub; "≈" marks times taken from session logs or relayed by the Dispatcher.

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
  - Each device has its own pool of `STREAM_PKTS` = 3 packets in flight (8 was tried in `5599e8a` and stalled the other phone's GATT discovery; reverted). When the pool is full, `ble_server_notify_to` returns `ESP_ERR_NO_MEM` and the **rest of that batch is dropped for that device**. On `perf/ble-two-phones` this is counted per device: `Stream handle=N: … sent, … refused (pool full), … failed in the last second` (W, only for a second with a loss) and `Stream handle=N, last minute: …` (I, every minute). The old per-second "Notify failed" line is folded into it.
  - Connection timing (`perf/ble-two-phones`): each 0x4F role write asks for a short interval (15–30 ms) when the device claims and a long one (60–90 ms) when it is read-only (`request_conn_params`); the existing `Interval … ms` CONN_UPDATE line shows what the phone granted. Before, the firmware never asked.
  - The primary (`ble_stream_pick_primary`): among claimed writable receivers, the one that **claimed** last (`claim_seq`, bumped only on unclaimed → claimed), so a resubscribe alone no longer moves it; else the newest writable subscriber; else the newest receiver. Before `perf/ble-two-phones` it was the claimed device that subscribed last.
- **Task layout:**
  - `can_rx`: core 1, priority 10.
  - `can2ble`, `can2usb`, `veh_ctrl`: core 0, priority 5.
  - `lanes`: unpinned, priority 1, 3 KB stack. Keep large work out of lanes.

## TODO (each needs the owner's go-ahead before code, merge or flash)

1. **Verify an install through the comma with the new firmware.** The OTA fix itself was flashed ≈2026-12-07 02:04Z (running V Dec 7 01:35:00, owner); M lines every ~1 s with no FIFO or queue drops at ≈14:55Z.
   - Use dashkitd fixed as described above.
   - Check the boot G line (`boot: reset=… running=… state=pending … last_invalid=…`), the reset reason, and "app confirmed valid" about 10 s later.
2. **Dashboard lag (two phones):** (raised ≈2026-12-05 01:50Z; turn signals ≈02:05Z, speed ≈02:15Z; fix set proposed ≈02:20Z)
   - **Status ≈2026-12-07 17:30Z:** 1a, 1b, 1d, 1e written on `perf/ble-two-phones` (owner's order: Android fix first, then these). Host tests pass (`tools/test/run_can_host_test.sh`, new `claimed_primary_is_sticky`). Not built with ESP-IDF here (no toolchain): needs the CI build (workflow_dispatch on the branch, after the owner's OK to push), then the owner's OK to flash. Not visible to the app yet (1a is serial log only).
   - 1a. ✅ (code) Per-device counters for NO_MEM drops and notify failures, logged per second when something is lost and per minute in total. Do this first on the car: it proves or disproves the cause on one drive.
   - 1b. ❌ **Reverted** (`fix/ble-stream-pool-3`). With `STREAM_PKTS` 8 (firmware 0.3.2, `536c972`, flashed ≈2026-12-07 17:10Z) Android's GATT discovery stalled forever (link and encryption fine, no MTU exchange, "Connecting to DashKit…") while the iPhone streamed. Suspected cause: each 512-byte notify is split into ACL fragments allocated from NimBLE's shared msys pool, which also carries ATT responses; 8 packets in flight per device let one streaming phone hold the whole msys pool, so the other phone's discovery responses could not be allocated. Not proven (no msys counters). Any deeper queue needs headroom reserved for ATT (msys sizing or a cap on fragments in flight) and a two-phone connect test before merging. Rollback image (the last good build, `36429f8`, sha256 `de79b5a9…`) is the artifact of run 47729642072.
   - 1c. Keep the latest frame per (bus, id) for a full device and send it first next batch, instead of dropping. Not done; decide after 1a's numbers.
   - 1d. ✅ (code) Connection parameters by role on each 0x4F write: claimed 15–30 ms, read-only 60–90 ms, latency 0, timeout 4 s; result in the CONN_UPDATE log.
   - 1e. ✅ (code) Sticky primary: the last claim wins, a resubscribe does not. Round-robin send order not done (the primary-first order costs microseconds; pools are per device).
   - Acceptance on the car: with the iPhone in use and the Android phone in the background, the serial log shows the iPhone's handle as primary, `Interval 15/30 ms` for the iPhone and 60–90 ms for Android, and no or rare `refused` lines for the iPhone; the owner reports no lag.
   - Update ≈2026-12-07 16:40Z (owner: "why is it lagging on my iPhone"): since DashPilot's boot / link-service fix (dashpilot `60c7d12`, 2026-12-07 13:56Z) the Android phone holds its DashKit link permanently (headless session, autoConnect), so the two-phone case is now **constant**, not occasional. Lag was first raised ≈2026-12-05, before that fix, so the fix does not create it but removes the times it went away. Both apps claim by default (0x4F 00, "DashKit controls the car" on), so `ble_stream_pick_primary` makes the newest subscriber primary: a background Android reconnect takes primary (and the diagnostic records) from an iPhone in active use. Per-device pools mean the Android link does not drop the iPhone's packets directly; the iPhone's own 3-packet pool and radio time shared with the second link (Android asks for LOW_POWER while in the background) are the suspects. 1a proves it. App-side counterpart: dashpilot HANDOFF TODO 0d.
   - Quick A/B for the owner: tap **Stop** on the Android "DashKit" notification (or turn Bluetooth off on the Android phone), then compare the iPhone dash; reopen DashPilot on Android afterwards to restore the link.
   - Drive test plan:
     - Baseline with both phones.
     - iPhone alone.
     - Android in the foreground.
     - Blinker turn-off: Ambient vs Sport.
     - Wake the phone and signal immediately.
     - Capture the DashKit USB log each time.
3. **Version identity:** (raised ≈2026-12-06 23:30Z) set `PROJECT_VER` to the short sha (CMake `git describe`) and append it to the V line.
4. **Release job:** (raised ≈2026-12-06 23:30Z) publish `dashkit-firmware.bin` plus `.sha256` (tag or a rolling "daily" release) so dashkitd and CANLens can fetch a stable URL. Today only 14-day Actions artifacts exist, plus a stale `test-build` release from October.
5. (raised ≈2026-12-07 02:22Z) Check whether the firmware sends or echoes `0x27D` (CP_dcChargeLimits). Recordings show one constant frame, identical on all 4 buses, for minutes. Find out what sends it.
6. (raised ≈2026-12-07 16:39Z, low priority) **Back off the unpaired Tesla client log.** `tesla_ble_client.c` `client_task` logs `no enrolled Tesla key/link yet; waiting for pairing` every `NO_KEY_DELAY_S` (10 s) while no key is enrolled: expected behaviour, only noise (≈360 lines/h). Acceptance: logged once on entering the no-key state (and again only when that state changes), polling unchanged.
7. (raised ≈2026-12-07 16:39Z) **Log the peer on a successful BLE connect.** `ble_server.c` `BLE_GAP_EVENT_CONNECT` logs only failures, so a serial log cannot tell which phone is `handle=2` vs `handle=3`. Acceptance: one INFO line per connect with the handle and the peer identity address (last 2 bytes are enough, keep the rest out of logs).

Serial log reading, owner's paste ≈2026-12-07 16:39Z (DashKit uptime ≈14.5 h), checked against the code:
- Two links (keepalive pings on handle 2 and 3) are two different phones (the owner's two-phone setup, TODO 2), not a double link from the DashPilot boot fix: Android multiplexes every GATT client of one app or phone over a single LE link, so the headless session and the app's own session cannot show up as two handles.
- `Connection 3: read_only=0 claimed=1 compact=1` is printed on each `0x4F` (role) or `0x52` (compact) write. Logged twice with compact already 1 means the app re-sent its per-connection settings on the same link (it sends role, filter, compact after each CAN subscription); harmless and idempotent.
- The 58-byte, 13-entry filter on handle 3 is DashPilot's **background** filter (`isBackgroundMessage`): bus0 DI_systemStatus 0x118, DI_speed 0x257, DI_locStatus/DI_state 0x286, DAS_status2 0x389, DAS_status 0x399, UI_status2 0x3DF; bus1 BMS_status 0x212, VCSEC_TPMSData 0x219, UI_rangeSOC 0x33A, BMS_energyStatus 0x352, DI_odometerStatus 0x3B6, COMMA_status 0x7F0; bus2 (party) 0x286 for the comma cruise stalk. So handle 3 is a phone in the background or the headless session, as expected.

## Build, test, flash

- **CI:** `.github/workflows/build.yml` runs on pull requests (and on `main` pushes and `workflow_dispatch`), not on pushes to daily. To build a branch, open a PR or run `gh api -X POST repos/ehoeve786/dashkit-firmware/actions/workflows/build.yml/dispatches -f ref=<branch>`. The artifact is `build/dashkit-firmware.bin`, the app-only image that OTA wants.
- **Firmware file:** **Always send the owner the `.bin` file itself** after every green firmware build (owner's standing instruction, 2026-12-07): download the CI artifact `dashkit-firmware-<sha>` (`gh api repos/ehoeve786/dashkit-firmware/actions/artifacts/<id>/zip`), unzip, and send `dashkit-firmware.bin` renamed `dashkit-firmware-<shortsha>.bin` with its sha256, plus the run and artifact links. Never flash without the owner's word. The artifact zip is served from an Azure host (`productionresultsNN.blob.core.windows.net`); if the proxy blocks it, name the host so the owner can allow it.
- **Local build:** needs the ESP-IDF submodule (`git submodule update --init --recursive`, then `./esp-idf/install.sh esp32s3`, then `. ./esp-idf/export.sh`), then `idf.py build`. Cloud sessions have no toolchain, so rely on CI there.
- **Host tests:** see the `test` job in build.yml (Tesla crypto, mbedTLS 3.6.2).
- **Flash:**
  - USB: `idf.py flash monitor`.
  - BLE OTA: from the DashPilot app.
  - Through the comma: dashkitd's `O,` path, with the constraints above.
  - Flashing always needs the owner's word.

## Related repos

- **DashPilot** (`comma-via-dashkit`): the phone app that receives the BLE stream. It also sends BLE OTA (use it for installs) and sets the CAN filter. App-side lag fixes 2a/2b and the charging "Limited by" logic live there.
- **dashkitd.py on the C3X** (not in git): it drives the USB OTA path (`O,`/`K`/`O,ok`). During a transfer it must hold every other writer (sport_kd etc.), wait at least 15 s after the restart, and reopen without toggling DTR/RTS.
- **CANLens:** its #41–#43 implement the comma install path (TCP 62402 to dashkitd). Its CAN recordings are the way to check bus behaviour (e.g. 0x27D).

## DashKit Firmware Bot work log

Times in this section are America/Vancouver (Pacific). Commit times are `git show` committer dates. Rows with no SHA use the date of the work only.

| Date | What | Branch | SHA |
|---|---|---|---|
| 2026-12-01 | Review of `main`. Findings: #109 pairing-cancel race, #115 wiper_off missing freshness, #114 signal_off stale lamp state, #101 can_filter publish barrier, stale README. | `main` | [026d3cf](https://github.com/ehoeve786/dashkit-firmware/commit/026d3cfe488bcac5719010ae0212bce3bd8069d4) (committed 2026-11-28, 2:08 PM) |
| 2026-12-01 | Synced fork branches with upstream. | | |
| 2026-11-30, 10:45 AM | Fix: pairing-cancel race, stale wiper-off and signal-off gates, can_filter publish barrier. Host tests passed. No `idf.py` build, no on-car test. | `fix/review-stale-state-and-pairing-cancel` | [2084485](https://github.com/ehoeve786/dashkit-firmware/commit/2084485258e28c4200325e477bbf8de9e9700b1e) |
| 2026-12-06, 1:21 PM | That fix branch was later rewritten by others. Current tip: | `fix/review-stale-state-and-pairing-cancel` | [1573450](https://github.com/ehoeve786/dashkit-firmware/commit/1573450c196f7e0bdbc4e90f586d12a93e260306) |
| 2026-12-01, 10:04 AM | Added `AGENTS.md`. The branch was later deleted from the fork; the commit remains. | `wifi-stream` | [87be842](https://github.com/ehoeve786/dashkit-firmware/commit/87be8420a79389453a46a6ddf43e5b4238af98be) |
| 2026-12-01 | Added `AGENTS.md` to the other fork branches, then removed it from the three branches that head open upstream PRs (#111, #103, #121) by force-pushing each back to its prior tip. Rule since then: never touch branches that head open upstream PRs. | `fix/ota-owner-conn`, `fix/ble-state-host-task`, `ble-multi-device` | restored to [6d70d5d](https://github.com/ehoeve786/dashkit-firmware/commit/6d70d5d77cfc9977cbc8b98b766165b3179a2aa5), [de898a7](https://github.com/ehoeve786/dashkit-firmware/commit/de898a7b6ee09ee7d622f0a7afc2100dcf697ba6), [c4ebc5d](https://github.com/ehoeve786/dashkit-firmware/commit/c4ebc5d02db42348d56bd9d76836d67018404ebb) |
| 2026-12-03 | Home Assistant security assessment and tiered command policy. Analysis only, no code. Key points: no IP stack in the firmware; a bonded BLE device has full control; unsigned OTA; no secure boot or NVS encryption; raw CAN TX via `host_tx` on `wifi-stream`. Recommendation: a gateway with an opcode tier table (Drive / Park-only / blocked), HMAC and nonce, an arm step, rate limits, fail-closed. | | |
| 2026-12-07 | Read-only PR, review, and CI triage. #121 has 3 unanswered wpmed92 comments; the PR heads were rewritten on 2026-12-06 by others; the PRs are 2 behind upstream `main`. | | |
| 2026-12-07 | Read-only review of this file. TODO 5: `0x27D` is `APS_eacMonitor` (`dbc/bus_1_tesla_vehicle.dbc`:702–705), sent by the car, not by this firmware. TODO 3, 6, and 7 confirmed not done (`tesla_ble_client.c`:356–357, `ble_server.c`:447–449). | `comma-via-dashkit` | |
