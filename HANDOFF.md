# HANDOFF — dashkit-firmware (daily branch `comma-via-dashkit`)

For the next agent or model picking this up with no history.

Last updated: 2026-12-09 23:45Z. Times are UTC (YYYY-MM-DD HH:MMZ), taken from GitHub; "≈" marks times taken from session logs or relayed by the Dispatcher.

Read `AGENTS.md` too: it describes the code layout. It was written on `wifi-stream`, the branch the DashKit ran until 2026-12-07.

## comma "plannerd not running" alerts (2026-12-09, read-only on the C3X over SecureRemote)
**Not the DashKit.**
- The alert is `critical_service_unresponsive` for `longitudinalPlan` / `radarState`. Its rate was the same as on Dec 8, about 2–4 per 10 min while driving, until 19:00 UTC (11–12 per 10 min).
- The `iq_stall_trace` events (plannerd 164, radard 181 since 14:00 UTC) show both main threads idle in `messaging.update`, starved about 400–500 ms. They wait for input; they are not busy.
- That rise starts at 15:50 UTC, which matches no firmware flash (7bbbc4b ≈15:05, c0a16e0 ≈16:55 UTC). Today's firmware only cut USB traffic to dashkitd (bus 1 dropped).
- `iqmodeld_dropped_frames` (≈2 s, ≈220 frames, `prepare_only=1`) is the model warm-up at each start, not mid-drive.
- **Likely cause: memory growth with comma uptime.** The C3X has run since Dec 8 16:28 UTC with no reboot. `low_memory_snapshot`: Dec 8 20:39 iqmodeld 473 MB, ui 320 MB; Dec 9 19:37 iqmodeld 592 MB, ui 417 MB. Memory is 96% used, 318 MB available, no swap, load ≈6.
- dashkitd is not in the top-5 RSS (all ≥100 MB).
- Its CPU could not be measured: the `iq` SSH user is in its own PID namespace (`ps`/`top` show only its own processes), and there are no rlogs (`procLog`) since Dec 4.
- Proposal: reboot the comma and compare the alert rate on the next drive. If it drops, it is IQ.Pilot memory growth, not DashKit. To measure dashkitd while CANLens records, a root or adb shell on the C3X is needed (`top -b -n1 | grep dashkitd`).

## c0a16e0 on the car (2026-12-09 09:58–10:07 MST, `can-log-comma-2026-12-09-095852`, read by the Dispatcher)
Build `V,Dec 9 2026 15:42:58` (no bus 1 to the comma + usb_link split + C3X tap gate).
- Boot line OK: `reset=3 (sw) prev_uptime=6450s running=ota_0 state=valid`, the OTA restart after ≈1 h 47 min on 7bbbc4b.
- The boot line was logged again at 10:03:39 when the comma came back. The comma went offroad at 10:01:04, and both its own log and the DashKit USB log are silent until 10:03:39 (137 s for the comma). Uptime is continuous, so it was not a reset.
- Comma frame-line write drops (`M,` field 10): +7 in ≈8 min (7bbbc4b: 65 in ≈2.5 min), so ≈30× fewer with bus 1 off the USB link.
- `usb_log … buffer full`: 3 in 8 min, all within 90 s after the comma's 137 s pause (the comma starting back up after the stop); one bus1 health line was lost.
- Heap 78 free / 74 lowest / 31 largest block KB.
- Health 0 errors; stall last minute 1–3 ms, since boot 4–6 ms.
- Stream ≈2,740–2,790 sent/min per phone, 0 failed / 0 lost. The second phone reconnected ≈10:03 (handle 3 → 2; likely the new APK install).
- Kick-down: 5 START/STOP pairs, every STOP logged.
- can3 (DashKit bus 0 via dashkitd) in the comma CAN log: 848,221 frames, ≈2,400/s while the comma was up (the `M,` line says ≈2,440 fps on bus 0). Its only long gap is the comma's own 136 s pause (10:01:23–10:03:39; panda can0/can1/can2 have the same gap). That was the owner out of the car: DI_gear R→D→P at 10:01:04.7 (the comma went offroad at 10:01:04), driver door OPENED 10:01:14.0, gear SNA 10:01:17.6; back at 10:03:39.5 (door CLOSED, D). The same sequence ends the recording (P 10:06:48, door 10:06:55, SNA 10:06:57). Outside it: 6 gaps over 200 ms (panda can0: 7) and one of 2.5 s, which is the end of the recording, so it is complete. Read on the phone: PocketPilot `shell_exec` (shell user) can read CANLens's files where Termux can't; copy to a scratch folder, then `zstd -dc` in Termux. Re-checked 2026-12-09 23:10Z from the canlens-logs `recordings` release copy (`can-log-comma-2026-12-09-095852.log.zst`, asset 857676105, sha256 `0d9f9ea4…16c4`): the same 848,221 can3 frames, 16:58:52.7–17:07:02.2 UTC (09:58–10:07 MST), ≈2,460/s outside the pauses (1,733/s over the whole file). Gaps over 1 s: 5.6 s at 10:01:17.5 (gear SNA, owner leaving), the 136.4 s comma pause, 2.5 s at the end; 5 others between 0.2 and 1 s. Panda can0/can1/can2 pause at the same times, so these are the car and the comma, not the DashKit link.
Next: watch a longer drive; leave the residual buffer-full drops unless they show up outside comma restarts.

## Simplify status (authoritative, 2026-12-09 23:30Z)

| Group / item | Repo | Status |
|---|---|---|
| Review pass | app | done `18686f6` (Home Assistant tap watcher, DashKit lookup, derivable state) |
| Review pass | firmware | done `8d36b6d` (one BLE record writer, one frame-line parser, dead code) |
| 1: comma presence from DASHKIT_comma, read state only when shown, CAN filter probe once | app | done `08ea47a` |
| 1: DASHKIT_status module (comma bit), per-user diag switch, no packet for a full device | firmware | done `3da7b6c` |
| 1 deferred: iOS copies the whole state on every packet (`bridge_decode_ble_packet` fills `BridgeCarState` each call) | app (iOS) | **open** (needs Xcode / iOS CI) |
| 2(a) BLE packet parsing + id pre-filter in the C++ bridge (iOS gets the pre-filter) | app | done, PR #35 merged `c881785` |
| 2(b) module that owns DASHKIT_status | firmware | done `3da7b6c` (same as group 1) |
| 2(c) USB serial protocol out of can_manager (`usb_link.c`) | firmware | done `d071d3c`, merged `c0a16e0` |
| 2(d) one CarState field table + Kotlin/Swift generator | app | done `cdaaf36`, merged `02c1d3a` |
| 3: gate the C3X tap on a USB listener | firmware | done `ddb0403`, merged `c0a16e0` |
| 3: NimBLE Service Changed instead of the build-id GATT check | firmware | **open** (risky; build-id check works) |
| 3: one idle mechanism for automations and injector tasks | firmware | **open** |
| 3: timer-callback SPI reads into the RX task | firmware | **open** (health lines show no impact) |
| 3: Sport records in the bridge (so iOS gets them) | app (iOS) | **open** |
| 3: iOS duplicates (`VehicleControl.payload`, finger-action helpers) | app (iOS) | **open** (needs Xcode) |
| 3: upstream names (`subscribeWithRetry`, the "DashKit" constant) | app | left as is by design (review: leave) |

None of the open ones was skipped by an owner decision; they were deferred as "leave unless something forces it" (group 3) or for lack of Xcode (iOS).

## Simplify groups 2 and 3 (numbering from the 2026-12-09 03:59Z session, relayed by the Dispatcher)
Group 2, "fold into the upstream PR work": (a) BLE packet parsing into the shared C++ bridge, which also gives iOS the id pre-filter [app]; (b) a module that owns DASHKIT_status [firmware, done in group 1, 3da7b6c]; (c) the USB-serial protocol out of can_manager [firmware]; (d) one list of CarState fields [app; changes upstream's structure, so ask the maintainer first].
Group 3, "leave unless something forces it": NimBLE Service Changed [firmware, risky; the build-id check works]; one idle mechanism for automations [firmware]; timer SPI reads into the RX task [firmware; health lines show no impact]; gate the C3X tap on a USB listener [firmware; low value]; Sport records in the bridge [app; iOS]; iOS duplicates [app; needs Xcode]; upstream names (subscribeWithRetry, the "DashKit" constant): leave.
Owner asked 2026-12-09 to do groups 2 and 3. Done so far: 2(c) on `refactor/usb-link`: `usb_link.c` takes the protocol, lanes task, USB update and metrics; can_manager.c 503 → 188 lines; behaviour unchanged except the log tag of the USB update lines (`usb_link:` instead of `can_mgr:`). Local build and CAN host tests pass. Group 3 "gate the C3X tap": done in the same branch (the chassis frames the comma always gets are queued only while `usb_link_listener()`; nobody reading means they were written and dropped). Merged into daily as `c0a16e0` and on the car since then.

## Comma-side check (2026-12-09 15:30Z, read-only over SecureRemote `C3X`)
- `dashkitd` (`/data/tools/dashkitd.py`, started by IQ.Pilot `process_config.py` as `NativeProcess("dashkitd", "/data/tools", …)`): the reader is a forked Python process at nice 0 (the main loop sets nice 10 for itself only). It `select`s on the port, `os.read`s up to 64 KB, regex-parses the lines and, while CANLens has a TCP client on 62401, sends `L,1` once a second.
- `L,1` sets `s_host_all` on the DashKit, so **both whole buses** go to USB: ≈2,500 + 2,800 frames/s, ≈130 KB/s. My earlier "≈9 KB/s" figure was wrong; that is the rate with no recording. At that rate 16 KB lasts ≈0.1 s, so an ordinary Python/scheduler hiccup on the comma (load ≈5 on 8 cores) fills it.
- `dashkitd` keeps only `A,0` (→ `can3`) and `E,0/E,1` (`CANPILOT_BUS`). Every `A,1` line (DashKit bus 1) is read and thrown away. The comma's panda already has that bus: in `can-log-comma-…071700`, 0x334 and 0x118 are on panda `can0`/`can1`/`can2`.
- Done on `perf/no-bus1-to-comma` (owner OK 2026-12-09): with the comma up, stop queueing bus 1 to USB (`can_manager.c` line ~233: `s_c3x_all[1]` false while `s_c3x_up`; keep it for a CanPilot phone on USB). That halves the USB load, so the buffer should stop overflowing, and nothing the comma uses is lost. BLE is unaffected (`s_c3x_all` only feeds `c3x_queue`). Local build and CAN host tests pass. On the car: during a recording, `usb_log … buffer full` and the `M,` field 10 (write drops) should stay at or near 0, and bus 0 must still reach CANLens as `can3`. Comma-side alternatives: lower nice / SCHED_FIFO for the reader (needs root or a change to the manager entry), or read more per wakeup.

## 7bbbc4b on the car (2026-12-09 08:08–08:10 MST, `can-log-comma-2026-12-09-080827`, ≈2 min, read by the Dispatcher)
- Boot line OK: `reset=3 (sw) prev_uptime=1040s running=ota_1 state=valid … V=Dec 9 2026 15:05:46`.
- Heap: free 78 KB, lowest 74 KB, largest block 31 KB (as predicted; plenty).
- Health clean (bus0 2/2 ms, bus1 1/1 ms); Stream 0 failed/0 lost.
- **The 16 KB buffer did not stop the losses:** 3 `1 log lines lost (0 busy, 1 buffer full)` in 2 min, at times that are not on the minute. And the comma frame-line write drops (`s_c3x_wdrop`, the 10th field of the `M,` line) were 65 at about 2.5 min uptime (earlier logs: 0/16/45). So the USB TX buffer fills up whatever its size: the reader on the comma (dashkitd) stops reading for a while. ≈9 KB/s of frame lines means a 16 KB buffer only fills if the reader pauses for about 1.5–2 s. The fix belongs on the comma side (why dashkitd pauses), not in more DashKit RAM. Frame-line drops matter more than log lines: those are the chassis frames the C3X can't see itself. Open: whether to keep 16 KB (harmless, lowest heap 74 KB) or go back to 8 KB; and look at the comma's own log for CPU/IO stalls at 08:08:56, 08:09:31, 08:09:47.
- CANLens uploads to the canlens-logs `recordings` release stopped after 071700 (release last updated 14:17Z, 255 assets); 073455, 075042, 080827 are on the phone only (each folder still holds its 3 files). The phone has had no Wi-Fi since (mobile data plus its hotspot for the comma), so they are most likely waiting for Wi-Fi; check again once the phone is home.

## 75da555 on the car (2026-12-09 07:50–07:56 MST, `can-log-comma-2026-12-09-075042`, read by the Dispatcher)
- Line 1 `diagnostic records on (usb switched on)`, line 2 `boot: reset=3 (sw) prev_uptime=970s running=ota_0 state=valid … V=Dec 9 2026 14:47:28, 19205 ms ago`: OTA restart, no rollback.
- bus0 health `stall max / last minute`: 17/17 in the first minute, then 17/1–3. The 17 ms is a one-off at boot, so the "stall" question is settled. bus1 2/1–2. 0 SPI errors, 0 overflows, TEC/REC 0.
- Stream: ≈2,730–2,800 sent/min per phone, 0 failed, 0 lost, 30 ms, msys 72/72 (15 held back once in the first minute).
- `usb_log`: 4 in ≈6 min, all `1 log lines lost (0 busy, 1 buffer full)`. The lock wait removed the busy drops. What's left is the USB TX ring buffer (8 KB, `can_manager.c` driver install) being full at the minute summaries, when the log burst meets ≈350 frame lines/s to the comma. Owner chose the larger buffer: branch `perf/usb-tx-16k-and-heap-line` makes the TX buffer 16 KB (runtime free heap was ≈86 KB per the `M,` lines, so ≈78 KB after) and logs `heap: free N KB, lowest N KB, largest block N KB` once a minute to confirm the margin on the car. Local build and CAN host tests pass.

## 2638fcd on the car (2026-12-09 07:34 MST recording, read by the Dispatcher); branch `perf/log-lock-wait-and-minute-stall`, merged `75da555`
Verified: line 1 `diagnostic records on (usb switched on)`, line 2 `boot: reset=3 (sw) prev_uptime=1140s running=ota_1 state=valid … V=Dec 9 2026 14:20:17, 42733 ms ago`: the OTA restart after 19 min on 41d08cb, no rollback. Stream 0 failed/0 lost; bus health 0 errors.
- `usb_log: 1 log lines lost` about once a minute (8 in ≈5 min); a bus0 health line was one of them. The minute summaries (two Stream lines, two health lines) come from different tasks within ≈1 ms, and the lock was taken with 0 wait, so one of them was dropped. The branch waits up to 2 ms for the lock (skips at once for a log from inside the hook) and splits the count into `busy` / `buffer full`.
- bus0 `stall max 18 ms` (bus1 1–2): that figure is the maximum since boot, not the current state. Similar values were seen at other boots on older firmware (3da7b6c after its mid-drive reboot: 13–15 ms; 41d08cb at 07:17: 19/18 ms), always with 0 overflows. The likely cause is a one-off stall during boot (flash writes such as NVS/otadata stop code running from flash on both cores), not a regression from the log changes, which touch no CAN path. Not proven. The branch adds `last minute <ms>` to the health line, so the running state is visible.
Local build and CAN host tests pass.

## 41d08cb flashed (≈2026-12-09 07:15 MST); boot line also on recording start (branch `fix/boot-line-on-record`, merged `2638fcd`)
Running V,Dec 9 2026 14:11:14. Recording `can-log-comma-2026-12-09-071700` begins `(113152) can_diag: diagnostic records on (usb switched on)`: fix (c) works. No `boot:` line: the comma was heard (and got it) ≈113 s before CANLens began saving. So the boot line is now also logged again each time diagnostic records switch on for a user (`can_diag_set` → `usb_log_banner_again`); `usb_log_listener_up` is renamed to that. Local build and CAN host tests pass. Until it is flashed, unplugging and replugging the comma USB during a recording makes 41d08cb log the boot line. CANLens uploads finished recordings to the canlens-logs `recordings` release and deletes them from the phone; Termux on the phone sees the recording folders as empty.

## fix/usb-log-boot-and-drops (2026-12-09, owner OK to fix; merged `41d08cb` and flashed)
Fixes (a)–(c) from "First drive on 3da7b6c". (a) `main.c`: boot line now `boot: reset=N (name) prev_uptime=<s>|lost … V=…, <ms> ms ago`, logged at boot and again on the esp_timer task each time the comma or a USB host is first heard (`usb_log_set_banner`, triggered from the lanes loop's 100 ms block). `prev_uptime` is saved every 10 s in RTC no-init memory: a number after a panic, watchdog or software reset, `lost` after a power loss. (b) `usb_log.c`: a line not copied because the lock was busy or the USB buffer was full is counted; `G,usb_log: N log lines lost` precedes the next line. (c) `can_diag.c`: `diagnostic records on|off (app|usb switched on|off)` on every switch change. Local `idf.py build` OK (0xad630 bytes), CAN host tests pass. On car: the first `boot:` line in a CANLens log names the reset reason; after the next unexplained reboot, read `reset=` and `prev_uptime`.

## First drive on 3da7b6c (2026-12-09 05:55–06:55 MST, CANLens `dashkit-log-2026-12-09-055548.log`, read by the Dispatcher)
Passes: every Stream minute 0 failed/0 lost (msys 72/72), bus health 0 errors (stall max ≤15 ms), no TX 0x334 after any STOP, both phones re-encrypt in <0.5 s after the reboot. Comma badge checks (2–3) need the owner's eyes: the DashKit log has no comma lines.
1. **Reboot at 06:39:44 after 5,577 s uptime, reason unknown.** The USB log copy (`usb_log.c`) writes only while `can_manager_usb_listener()` is true, i.e. after the C3X's first status line (≈400 ms after boot). So the `boot: reset=…` and `reset reason=` lines are never sent over USB, and nothing records why it reset. Nothing in the last 1.5 s before the reset looks wrong (STOP injection at 06:39:41.157, last line 06:39:42.650). Open: a crash or watchdog (RTC memory survives) or a power cut (RTC memory lost). The comma's own log (`comma-log-2026-12-09-055548.log`) runs on with no gap from 06:39:35 to 06:39:46 (1 Hz device/pandas lines, ≈10–11 W); the only change is panda 0 bus 1 errors 50→56 at 06:39:45.368, matching the DashKit's MCP251xFD init and loopback self-test. So it was not a shared power cut: most likely a DashKit crash or watchdog reset (a power dip on the DashKit alone is not ruled out). Fix (a) is needed to tell which next time. (2026-12-09: fix (a) merged `41d08cb`; the boot line now reaches USB, so the next reset will show its reason. This reset stays unexplained.)
2. **"pedal 30% < 30%" with no STOP (06:40:20.576): a log line lost, not a logic bug.** `on_pedal_frame` logs that line only while `s_active` and calls `stop_injection` right after, which always logs STOP; no other path clears `s_active` without its own STOP line. Injection did stop (no TX until the next START at 06:40:49). The USB log copy drops a line silently when another task holds the line lock (`xSemaphoreTake(s_lock, 0)`) or the USB TX buffer is full (`usb_serial_jtag_write_bytes(…, 0)`). Here the injector's `TX 0x334` log on core 0 most likely raced it.
3. **Diag records on→off→on 166 ms apart (05:56:51.581/.747): expected with per-user bits.** The app turned its bit off (now 0, "off"), then the USB bit came on at the next 100 ms sample: `s_host_all` (a `L,1` whole-bus request from the comma/CANLens) or an armed host. Not a bug if CANLens started a comma whole-bus recording then; unconfirmed.
Proposed fixes (need the owner's OK; none made): (a) log the boot line again once the USB listener first appears, plus a "previous uptime" kept in RTC no-init memory and updated every minute (non-zero after a crash/WDT, zero after a power cut); (b) count USB log lines dropped and report the count in the next line written, so gaps show in the log; (c) optionally log which user turned diag records on/off (`by app` / `by usb`).

## In-car checklist: firmware 3da7b6c + DashPilot 08ea47a (installed ≈2026-12-09 13:50Z)
New on the device since 36429f8: encrypt-on-connect, build id service, control write-no-rsp, bus health line, kick-down release fix, simplify, DASHKIT_status comma bit. Record with CANLens so the full log lands in `dashkit-log-<time>.log`.
1. Boot: `boot: reset=… running=ota_X state=… V=Dec  9 2026 …` (the date of the installed build). After 10 s nothing rolls back. A second boot line with `last_invalid=ota_X` means the new image was rolled back.
**Status (2026-12-09 23:45Z):** item 1 seen OK on every 2026-12-09 boot line (latest c0a16e0: `state=valid`, no `last_invalid`); items 7 and 8 seen OK in the c0a16e0 car check (health 0 errors, stall ≤6 ms; stream 0 failed / 0 lost); items 4, 5 (kick-down: every STOP logged, but `TX 0x334` after STOP not checked explicitly) and 6 have no recorded result yet.
**Result (owner, 2026-12-09, firmware c0a16e0 + app 02c1d3a): items 2–3 PASSED.** Cruise engaged: badge EXPERIMENTAL; comma unplugged → TACC; plugged back → EXPERIMENTAL; each change under 1 s.
2. Comma plugged and running: the Sport dash shows comma mode (engagement comes from `selfdriveActive`, cruise shows personality) within ≈1 s.
3. Unplug the comma, or turn it off: within ≈2–3 s the dash goes back to Autosteer/TACC mode. Plug it back in: comma mode returns. Repeat once.
4. Diagnostic records: turn the app's CAN log on, then off: one `diagnostic records on`, then one `… off` line. With the comma plugged in, its USB toggle must not switch off the app's records (each user has its own bit now).
5. Kick-down in Drive: `START injection` while past the threshold; after `STOP injection (pedal released)` no `TX 0x334` line follows.
6. Connect: `Encryption change: status=0` within ≈100–300 ms of each `Connected`. No pairing prompt and no disconnect on either phone.
7. Health: once a minute per bus, `mcp251xfd: busN health: spi errors 0, overflows 0, TEC 0, REC 0` (stall max under ≈20 ms).
8. Stream: the `Stream handle=N, last minute:` lines show 0 failed and 0 lost; dashes don't lag.
Logs to pull: the CANLens `dashkit-log-<time>.log` for the drive; `dumpsys activity services com.softwiredtech.dashpilot.debug` and `dumpsys activity exit-info com.softwiredtech.dashpilot.debug` (app logcat lines don't show on this phone).

## Simplify review (2026-12-09)
8d36b6d: one BLE record writer (`put_record`), dead `ble_stream_build` and `ble_server_notify_max` removed, `host_frame_parse` shared by "T" and "C" lines, `firmware_update(size, read)`, `enqueue_stamped`. Host tests pass; ESP-IDF build only in CI. Group 1 (next commit): `dashkit_status.c` owns DASHKIT_status (preheat, kick-down, and new bit 2 = comma link, replacing the all-zero 0x7F0 marker; needs the matching app); `can_diag_set(who, on)` bits instead of save/restore; packets not built while a phone can't take them (`ble_server_can_notify`). Not car-tested yet: check the comma badge with the comma plugged and unplugged. Deferred: a `usb_link` module out of can_manager; one idle mechanism for automations/injectors; gate the C3X tap on a USB listener; timer-callback SPI reads into the RX task; NimBLE Service Changed instead of the build-id GATT cache check.

## Kick-down: no Sport frame after release (2026-12-08)
A car log showed `TX 0x334 BF …` 1 ms after `STOP injection (pedal released)`: the injector checked `s_active`, then waited for the car's frame and sent. It now checks again right before sending (516c026). Same pattern exists upstream (#128 code): small PR candidate after a car test. CANLens now saves the full DashKit log per recording as `dashkit-log-<time>.log` (CANLens #52, build 0.1.383), because its log view drops lines.

## Branches and what runs where

| Branch | Role |
|---|---|
| `comma-via-dashkit` | Daily branch. Merge fix/feat/perf branches here, and only with the owner's go-ahead. Tip: see `git log origin/comma-via-dashkit`; at the 2026-12-09 23:45Z review it was `6469340`. |
| `wifi-stream` | Older working branch. The DashKit ran `0302287` (committed 2026-12-03 22:45Z, boot "V,Dec  3 2026 22:46:48") from it until the flash on 2026-12-07. |
| `main` | Upstream mirror (softwiredtech/dashkit-firmware). Never commit here. |

**On the DashKit now (2026-12-10, owner): `79567d3`** (msys guard on MSYS_1; app `39301da` installed with it). A day of use with clean logs gates the force push of the six upstream PR branches (see "Upstream PR branches" below). Checks: boot `V=… 79567d3`, no `last_invalid`; per-minute `Stream` lines keep MSYS_1 free well above 0, `failed`/`lost` 0; both phones stream without stalls.

**Before that (2026-12-10, owner): `03b507c`** (`V,Dec 10 2026 03:46:55 03b507c`), installed through the comma: `fw_update: verified, next boot: ota_1`, clean boot, "DashKit firmware ready". The comma install path works again on this build. CANLens's install dialog still showed a false "went back to its old firmware": its `EspImage.sameBuild` compares the whole V text, which now ends in the commit, and its `FirmwareLog.BOOT` no longer matches the new boot line (`(name) prev_uptime=…`, `, n ms ago`). Handed to the CANLens session 2026-12-10 (fix in CANLens, not here). On-car checks for 03b507c: still to do.

**Before that (2026-12-09, owner): `c0a16e0`**, boot `V,Dec 9 2026 15:42:58` (its CI build ran 15:42:02–15:43:14Z, the only build in that window), **installed through the comma** (dashkitd USB `O,` path). Daily commits after `c0a16e0` are docs-only as of 6469340. History: `36429f8` ("V,Dec  7 2026 01:35:00", the OTA fix) was flashed ≈2026-12-07 02:04Z; on 2026-12-09 the device ran 3da7b6c, 41d08cb, 2638fcd, 75da555 and 7bbbc4b before c0a16e0 (see the car-check sections above).

## What was done

- **2026-12-07 01:38Z — PR #14, merged as `c6e62a3` (branch `fix/usb-ota-stack-and-boot-log`, commit `36429f8`): USB and BLE OTA hardening.**
  - Commit `36429f8`: 2026-12-07 01:31Z. PR opened 01:37Z, merged 01:38Z. Owner approved the change ≈01:20Z and the merge ≈01:37Z.
  - Why: the first install through the comma (≈2026-12-07 00:31Z) (dashkitd → USB serial) acked every chunk, then sent no `O,` line and rebooted onto the old build. The likely cause is a stack overflow: the update ran in `lanes_task`, which has 3 KB of stack, and `esp_ota_end` → `esp_image_verify` needs more than that. A crash before `esp_ota_set_boot_partition` leaves the old slot selected. Panic and bootloader output go to the UART, so the USB host saw nothing.
  - `usb_flash()` (then in `main/can/can_manager.c`; since `d071d3c`, 2026-12-09, in `main/can/usb_link.c` with the rest of the USB protocol) now runs `firmware_update()` in its own 8 KB task, `usb_update`, at priority 2. lanes waits on a task notification.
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
  - **Never go below `c6e62a3` and then update over USB (the comma).** Older images run the USB update inside `lanes` (3 KB stack) and overflow in `esp_ota_end`: every chunk is acked, then the chip reboots onto the old build (the 2026-12-07 00:31Z failure). If the device ever runs an older image, update it over BLE OTA instead.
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
  - Each device has its own pool of `STREAM_PKTS` = 3 packets in flight (8 was tried in `5599e8a` and stalled the other phone's GATT discovery; reverted, **do not retry**). A full device no longer loses values: per-device coalescing (`ble_coalesce_t`, `2d0268b`, TODO 1c) keeps the latest frame per bus+id and sends it when the pool has room. When the pool is full, `ble_server_notify_to` returns `ESP_ERR_NO_MEM` and the **rest of that batch is dropped for that device**. On `perf/ble-two-phones` this is counted per device: `Stream handle=N: … sent, … refused (pool full), … failed in the last second` (W, only for a second with a loss) and `Stream handle=N, last minute: …` (I, every minute). The old per-second "Notify failed" line is folded into it.
  - Connection timing (`perf/ble-two-phones`): each 0x4F role write asks for a short interval (15–30 ms) when the device claims and a long one (60–90 ms) when it is read-only (`request_conn_params`); the existing `Interval … ms` CONN_UPDATE line shows what the phone granted. Before, the firmware never asked.
  - The primary (`ble_stream_pick_primary`): among claimed writable receivers, the one that **claimed** last (`claim_seq`, bumped only on unclaimed → claimed), so a resubscribe alone no longer moves it; else the newest writable subscriber; else the newest receiver. Before `perf/ble-two-phones` it was the claimed device that subscribed last.
- **Task layout:**
  - `can_rx`: core 1, priority 10.
  - `can2ble`, `can2usb`, `veh_ctrl`: core 0, priority 5.
  - `lanes` (`main/can/usb_link.c` since `d071d3c`): unpinned, priority 1, 3 KB stack. Keep large work out of lanes; the USB update runs in its own 8 KB `usb_update` task.

## Upstream PR #130: SPI at 16 MHz (open, 2026-12-07)
Branch `can/spi-16mhz` (a4fd228, one commit on upstream main f3ed035, 2 lines in `main/board.h`). Car test on df37076: both buses 6+ min, 0 SPI errors, 0 overflows, TEC/REC 0; bus1 stall max 18 ms since boot (before the logged window, no overflow). #130 merged upstream (09ab59a, fork `main` synced 2026-12-10); `can/spi-16mhz` and the superseded `perf/spi-16mhz` were deleted 2026-12-10. Upstream PRs can't be opened from a session that also has the fork attached (same repo name); the owner opens them from the compare link.

## CAN health line (2026-12-07)
`mcp251xfd: busN health: spi errors S, overflows O, TEC T, REC R, stall max M ms` once a minute per bus (counters since boot; TEC/REC now; -1 = register read failed). Lets a plain CANLens log prove the 16 MHz SPI is clean before the 16 MHz SPI went upstream (#130). Not flashed or car-tested yet.

## Upstream sync (2026-12-07)
Fork `main` = upstream `main` f3ed035 (#128 send beside car, #129 readonly bucket). Every fork branch merged `main` (no rebase, no force-push). The fork already had #128 in an earlier form, so conflicts kept the fork's side (idle-injector sleep, `both` role, counters) plus #128's review fixes: `can_follow_due` never sends a message with no known period (test_dbc 12 checks every sent one has one), and wiper-off can't start a second sequence while one runs. `dbc_generated.*` regenerated unchanged; host tests pass on all 21 branches.

## Upstream-ready Bluetooth speedup (plan, 2026-12-07; awaiting owner OK, nothing created yet)

**On hold (owner, 2026-12-09, via the Dispatcher):** leave this waiting as it is: no rebase, no upstream PR for now. No `upstream/bluetooth-speedup` branch exists in either fork (checked 2026-12-09).

Upstream: softwiredtech/dashpilot `main` (3ac7b4e, `#303`, the BMS_maxDischargePower scale already on daily) and softwiredtech/dashkit-firmware `main` (09ab59a, `#130`, SPI 16 MHz already on daily). Both fork `main` branches were fast-forwarded to these on 2026-12-10. The speedup files differ heavily from upstream (`DashKitBleManager.kt` +521/−102, `ble_server.c` +435/−56; `ble_stream.c`, `DashKitLinkService`, the background session and the GATT op queue don't exist upstream). So the branches are **re-implemented by hand on upstream main**, not cherry-picked, one squashed commit per topic.

**Firmware branch `upstream/bluetooth-speedup` (from upstream main):**
1. Encrypt on connect: `ble_gap_security_initiate` at CONNECT for a peer we hold a bond for (upstream has `peer_was_bonded`). ≈10 lines.
2. Build id service CADA0400 / char CADA0401 (read, first 8 bytes of the ELF SHA-256), registered last so no existing handle moves. **Protocol addition upstream must accept** (UUID allocation).
3. Connection interval: ask a streaming central for 15–30 ms only if it is above 30 ms, 2 s after subscribe; log `CONN_UPDATE` (interval, latency, timeout); rate-limited re-ask (`ble_conn_should_reask`, judges the interval in force, not the status). Host test in a new small `ble_conn_params.c` plus a test file wired into `run_can_host_test.sh`.
4. Logs: peer tag (last 2 bytes of the identity address) on Connected and Encryption change; the Tesla client's no-key line logged once on entry.

**App branch `upstream/bluetooth-speedup` (from upstream main):**
1. GATT cache kept via the build id: MTU first, discovery from the cache, read CADA0401 before any other op; refresh and rediscover only if it's missing or changed. Old firmware gets a refresh every time, as now. Needs firmware item 2.
2. Direct reconnect to the bonded DashKit on the first attempt of a cycle (`connectOrScan`), scanning after that (upstream already scans in LOW_LATENCY).

**Left out (they depend on fork-only work or protocol):**
- The fork's per-device stream: coalescing, the per-device msys guard, the stream counters, `STREAM_PKTS` and the msys sizing. Upstream has no per-device stream pools or per-slot CAN filters, so this would be a separate two-phone-streaming proposal.
- 0x4F role and sticky claim, and 0x52 compact; so also the no-rsp role/compact writes and WRITE_NO_RSP on the control char.
- App: the op queue and data-path-first ordering, the warm handoff both ways and the autoConnect race fix (fork's link service and headless session), HIGH always (upstream never asks for LOW_POWER), boot autostart, the onboarding-gate removal.
- Fork docs: HANDOFF, the fork parts of AGENTS, session notes.

**Build and test:**
- Firmware: host tests, plus fork CI via `workflow_dispatch` on the branch (upstream's `build.yml` has it).
- App: upstream's `android-build.yml` runs only on main and pull requests. CI for the branch therefore needs a draft PR inside the fork, which needs the owner's OK; nothing is opened upstream.
- On car: flash and install the branch builds once, and compare a cold open against today's numbers.

**Next:** with the owner's OK, create the two branches on the fork only and run their CI. Upstream PRs need a separate explicit OK.

## In-car checklist: firmware 79567d3 + DashPilot 39301da (installed ≈2026-12-10 15:50Z)
Open checks for what has landed since `c0a16e0` and is not yet seen on the car. Record with CANLens (stop and start the stream if a recording looks empty: CANLens bug, fix on its `claude/live-during-load`).
1. **Version and rollback:** boot `V=Dec 10 2026 15:43:06 79567d3`, no `last_invalid`; `prev_uptime` a number after a software reset, `lost` after a power cut. (Seen OK live 2026-12-10 16:18Z: up 32 min, no rollback.)
2. **Two-phone stream (msys guard on MSYS_1):** per-minute `Stream handle=N` lines for both phones: `failed` and `lost` 0, `held back` rare, `msys ATT pool F/32 free (lowest L)` with L well above 4; heap free ≈87 KB. Android never stuck at "Connecting to DashKit…". (Seen OK live 16:18Z: 0/0/0, lowest 31.)
3. **Pairing cancel (`28dca85`):** start a Tesla key pairing in the app and cancel it while it says connecting; the DashKit must not end up connected to the car, and a new pairing must work right after.
4. **Wiper-off gate (fresh `DAS_lssState`, LKA/ELK only):** wipers set to OFF with lane keeping on → AUTO; with lane keeping off (or in MONITOR/ABORT) → stays OFF.
5. **Signal-off after Park (1.5 s lamp age):** blinker on, shift into Park → the blinker is cancelled once; nothing happens if the lamp status is old.
6. **Version identity over USB:** the comma install dialog / CANLens shows the build with the commit (CANLens fix for the false rollback message is in the CANLens session).
7. **App 39301da:** a Home Assistant webhook tap fires on the DashKit; Android commands (glovebox, mirrors) work right after connect (GATT queue, late-callback guard).

## Upstream PR branches: rebased and reviewed, force push on hold (2026-12-10)

The six open upstream PRs (firmware #121 `ble-multi-device`, #111 `fix/ota-owner-conn`, #103 `fix/ble-state-host-task`; app #302 `feat/home-assistant-webhooks`, #297 `dashkit-control-device`, #289 `fix/android-gatt-write-queue`) are rebased onto upstream `main` with review follow-ups, in local worktrees of the DashPilot session only (not on GitHub yet). **Owner (2026-12-10): force-push them only after a day of use on today's daily builds (app `39301da`, firmware `79567d3`) with the logs checked and verified clean.** Review fixes in them: #121 claim ranking, receivers race, msys guard on MSYS_1 (1 block per notify), OTA tied to its link with a 30 s idle abort; #111 OTA errors to the writing link; #103 stale pairing timeout; #297 0x4F write retried; #289 late GATT callback; #302 Android taps only from a DashKit, shorter comments. Daily got the matching fixes as `fix/gatt-late-callback` (app) and `fix/msys-guard-pool` (firmware). Backups: `hold/<branch>` on both forks (pushed 2026-12-10); after the force push, delete the `hold/` branches (owner, 2026-12-10).

## TODO (each needs the owner's go-ahead before code, merge or flash)
2. **Dashboard lag (two phones):** (open; owner 2026-12-09: re-judge after the next no-lag check, since the two-phone stream fixes landed) (raised ≈2026-12-05 01:50Z; turn signals ≈02:05Z, speed ≈02:15Z; fix set proposed ≈02:20Z)
   - **Status ≈2026-12-07 17:30Z:** 1a, 1b, 1d, 1e written on `perf/ble-two-phones` (owner's order: Android fix first, then these). Host tests pass (`tools/test/run_can_host_test.sh`, new `claimed_primary_is_sticky`). Not built with ESP-IDF here (no toolchain): needs the CI build (workflow_dispatch on the branch, after the owner's OK to push), then the owner's OK to flash. Not visible to the app yet (1a is serial log only).
   - 1a. ✅ (code) Per-device counters for NO_MEM drops and notify failures, logged per second when something is lost and per minute in total. Do this first on the car: it proves or disproves the cause on one drive.
   - 1b. ❌ **Reverted** (`fix/ble-stream-pool-3`). With `STREAM_PKTS` 8 (firmware 0.3.2, `536c972`, flashed ≈2026-12-07 17:10Z) Android's GATT discovery stalled forever (link and encryption fine, no MTU exchange, "Connecting to DashKit…") while the iPhone streamed. Suspected cause: each 512-byte notify is split into ACL fragments allocated from NimBLE's shared msys pool, which also carries ATT responses; 8 packets in flight per device let one streaming phone hold the whole msys pool, so the other phone's discovery responses could not be allocated. Not proven (no msys counters). Any deeper queue needs headroom reserved for ATT (msys sizing or a cap on fragments in flight) and a two-phone connect test before merging. Rollback image (the last good build, `36429f8`, sha256 `de79b5a9…`) is the artifact of run 47729642072.
   - 1c. ✅ Keep the latest frame per (bus, id) for a full device instead of dropping: per-device coalescing on `feat/two-phone-stream` (`2d0268b`), merged in `f73bd3b`.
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
3. **Version identity:** (branch `feat/version-identity`, 2026-12-09: `DASHKIT_GIT_SHA` in the boot line and `V,` line; merged into daily 2026-12-10) (raised ≈2026-12-06 23:30Z) set `PROJECT_VER` to the short sha (CMake `git describe`) and append it to the V line.
4. **Release job:** (branch `feat/version-identity`, 2026-12-09: rolling `daily` release with `dashkit-firmware.bin`, `.sha256`, `dashkit-firmware.json`; runs only on `comma-via-dashkit`; merged into daily 2026-12-10, first run on the merge build) (raised ≈2026-12-06 23:30Z) publish `dashkit-firmware.bin` plus `.sha256` (tag or a rolling "daily" release) so dashkitd and CANLens can fetch a stable URL. Today only 14-day Actions artifacts exist, plus a stale `test-build` release from October.
5. (answered by CANLens 2026-12-10, which owns the 0x27D / taper analysis: **the DashKit does not send 0x27D** (with the DashKit on the phone's USB-C, off the comma, it is still on the DashKit's own bus 1 and the DashKit reports Sent 0). It is two messages: on the vehicle bus 8 bytes at 10 Hz, one constant payload per Supercharger session and all zeros otherwise (likely charge-port DC limits; layout unknown); on the party/chassis side 3 bytes at 10 Hz with a counter and checksum, which the comma's panda also sends on bus 0 as `01 cc ..`. Nothing left for the firmware.) Check whether the firmware sends or echoes `0x27D` (CP_dcChargeLimits). Recordings show one constant frame, identical on all 4 buses, for minutes. Find out what sends it.
6. **Msys guard watched the wrong pool:** (branch `fix/msys-guard-pool`, 2026-12-10, not merged or pushed; host tests and `idf.py build` only, needs an on-car two-phone check) the stream guard used `os_msys_num_free()`, the sum of MSYS_1 and MSYS_2, but NimBLE's ATT packets come only from MSYS_1 (`os_msys_get_pkthdr(0, …)` takes the first pool and chains from it; MSYS_2 is idle, hence the "msys 72/72" lines), so it hardly ever held back. Corrected model: a notify's payload stays in the stream's own pool and only its ATT header takes one MSYS_1 block, held until the first ACL fragment leaves (fragments use NimBLE's one-block fragment pool; the VHCI transport copies and frees each at once), so the "3 fragments from msys" in 1b was wrong. Fix: the guard reads MSYS_1 (found at init from a `ble_hs_mbuf_att_pkt()`) and counts the packet's own block (`ble_stream_msys_ok`, host-tested); MSYS_1 24 → 32 × 128 B, MSYS_2 48 → 16 × 320 B (RAM 18 KB → 9 KB). On the car: the minute line `msys ATT pool F/T free (lowest L), all F/T` with both phones streaming and one reconnecting (its discovery must not stall); `lowest` (reset each minute) shows how close MSYS_1 came to empty in that minute. Open (pre-existing, found by /code-review): MSYS_1 is sized for 2 phones but `MAX_CONNS` is 5, and each device with nothing in flight may still send down to `STREAM_MSYS_MIN`, so 3+ idle subscribers could take MSYS_1 below a 512-byte response (5 blocks); decide whether the minimum applies only while no other device is below the reserve.
## Done, moved from TODO (2026-12-09 tidy; text as it was)

- **DONE (merged `ddf5943`)** was TODO 0b4: (2026-12-07) Branch `perf/control-write-no-rsp`: the control characteristic also takes write-without-response. It's a flag only, so no handle moves. It's still encrypted, and the non-active-handle rule still applies (a refused no-response write is just dropped). DashPilot (`perf/setup-no-rsp`) sends its role and compact writes this way, which saves a round trip each on connect; Android's LE interval is clamped at 30 ms on the owner's phone (dashpilot HANDOFF 0k). The firmware logs no `Interval` line for those updates because the 30 → 30 ms update changes nothing, so the controller reports no event.
- **DONE (merged `9e38e62`)** was TODO 0b3: (2026-12-07) Branch `perf/gatt-build-id`: a new **build id service CADA0400** with characteristic CADA0401 (read, no encryption), holding the first 8 bytes of the image's ELF SHA-256.
   - It's registered **last**, so no existing handle moves; a bonded iPhone's GATT cache stays valid.
   - DashPilot (`perf/gatt-cache-keep`) keeps Android's GATT cache while this id matches what it last read, instead of clearing it on every connect. The clearing had cost a full rediscovery at ATT MTU 23, ≈2.3 s per cold connect.
   - Rule for future GATT changes: add new services or characteristics after the existing ones. Any layout change also changes the build id, so DashPilot rediscovers once.
- **DONE (merged `6080ad6`)** was TODO 0b2: (2026-12-07, from the owner's cold-open serial log after 08df71a) The timings after `Connected` (Android, handle 3, peer ..:CE:87):
   - Encryption +150 ms (encrypt-on-connect works). The CCCD is restored from the bond, so `Notifications enabled` comes at +153 ms.
   - MTU +246 ms.
   - The DashKit's 15–30 ms request lands at +480 ms as **30 ms**. Android had asked for HIGH (≈11–15 ms) and took the 30 ms maximum.
   - First keepalive (the app's discovery done) +1,168 ms; role +1,618 ms; filter +1,680 ms.
   - So it took ≈1.7 s from link up to the full stream, plus ≈1.5 s app start, startup scan and connect.

   Branch `perf/no-slowdown-on-subscribe`: the subscribe no longer asks at once. A check runs 2 s later, from the stream path, and asks only if the link is still above 30 ms. iOS starts at 30 ms and Android HIGH at ≈11–15 ms, so neither gets slowed during discovery. Pairs with DashPilot `perf/data-path-first`.
   - The check and the minute re-ask run from the notify path, so they only run while frames flow; that's fine, because nothing streams otherwise.
   - Acceptance: on a cold open, the Android's first `Interval` line stays ≤15 ms with no `asked for a short interval` line, and `Connected` → filter write takes ≤≈0.8 s.
- **DONE (merged `08df71a`)** was TODO 0a: (2026-12-07, owner: "Can't it go faster?", app cold start after a force-stop: ≈3 s "Connecting to DashKit…") Branch `perf/encrypt-on-connect`: on CONNECT of a phone we hold a bond for, `ble_gap_security_initiate` asks it to encrypt at once, in parallel with its MTU exchange and discovery, instead of when the first CCCD write hits an encrypted attribute. A phone that lost its bond fails here as it would at that write. Pairs with DashPilot `perf/android-warm-handoff` (discovery pause 600 → 150 ms). Acceptance: in the serial log, `Encryption change: status=0` follows `Connected` within ≈100–300 ms for both phones, and no new pairing failures; time `Connected` → `Notifications enabled` before/after. On-car checks (dispatcher review):
   - (a) Both iPhone builds (the old one without 0x4F, and a current one) and the Android just encrypt with their existing bond. There should be no pairing prompt and no disconnect. Log check: `Encryption change: status=0 (handle=N, peer ..:XX:YY)` within ≈100 ms of that handle's `Connected` line, for every phone.
   - (b) A phone that lost its bond (e.g. Android "forget device") must not loop pairing attempts. The request is sent only when *we* hold a bond, and the phone answers with a pairing attempt. Outside pairing mode that is refused (`Repeat pairing ignored: not in pairing mode` and/or `Encryption failed …; terminating`), exactly as it was at the first CCCD write before. Any reconnect loop comes from the phone retrying, the same as before this change. Check that there's at most one failed encryption per phone connect attempt, and no extra disconnects compared with the old firmware.
   - (c) No double request: it's sent once, at CONNECT, and only while the link is unencrypted (`!slot->encrypted`). The firmware never initiates security on a CCCD write: that is the phone's reaction to an insufficient-encryption error, and the link is already encrypting or encrypted by then. `ble_gap_security_initiate` returns `BLE_HS_EALREADY` (not logged) if a procedure is running. Check that there's one `Encryption change` per connect.
- **DONE (merged `536c972`, `af7608b`, `f73bd3b` (two-phone acceptance pass))** was TODO 0: **TOP PRIORITY (owner, ≈2026-12-07 17:20Z): two phones streaming lag-free, the Android in control.**
   - R1 both phones stream at once with no lag; R2 the Android is the controlling device (also in the background / headless), the iPhone is the display and never takes control; R3 a second phone always connects (discovery, MTU, subscribe) while the other streams.
   - Step 1, R3 hotfix: `fix/ble-stream-pool-3` (`2405d81`): `STREAM_PKTS` back to 3 after 0.3.2's stall (see 1b below).
   - Step 2, `feat/two-phone-stream` (on top of step 1): `ble_server_notify_to` refuses a stream packet while `os_msys_num_free()` < `STREAM_MSYS_RESERVE` (12), so ATT/GAP always has buffers (the real R3 fix); `sdkconfig.defaults` sizes msys explicitly (MSYS_1 24 × 128 B, MSYS_2 48 × 320 B: 2 phones × `STREAM_PKTS` 5 × ≈3 ACL fragments = 30, plus the reserve); `STREAM_PKTS` 3 → 5; the first receiver rotates each batch (`main.c`, fair order); every subscriber asks for a 15–30 ms interval (both phones show live data; no longer tied to the claim); boot log `BLE GATT server initialized (msys N blocks, M free; …)` shows what NimBLE really got.
   - R2 design: the Android always claims (dashpilot `fix/android-keep-claim` reverts the background yield); the iPhone is set to display only once by the owner (iPhone app: "DashKit controls the car" off → `0x4F 01`). The firmware keeps last-claim-wins (`claim_seq`). A firmware-stored owner (bond identity in NVS) was considered and left for later.
   - **Partial pass ≈2026-12-07 17:29Z** (3ac1e80 flashed, built Dec 7 17:22:35; relayed by the Dispatcher): both phones streaming, `Stream handle=1, last minute: 2762 sent, 0 refused, 0 failed` and `handle=2: 2790 sent, 0 refused, 0 failed`, keepalives on both, no connect stalls. M panel: CPU 26% / **85% (core 1)**, free heap 99 KB, bus 0 50% / 2457 fps, bus 1 59% / 2829 fps, FIFO overflows 0 / 0, USB drops 107. sport_kickdown worked (START ≥40% pedal → TX 0x334 SPORT, STOP <30%). **Still open:** the boot `msys N blocks, M free` line and the per-handle role lines (R2: Android `claimed=1`, iPhone `read_only=1`) were not in the captured buffer; only 1 of 5 minutes of counters; the owner's "no lag" confirmation. Do not merge to daily before those.
   - **FAIL after ≈1 h** (≈2026-12-07 18:27Z, uptime ≈3,570 s): `Stream handle=1: 1–4 sent, 41–46 refused` (≈95% lost) and `handle=2: 32–42 sent, 4–15 refused` (≈20%) every second. Cause: handle 1 is almost certainly the Android in the background, where DashPilot asks for `CONNECTION_PRIORITY_LOW_POWER` (≈100–125 ms), so it drains ≈2–4 notifies/s while ≈46/s are offered (one notify per 20 ms batch holding any wanted id, even with the 13-id background filter). Its backed-up packets held msys, free msys fell under the reserve, and the reserve guard then refused the iPhone's packets too. The first minute was clean because both links were fresh at 15–30 ms before DashPilot went to the background.
   - **Fix (`feat/two-phone-stream`, after 91f55aa):** per-device coalescing (TODO 1c): `main.c` keeps, per stream slot, the latest frame per bus+id the device wants (`ble_coalesce_t`, 80 ids, host-tested in `ble_stream.c`) and sends from it while the device has room; nothing is refused or lost, a slow link gets fewer, fuller packets with the newest values (it skips intermediate frames and multiplexed pages of an id). The msys guard is per device: a device with packets in flight stops at `STREAM_MSYS_RESERVE` (12), one with none may go down to `STREAM_MSYS_MIN` (4), so a backed-up phone cannot hold up the other. The minute line is now `Stream handle=N, last minute: S sent, H held back, F failed, M merged, L lost; interval I ms, latency X; msys F/T free` (held back = waited, not lost; lost = queue full); the per-second warning is only for failed notifies. The Android keeps LOW_POWER in the background (enough for records and taps with the latest values ≈10/s, less airtime and battery); switch to BALANCED in `DashKitBleManager.lowPowerIfBackground` if the owner wants the Android dash live off screen. RAM: +≈13 KB static for the queues.
   - **Owner decision ≈18:35Z: "While connected keep both on fast mode so there's no slow downs."** DashPilot (local commit on `comma-via-dashkit`) now asks for `CONNECTION_PRIORITY_HIGH` always, never LOW_POWER. Firmware: on every `CONN_UPDATE` of a subscribed device the log reads `Interval X.XX ms, latency L, timeout T ms (handle, status)`; if it settled above 30 ms or the update failed, it asks for 15–30 ms again (`ble_conn_should_reask` in `ble_stream.c`, host-tested: ≤5 asks, ≥5 s apart, reset once ≤30 ms; Android HIGH ≈11–15 ms counts as fast), and the minute summary asks once more per minute while still slow. The asked params (15–30 ms, latency 0, 4 s timeout) follow Apple's rules (min ≥15 ms, max ≥ min+15 ms, timeout > 3 × max × (latency+1)), so iOS can grant them; iOS picks the value, logged in the CONN_UPDATE line. Coalescing and the per-device msys guard stay as the safety net. **Acceptance for this:** the minute line shows both handles at ≤30 ms with ≈0 lost / held back over ≥15 min, with the Android in the background.
   - **On-car result for 6c18085 (2026-12-07, DashKit uptime ≈3,713–4,007 s, ≈1 h after the flash, 5 consecutive minute lines):** handle 1: 2,715–2,749 sent/min, 0 held back / failed / lost, ≈10.2–11.2k merged/min, interval 30 ms, latency 0; handle 2: 2,554–2,786 sent/min, 0 / 0 / 0, ≈2.9–3.6k merged/min, 30 ms, latency 0; msys 72/72 free on both. Keepalives regular, sport_kd and TX 0x334 working. No CONN_UPDATE re-ask lines (none needed). **Streaming: pass** (5 min, not yet the full 15; the Android was in the foreground for ≈1 min of it). **Merged to daily as `f73bd3b` ("acceptance pass"); these were open at the time:** (a) role lines: the Android handle `claimed=1`, the iPhone `read_only=1`; (b) the owner's "no lag" on both dashes; (c) ideally one ≥15 min window with the Android fully in the background; (d) the owner's OK to merge. Note: ≈45 notifies/s per phone at 30 ms is near one notify per connection event, so the coalescing queue absorbs bursts (handle 1 ≈80% of frames merged, i.e. replaced by a newer value of the same id before sending). Values stay ≤ ≈30–60 ms old, but intermediate frames are skipped; if a dash ever needs every frame of a multiplexed id, see TODO 0f in DashPilot HANDOFF (2M PHY, with its MIC-failure caveat) or a shorter interval.
   - **R2 (Android in control) with an old iPhone build (2026-12-07):** the owner reports no lag on the iPhone. The iPhone runs an old DashPilot with no "DashKit controls the car" toggle, so it can't be set display-only from the phone. Findings from code:
     - Every iOS build in this repo (since 82b7d8d, the first commit) sends `[0x4F][0|1][0]` on connect from `DashKitDataSource.swift` (default 0 = claim) and has the toggle. A build without the toggle therefore predates this repo, and whether it sends 0x4F is **unknown**.
     - The firmware logs `Connection N: read_only=X claimed=Y compact=Z` on every 0x4F write and `Active connection: A -> B` when the driver changes.
     - **If the iPhone sends nothing:** it stays `read_only=0 claimed=0`, i.e. writable but unclaimed. `ble_stream_pick_primary` puts claimed devices first, so it cannot take control from a connected, claimed Android. It does become active, and can drive, while the Android is absent or reconnecting (pass 1, writable). On reconnect the Android's claim (new `claim_seq`) takes control back.
     - **If it sends 00:** last claim wins, so an iPhone that (re)connects after the Android takes control until the Android reconnects. Re-sending a claim while already claimed does not bump `claim_seq`.
     - The iOS CI builds the simulator only, unsigned, so there is no TestFlight path today.
   - **Recommended (not started, needs the owner's OK): owner lock.**
     - The Android sends `[0x4F][2]` = "claim and make me the owner". The firmware stores the peer's identity address in NVS.
     - While the owner is connected and subscribed, only the owner can be active. Other devices' claims are logged but neither move the primary nor allow driving.
     - When the owner is absent, the current rules apply, so a lone phone still works.
     - The Android sends 02 when its toggle is on and falls back to 00 if older firmware rejects it. Toggling off (01) clears ownership, so there's no lock-out. A factory reset clears it too.
     - Trade-offs: firmware plus a small Android change; NVS identity handling; ownership tied to the bond (re-pairing the Android keeps the identity address; a new phone needs the toggle).
     - Rejected options:
       - Default read-only for devices that never send 0x4F: doesn't help if the old app sends 00, and breaks a lone legacy phone.
       - Android re-claims on every reconnect: already done; loses to a later iPhone claim.
       - Updated iOS build: needs signing and TestFlight, not available here.
   - **Verify now:** in the serial log, after both phones connect, look for `Connection <iPhone handle>: read_only=...` (absent = the iPhone sends no role) and the last `Active connection: A -> B`; B should be the Android handle. Toggling the Android's "DashKit controls the car" off then on prints its handle's role line and `Active connection` back to it.
   - **ACCEPTANCE PASS (2026-12-07):**
     - Streaming: 0 held back, failed or lost on both handles at 30 ms for 5 consecutive minutes, after a ≥1 h soak.
     - The owner confirms no lag on the iPhone.
     - R2 verified on the car: the old-build iPhone reconnected, sent no 0x4F (no `Connection 2: read_only=` line), and its control write was refused with `Control write 0x40 from non-active handle 2 rejected`, because the Android (handle 3) is active. The Android stays in control while connected.
     - The owner lock above is not needed now. It stays an option for the one gap: the iPhone can drive while the Android is absent or reconnecting.
   - **Notes from that run:**
     - The iPhone's update came back as `Interval 30.00 ms, latency 0, timeout 720 ms (status=554)`. 554 = 0x200 + 0x2A, the iPhone's own update colliding with ours. The interval in force was fine, but the check counted the non-zero status as "outside" (`stays outside 15-30 ms`). **Fixed after e4f5f65:** `ble_conn_should_reask` now judges only the interval in force (host-tested).
     - The iPhone chose a 720 ms supervision timeout instead of the 4 s asked. That's allowed and only logged.
     - 0x40 is the old iOS app's multi-finger action. It now gets an ATT error (Insufficient Authorization, 0x08) instead of acting. iOS reports that to the app's write callback and does not start pairing for 0x08, so the gesture just does nothing on the iPhone. (The `Repeat pairing ignored` line in the same window is the usual harmless one.)
   - Acceptance unchanged, plus: `lost` 0 on both handles over an hour, the iPhone's `held back` near 0, intervals as expected (iPhone 15–30 ms, Android ≈100+ ms in the background), msys free well above 12.
   - To show the missing lines: the role line is printed on every 0x4F write, so toggle "DashKit controls the car" in each app (iPhone: set it off, which writes `0x4F 01` at once; Android: off then on), or turn Bluetooth off and on on a phone (reconnect → `Notifications enabled` + role line). The msys line is printed once at boot: power-cycle the DashKit and read the USB log from the start.
   - Core 1 at 85% is the `can_rx` task (MCP251xFD over SPI, priority 10, the only task pinned to core 1) at ≈5.3k frames/s on two buses; the BLE stream (`can2ble`) and NimBLE run on core 0, so this is CAN load, not the two-phone work. Headroom ≈15%: at much higher bus load FIFO overflows would show first (0 now). If it matters: SPI transfers that yield (DMA / interrupt transactions instead of polling) or hardware RX filters on the MCP2518FD for ids no device wants.
   - The M panel's Transmit counters are `host_tx` only (frames a USB host asks for, `X,1` armed); sport_kd / ac_swing / climate_keep / vehicle_control inject through their own path and are not counted there. A separate counter for automation injections would be a small addition if wanted.
   - Acceptance on the car (both apps open, then the Android in the background, 5 min): `Stream handle=N … refused` ≈0 for both handles; the Android handle `claimed=1`, the iPhone `read_only=1 claimed=0`; a second phone connects within 5 s while the first streams; no visible lag on either dash; M-line free heap still comfortable.
- **DONE (verified on `c0a16e0` 2026-12-09)** was TODO 1: ✅ **Done 2026-12-09 (owner): install through the comma verified on the new firmware.** `c0a16e0` (`V,Dec 9 2026 15:42:58`) went in through dashkitd's USB `O,` path; its boot line `reset=3 (sw) … running=ota_0 state=valid` (car check above) shows the OTA restart and no rollback. The OTA fix itself (`36429f8`) had been flashed ≈2026-12-07 02:04Z.
- **DONE (merged `1df7036`)** was TODO 6: **DONE (`fix/log-noise-peer`, 2026-12-07, owner asked):** the no-key line is logged once on entering the state (`… waiting for pairing (checking every 10 s)`) and `Tesla key enrolled; starting the car link` when a key appears; polling unchanged. Original: (raised ≈2026-12-07 16:39Z, low priority) **Back off the unpaired Tesla client log.** `tesla_ble_client.c` `client_task` logs `no enrolled Tesla key/link yet; waiting for pairing` every `NO_KEY_DELAY_S` (10 s) while no key is enrolled: expected behaviour, only noise (≈360 lines/h). Acceptance: logged once on entering the no-key state (and again only when that state changes), polling unchanged.
- **DONE (merged `1df7036`)** was TODO 7: **DONE (`fix/log-noise-peer`, 2026-12-07, owner asked):** `Connected (handle=N, peer ..:XX:YY, …)` and `Encryption change: status=S (handle=N, peer ..:XX:YY)` show the last 2 bytes of the peer identity address. A bonded phone shows its stable identity at connect; a phone that is new or pairing shows its random address at connect and its identity at encryption. To map handles to phones, note each phone's `..:XX:YY` once. Original: (raised ≈2026-12-07 16:39Z) **Log the peer on a successful BLE connect.** `ble_server.c` `BLE_GAP_EVENT_CONNECT` logs only failures, so a serial log cannot tell which phone is `handle=2` vs `handle=3`. Acceptance: one INFO line per connect with the handle and the peer identity address (last 2 bytes are enough, keep the rest out of logs).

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
| 2026-12-10 | Msys guard reads MSYS_1 (the pool NimBLE ATT packets use) and counts the notify's own block; MSYS_1 32 × 128 B, MSYS_2 16 × 320 B. Host tests and fresh `idf.py build` (711,328 B) pass; /simplify and /code-review run. Not pushed, no on-car test. | `fix/msys-guard-pool` | |
