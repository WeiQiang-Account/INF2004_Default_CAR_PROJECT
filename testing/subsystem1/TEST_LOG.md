# Subsystem 1 — test log

**Subsystem:** Wi-Fi telemetry + remote commands (MQTT)  ·  **Student ID:** 2502287  ·  **Code:** `app_program/subsystem1/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S1-U01 | telemetry JSON flat, design fields, longest case < 700 B (publish buffer 768 B) | 6.5 telemetry | auto + host | `subsystem1_test.c`; PC: `make -C testing/subsystem1/host_tests` | `S1-U01 PASS` |
| S1-U02 | command parser: good / unknown / missing seq / > 64 B | 6.5 cmd validation | auto + host | as above | `S1-U02 PASS` |
| S1-U03 | state rules: start READY, resume/cancel PAUSED, reset FAULT + still, stop any | 6.5, VC statechart | auto + host | as above | `S1-U03 PASS` |
| S1-U04 | each change → one event; WATCHDOG_RESET first | 6.5 events, NFR20 | auto + host | as above | `S1-U04 PASS` |
| S1-U05 | too-small buffer → 0 bytes, never a cut JSON | robustness | auto + host | as above | `S1-U05 PASS` |
| S1-U06 | remote command flag created | IF-15 | auto | `subsystem1_test.c` | `S1-U06 PASS` |
| S1-U07 | replayed seq and unknown cmd rejected, never forwarded | IF-15 | auto | `subsystem1_test.c` | `S1-U07 PASS` |
| S1-U08 | live snapshot → telemetry JSON | IF-18 | auto | `subsystem1_test.c` (prints the JSON) | `S1-U08 PASS` |
| S1-I01 | telemetry every 200 ms, heartbeat every 1 s | 6.5 | manual | `make NET=lwip MQTT=1`; power bank only; MQTT Explorer on the laptop's broker IP | `se14/robot/telemetry` ~5 msg/s, `heartbeat` 1 msg/s with rssi |
| S1-I02 | events on change | 6.5 | manual | press START / STOP on the robot | `se14/robot/event` gets `state` READY→RUNNING→PAUSED |
| S1-I03 | remote start / stop | IF-15 | manual | publish `{"cmd":"start","seq":1}` then `{"cmd":"stop","seq":2}` to `se14/robot/cmd` (wheels lifted) | `cmd_accepted` events; robot starts, then pauses |
| S1-I04 | replay / wrong state rejected | IF-15 | manual | publish `{"cmd":"stop","seq":2}` again; `{"cmd":"resume","seq":3}` in READY | `cmd_rejected` with `old_seq` / `not_allowed_now`; robot does not move |
| S1-I06 | hump trace on `se14/robot/hscan`; `{"cmd":"htrace"}` accepted in any state (2026-11-25) | 6.5 | manual | dashboard Hump test card: Drive over hump, then Capture last 8 s | one entry after the hump and one after Capture (chart complete, no "only N of M samples"); command result shows `htrace`, not `?` |
| S1-I05 | link loss | FAULT_BIT_WIFI | manual | turn the hotspot off for 10 s, then on | robot keeps running; after reconnect `fault` bit 4 event, then cleared; heartbeat `drops` +1 |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-10 | S1-U01 … S1-U08 | n/a (Temp_Test copy, no git) | 2502287 | PASS (8/8) | serial output read live (not saved); full re-run with saved log planned 2026-11-11 | `make NET=lwip MQTT=1 TEST=1`, USB only. S1-U01 limit raised 480 → 700 B: telemetry gained m_cause, ee_l/ee_r, es, es_cg, es_tilt, a_pk, hdg (MQTT buffer 768 B, lwIP ring buffer 1536 B) |
| 2026-11-10 | S1-I01, S1-I02, S1-I03 | n/a (Temp_Test copy, no git) | 2502287 | PASS | `logs/2026-11-10_s1_i01_telemetry_live_dashboard.jpg` (dashboard v12, from screen recording 2026-11-10 22:07) | telemetry ~5 msg/s shown on the dashboard; state events READY→RUNNING→PAUSED/FAULT appear in the event log; remote START / STOP / RESET accepted (`start accepted`) |
| 2026-11-10 | S1-I04 | n/a (Temp_Test copy, no git) | 2502287 | PASS | `logs/2026-11-10_s1_i04_resume_rejected.jpg`, `logs/2026-11-10_s1_i04_start_rejected.jpg` | START in the wrong state also rejected (`start rejected: not allowed in this state`); RESUME sent in FAULT → `cmd_rejected` `not_allowed_now`, robot did not move |
| 2026-11-25 | S1-U01 … S1-U05 (PC host) | n/a (Temp_Test copy, no git) | 2502287 | PASS (5/5) | `logs/2026-11-25_s1_host_tests.txt` | PC host test after the hump-trace changes (`se14/robot/hscan`, `htrace` command, command names fixed); run on the PC by the AI assistant. On-robot U06–U08 not re-run |
| 2026-11-25 | S1-U01 … S1-U08 | n/a (Temp_Test copy, no git) | 2502287 | PASS (8/8) | `logs/2026-11-25_test_build_console.txt` | `make NET=lwip MQTT=1 TEST=1`, USB only, COM5, full console saved. Telemetry 734 B (U08) |
| 2026-11-25 | S1-I05 | n/a (Temp_Test copy, no git) | 2502287 | PASS | [video](https://youtube.com/shorts/XpFfpW-NnXc) (`logs/2026-11-25_s1_i05_link_loss.mp4`, not in git), `logs/2026-11-25_s1_i05_wifi_link_reconnects.png` | normal build, power bank only, robot READY. Hotspot off ~8 s: dashboard "robot silent" from ~7 s to ~19 s after the last message, then "robot live" again by itself (~18 s without telemetry, incl. the time the hotspot was off). Robot stayed READY (no reboot, no FAULT). Wi-Fi link card after: Reconnects 1, connected for 44 s, 5 telemetry/s; Failed sends 108 = messages dropped while offline (not queued). Wi-Fi fault event in the event log not captured |
| 2026-11-25 | S1-I06 | n/a (Temp_Test copy, no git) | 2502287 | PASS (hump trace part) | `logs/2026-11-25_s1_i06_hump_trace_dashboard.png`, `logs/se14_humps_2026-11-25-13-56-26.json` | same runs as S4-M05: 3/3 Drive over hump runs arrived on `se14/robot/hscan` with the full chart (129 / 97 / 137 samples, no "only N of M samples"), side and fw version in the header. The "Capture last 8 s" (`htrace`) part was not captured in this run |
| 2026-11-25 | S1-I06 | n/a (Temp_Test copy, no git) | 2502287 | PASS | `logs/2026-11-25_s1_i06_capture_last_8s.png` (+ the hump-trace row above) | "Capture last 8 s" with the robot standing still and tipped by hand once: the `htrace` command was accepted and a "captured from the dashboard" entry arrived with the full 8 s chart (pitch, one-wheel height, distance 0 mm). The hand tilt (up to 14 mm / 10°) was correctly NOT reported as a hump (robot not moving). Both parts of S1-I06 now done |
