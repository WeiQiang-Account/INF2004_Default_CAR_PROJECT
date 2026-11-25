# Subsystem 4 — test log

**Subsystem:** IMU: safety, hump height, motion class, watchdog  ·  **Student ID:** 2502347  ·  **Code:** `app_program/subsystem4/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S4-U01 | sqrt / sin / atan2 without libm | – | auto + host | `subsystem4_test.c`; PC: `make -C testing/subsystem4/host_tests` | `S4-U01 PASS` |
| S4-U02 | static offsets; moving robot refused | FR16 | auto + host | as above | `S4-U02 PASS` |
| S4-U03 | impact on 1 sample, tilt after 60 ms, release after 1 s calm (2026-11-25: tilt limit now 40° for 100 ms, and a 30° one-side lean is NOT a tilt) | NFR14 | auto + host | as above | `S4-U03 PASS` |
| S4-U04 | pitch sign and complementary filter | FR17 | auto + host | as above | `S4-U04 PASS` |
| S4-U05 | humps of 20 / 10 / 23 mm (any shape) measured to ±1 mm | FR17, NFR15 | auto + host | as above | `S4-U05 PASS` |
| S4-U06 | 40 ms spike ignored, long climb = ramp | FR17 | auto + host | as above | `S4-U06 PASS` |
| S4-U07 | motion classes held 60 ms | FR18 | auto + host | as above | `S4-U07 PASS` |
| S4-U08 | sample event flag created | – | auto | `subsystem4_test.c` | `S4-U08 PASS` |
| S4-U09 | IMU ready (or LOST) within 6 s | IF-16 | auto | `subsystem4_test.c` (prints WHO_AM_I, I2C errors) | `S4-U09 PASS`; GY-511 (LSM303DLHC) found at 0x19 (an MPU-6050 would be 0x68) |
| S4-U10 | 50 Hz sampling | NFR13 | auto | `subsystem4_test.c` | 48–52 samples/s |
| S4-M01 | tap the robot → E-stop | NFR14, IF-08 | manual | robot RUNNING on blocks; tap the chassis | wheels stop; console `[S4] IMPACT`; VC goes FAULT; telemetry fault bit 5 |
| S4-M02 | hump height | FR17, NFR15 | manual | drive over a measured hump (ruler) 3 times | `hump DONE: peak N mm` within ±5 mm of the ruler |
| S4-M03 | IMU unplugged | degraded mode | manual | unplug the IMU while running | `IMU LOST`, robot keeps line-following, telemetry `degraded:true` |
| S4-U11 | one wheel over a hump (robot leans sideways): 50 mm left / 20 mm right measured to ±3 mm with the right side; 10 mm hump on a robot already leaning 3 mm → 10 mm; 5 mm bump, tipping by hand (not moving) ignored; sloped floor = ramp (2026-11-25) | FR17 | auto + host | as above | `S4-U11 PASS` |
| S4-U12 | picked up (FR27, NF21): vertical speed from the accelerometer; a firm hand lift (+0.6 g) is found within 100 ms, a gentle one (+0.35 g) within 200 ms; a 23 mm hump at 150 mm/s, a 40 ms +1 g jolt and a 60 ms +0.6 g jolt are not; never while not RUNNING (2026-11-25) | FR27, NF21 | auto + host | as above | `S4-U12 PASS` |
| S4-M07 | pick-up stop on the robot | FR27, NF21 | manual | normal build; robot RUNNING (line following, or START on a straight line); pick it up off the floor by hand; then put it down, wait 1 s, Reset FAULT. Also: 10 runs over the hump without lifting | wheels stop as soon as it leaves the floor; console `[S4] E-STOP: PICKED UP`; dashboard "Last E-stop: picked up"; VC FAULT; no pick-up stop on the hump runs (NF21) |
| S4-M05 | one-side hump height and side | FR17 | manual | 10 mm ramp (ruler, measured upright) under the RIGHT wheel only; dashboard Hump test card, Real height 10, Drive over hump 500 mm at 60 mm/s, 5 runs; then 3 runs under the LEFT wheel (2026-11-25: left-wheel runs dropped, the course hump is under the RIGHT wheel only); Download hump log → `logs/` | every run reported; result says "RIGHT wheel only" / "LEFT wheel only"; height within ±3 mm of the ruler; no "robot NOT on the latest firmware" warning |
| S4-M06 | hump recorded during a full mission | FR17 | manual | normal START run on the course with one hump; dashboard open | exactly one new Hump test entry and one `Hump: N mm` event per real hump; none on straights / junctions |
| S4-M04 | watchdog (OFF since 2026-11-06: broke the us timer, see s4_config.h) | NFR20 | manual | normal image (not TEST); temporarily stop motion_task (debug build) | board resets within 100 ms; `WATCHDOG_RESET` event after reconnect |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-10 | S4-U01 … S4-U10 | n/a (Temp_Test copy, no git) | 2502347 | PASS (10/10) | serial output read live (not saved); full re-run with saved log planned 2026-11-11 | `make NET=lwip MQTT=1 TEST=1`, USB only. IMU is a GY-511 (LSM303DLHC, no gyro): driver added, accelerometer-only pitch; hump measured with the wheel-probe method |
| 2026-11-10 | S4-M01 | n/a (Temp_Test copy, no git) | 2502347 | PASS | `logs/2026-11-10_s4_m01_impact_estop_dashboard.jpg`, `logs/2026-11-10_s4_tilt_estop_dashboard.jpg` | real impact while RUNNING (4.31 g): wheels stopped, FAULT "impact or tilt detected by the IMU", fault bit 5; RESET → READY. Planned tap test on blocks still to video |
| 2026-11-25 | S4-U01 … S4-U07, S4-U11 (PC host) | n/a (Temp_Test copy, no git) | 2502347 | PASS (8/8) | `logs/2026-11-25_s4_host_tests.txt` | PC host test after the one-side hump rule (U11 new) and the 40° / 100 ms tilt limit (U03 changed); run on the PC by the AI assistant |
| 2026-11-25 | S4-M05 | n/a (Temp_Test copy, no git) | 2502347 | FAIL | `logs/se14_humps_2026-11-25-12-28-34.json` | 10 mm ramp under the RIGHT wheel (real height typed as 50 by mistake), 500 mm at 60 mm/s: 4/4 driven runs reported, but 15 / 16 / 16 / 15 mm (+5 to +6 mm) and side shown as LEFT. Run 4 (22 mm) was the robot tipped by hand, not driving. Causes: roll sign reversed; 2–4 mm lean on the flat added in; peak taken from noisy single samples. Fixed: S4_ROLL_SIGN −1, flat-lean baseline, averaged peak, hump only while moving |
| 2026-11-25 | S4-M05 | n/a (Temp_Test copy, no git) | 2502347 | FAIL | `logs/se14_humps_2026-11-25-12-58-33.json` | same 10 mm ramp, right wheel, 3 runs: 17 / 21 / 14 mm, side LEFT. Robot had NOT been reflashed (hump counter carried on 5 → 22, same power-on), so these are still the old firmware. Re-worked by hand with the new method: ≈ 9.5 / 13 / 8 mm. Peak average then raised to 320 ms |
| 2026-11-25 | S4-U01 … S4-U11 | n/a (Temp_Test copy, no git) | 2502347 | PASS (11/11) | `logs/2026-11-25_test_build_console.txt` | `make NET=lwip MQTT=1 TEST=1`, USB only, COM5, full console saved. GY-511 at 0x19 (WHO_AM_I 0x33), 0 I2C errors, 50 samples/s. Robot was moved during the 1st IMU calibration ("calibrated while moving" warning): keep it still next time |
| 2026-11-25 | S4-M05 (right wheel, part 1) | n/a (Temp_Test copy, no git) | 2502347 | PASS (2/2 runs) | `logs/se14_humps_2026-11-25-13-55-11.json` | after reflashing (fw 2: roll sign fixed, flat-lean baseline, 320 ms averaged peak). 10 mm ramp under the RIGHT wheel, 500 mm at 60 mm/s: 9 mm and 9 mm (−1 mm), both "RIGHT wheel only". Remaining: 3 more right-wheel runs and 3 left-wheel runs |
| 2026-11-25 | S4-M05 | n/a (Temp_Test copy, no git) | 2502347 | PASS (3/3 runs) | `logs/se14_humps_2026-11-25-13-56-26.json`, `logs/2026-11-25_s4_m05_hump_summary.png` | fw 2, 10 mm ramp under the RIGHT wheel, 500 mm at 60 mm/s: 9 / 9 / 9 mm (−1 mm, 10 %), all 3 reported as "RIGHT wheel only", one-wheel height peaks 10.2 / 12.0 / 10.0 mm on the chart. Includes the 2 runs of part 1. Left wheel not tested (not on the course). Before the fix: 14–21 mm, side wrong (FAIL rows above) |
