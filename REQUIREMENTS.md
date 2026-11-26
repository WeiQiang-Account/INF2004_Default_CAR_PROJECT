# SE14 Robot Car — Requirements and test traceability

Requirements are the **Tribunal 2 (final / updated) list** (team document `SE14_PreTri2`),
copied word for word in the *Requirement* column. Where the implementation changed after
Tribunal 2, the *Changes since Tribunal 2* column says what and why (details in the code comments,
dated 2026-11-2x). *Tests* lists the test IDs in `testing/*/TEST_LOG.md` that check the requirement;
*Status* is the latest recorded result (2026-11-25). "Not run" = defined but no result yet.

Status key: ✅ met (latest result PASS) · ⚠️ partly met / still being tested · ❌ not met (latest result FAIL) · — not tested / not implemented

## Functional requirements

| ID | Requirement (Tribunal 2) | Changes since Tribunal 2 | Tests | Status |
|---|---|---|---|---|
| FR1 | The communication subsystem shall connect to WiFi and the MQTT broker at start-up in the background, so the robot reaches READY and runs without a connection. | | S1-I01, S1-I05 | ✅ |
| FR2 | The communication subsystem shall publish telemetry every 200 ms: state, wheel speeds, encoder counts, distance, line position, IR values, barcode character and mapped move, junctions, hump height, obstacle distance/width/clearances, line-lost timer and fault flags. | Telemetry also carries the IR calibration in use (`ircal`). | S1-U01, S1-U08, S1-I01, SYS-02 | ✅ (SYS-02 not run) |
| FR3 | The communication subsystem shall forward only validated commands from se14/robot/cmd (start, stop, resume, cancel, reset, servo, map, speed, bcscan, bcraw): at most 64 bytes, increasing seq, allowed in the current state. | Test commands added: `oscan`, `obypass`, `ircal`, `htrace` (same 64-byte / seq / state checks). | S1-U02, S1-U03, S1-U07, S1-I03, S1-I04, S1-I06 | ✅ |
| FR4 | The communication subsystem shall reconnect automatically after a WiFi or MQTT drop without interrupting autonomous driving. | Re-joins whenever the link is down > 10 s for any reason; Wi-Fi power saving off. | S1-I05 | ✅ |
| FR5 | The communication subsystem shall publish a heartbeat every 1 s and an event on every state change, barcode, junction, obstacle scan, fault and command result. | Extra topics: `bcscan` (barcode scan log), `oscan` (obstacle scan log), `hscan` (hump trace). | S1-U04, S1-I01, S1-I02, S1-I06 | ✅ |
| FR6 | The motion subsystem shall drive the left and right motors independently, forward and reverse, using 20 kHz PWM (GP8–GP11). | | S2-U04 | ✅ |
| FR7 | The motion subsystem shall read both wheel encoders (×4 quadrature, 2535 counts per wheel turn) to measure wheel speed and distance. | | S2-M01 | ✅ |
| FR8 | The motion subsystem shall hold each wheel at its target speed (feed-forward + PI) and correct any left/right mismatch so the robot drives straight. | | S2-M05 | ✅ |
| FR9 | The motion subsystem shall perform encoder-based distance moves and left, right and U-turns for junction moves and obstacle bypasses. | | S2-M02, S2-M03, S2-M04 | ✅ |
| FR10 | The motion subsystem shall report speed, encoder counts, distance and fault cause to telemetry as an 8-byte packed status. | | S2-U03 | ✅ |
| FR11 | The motion subsystem shall provide a motion API (drive, move, turn, stop, reset) that posts 4-byte packed commands. | | S2-U01, S2-U02 | ✅ |
| FR12 | The motion subsystem shall stop both motors immediately on a stop or E-stop command, a wheel stall or an encoder fault. | | S2-U07, S2-M07 | ✅ |
| FR13 | The line sensing subsystem shall calibrate the three IR sensors at start-up and estimate the line position from the centre/right pair to within ±5 mm. | A calibration saved on the dashboard is re-used after a reboot. | S3-U04, S3-M01 | ⚠️ (S3-M01 not run) |
| FR14 | The line sensing subsystem shall detect cross-junctions with the left sensor (at least 19 of 20) and report line loss within 50 ms. | Second junction rule: centre/right pair crosses a bar, then the left sensor (T-junctions). | S3-U05, S3-U14, S3-U15, S5-M06 | ⚠️ (unit PASS; S5-M06 FAIL on 11-10, re-test) |
| FR15 | The line sensing subsystem shall decode Code 39 barcodes (any character A–Z, in either direction) from the left IR analog value and post the character within 100 ms of the end of the code. | Barcode sensor sampled every 1 ms by a timer interrupt + median/mean filter; best-fit decoder for blurred bars. | S3-U01…S3-U09, S3-U13, S3-M02, S3-M03 | ✅ (S3-M02 not run) |
| FR16 | The IMU subsystem shall calculate static offsets when the robot is powered on and stationary. | | S4-U02 | ✅ |
| FR17 | The IMU subsystem shall detect each speed hump (height above 8 mm) and report its peak height h = Σ sin θ·Δs within 200 ms of leaving it. | Height measured with the robot as a probe (front/rear contact, wheelbase 80 mm); **one-side humps** (one wheel) measured from the sideways lean; hump trace on the dashboard. | S4-U04, S4-U05, S4-U06, S4-U11, S4-M02, S4-M05, S4-M06 | ✅ (S4-M02, S4-M06 not run) |
| FR18 | The IMU subsystem shall classify motion (stationary, moving, accelerating, turning) and report it to the Vehicle Controller. | | S4-U07 | ✅ |
| FR19 | The IMU subsystem shall report the turn rate for motion verification, computed from the wheel encoders (the GY-511 IMU has no gyroscope). | | S4-U07 | ✅ |
| FR20 | The obstacle subsystem shall stop the robot for an obstacle closer than 20 cm and perform a coarse ultrasonic scan at 5 angles across 45°–135°. | Stop distance raised to 25 cm (`S5_OBSTACLE_TRIGGER_MM`) to leave room for the bypass; servo trim −20°. | S5-U07, S5-M04, S5-M07, S5-M09 | ⚠️ (S5-M07 1/5 runs after fixes) |
| FR21 | The obstacle subsystem shall perform a 3° fine scan around a detected obstacle to find its edges. | Fine scan in 5° steps; a reading belongs to the obstacle if its range OR forward distance matches (wide beam). | S5-U07, S5-U09 | ✅ |
| FR22 | The obstacle subsystem shall estimate the obstacle width, closest point and left/right clearance. | Clipped sides (box fills the sweep) handled; edges moved out 80 mm for planning. | S5-U03, S5-U09, S5-M07 | ✅ (16 cm box → 18 cm, 6 cm object → 7.1 cm) |
| FR23 | The obstacle subsystem shall choose an action (continue, go left, go right, reverse and rescan up to 3 times, or stop) and send it to the Vehicle Controller, which commands the motion subsystem. | Sideways step 250–310 mm; forward leg extended while the side guard still sees the obstacle; loop guard (3 stops in 20 s → PAUSED). | S5-U02, S5-U03, S5-U04, S5-M07, S5-M08 | ⚠️ (S5-M08 not run) |
| FR24 | The system shall reacquire the original line after a bypass (within ±40 mm of the expected crossing) and continue line following. | | S5-M04, INT-03 | ❌ (S5-M04 FAIL 11-10; re-test on track) |
| FR25 | The Vehicle Controller shall store the last barcode character and, at the next junction, perform the movement mapped to it (Forward, U-turn, Left or Right); the 4-character mapping shall be received over MQTT before the run. | | S1-U02, INT-03, SYS-01 | — (INT-03 / SYS-01 not run) |
| FR26 | The safety subsystem shall stop the motors on an impact (> 2.5 g) or tilt (> 30°) through flg_estop, bypassing the Vehicle Controller, and shall degrade (not E-stop) if the IMU is lost. | Tilt limit **40° for 100 ms** (a one-side hump tilts ~29°). | S4-U03, S4-M01, S4-M03, SYS-03 | ✅ (S4-M03, SYS-03 not run) |
| FR27 | The safety subsystem shall detect the car being picked up (lifted off the track, sensed by the IMU) stop both motors through flg_estop, bypassing the Vehicle Controller, as a collision-type stop | Implemented 2026-11-25: vertical speed integrated from the accelerometer; rising > 0.25 m/s for 60 ms while RUNNING → same E-stop path as an impact (`flg_estop`, VC FAULT), "Last E-stop: picked up". | S4-U12, S4-M07 | ⚠️ (S4-U12 PASS; S4-M07 not run) |
| FR28 | The Vehicle Controller shall enter FAULT with the motors off on line lost for more than 3 s, line not found after a bypass, a sensor fault or a step timeout, and shall return to INITIALISING only after a reset. | Step timeouts scale with the move length. | S5-M06, S2-M07 | ❌ (S5-M06 FAIL 11-10; re-test) |
| FR29 | The Vehicle Controller shall pause, resume and cancel the mission from the STOP button (GP21) or MQTT, resuming the interrupted navigation state (a paused bypass rescans first). | PAUSED for an obstacle carries on by itself once the way is clear for 1 s. | S5-M05, S1-I03, S5-M09 | ⚠️ (S5-M05, S5-M09 not run) |
| FR30 | The system shall provide a dashboard barcode scan test (drive d mm at v mm/s over a barcode, optional return) and stream raw sensor samples for diagnosis. | Also: scan log, IR calibration save/restore, obstacle scan + go round test, hump test. | S3-M03, S1-I06, S5-M07 | ✅ |

## Non-functional requirements

| ID | Requirement (Tribunal 2) | Changes / notes | Tests | Status |
|---|---|---|---|---|
| NFR1 | The communication subsystem shall publish telemetry every 200 ms (5 Hz) and a heartbeat every 1 s. | | S1-I01, SYS-02 | ✅ |
| NFR2 | The communication subsystem shall reconnect to WiFi/MQTT within 5 s after the link returns. | Measured (S1-I05 video): telemetry back ~8 s after the hotspot returned (the robot re-joins after 10 s without a link). | S1-I05 | ❌ (reconnects, but slower than 5 s) |
| NFR3 | The system shall stop the motors within 500 ms of an MQTT stop command being sent. | | — | — (not measured) |
| NFR4 | The communication code shall run on core 0 inside the kernel WiFi task and shall never delay the 20 ms motion loop on core 1 (jitter under 2 ms). | | S2-U06, S2-M06 | ⚠️ (jitter 2.05 ms in one run) |
| NFR5 | The motion control loop shall run every 20 ms (48–52 cycles per second). | | S2-U05, S2-M06 | ⚠️ (50/s PASS; one period 17.99 ms) |
| NFR6 | The motion subsystem shall keep each wheel speed within ±10 % of its target once steady. | | S2-M05 | ✅ |
| NFR7 | The motion subsystem shall measure distance travelled to within ±5 % over 1 m. | | S2-M02 | ✅ |
| NFR8 | The motion subsystem shall complete encoder-based 90° turns to within ±5°. | | S2-M03, S2-M04 | ✅ |
| NFR9 | The motion subsystem shall set the motors to zero within one 20 ms cycle of a stop or E-stop. | | S2-U07, SYS-03 | ✅ |
| NFR10 | The line sensing subsystem shall sample the IR sensors every 5 ms and measure barcode widths from encoder distance (about 0.08 mm per count). | The line loop really runs every ~20 ms (10 ms kernel tick); the **barcode sensor is sampled every 1 ms** by a timer interrupt instead. | S3-U11 | ⚠️ (line loop 20 ms; barcode 1 ms) |
| NFR11 | The line sensing subsystem shall decode barcodes correctly in at least 95 % of 20 passes, with no wrong letters. | | S3-M03 | ✅ (19/20 = 95 %, 0 wrong) |
| NFR12 | The robot shall stay on the line for a full lap in 10 consecutive runs under normal room lighting. | | S3-M01 | — (not run) |
| NFR13 | The IMU processing loop shall run every 20 ms (50 Hz). | | S4-U10 | ✅ |
| NFR14 | The safety subsystem shall detect an impact within one 20 ms IMU cycle. | | S4-U03, S4-M01 | ✅ |
| NFR15 | The IMU subsystem shall measure peak hump height to within ±5 mm. | | S4-U05, S4-M02, S4-M05 | ✅ (10 mm ramp → 9 / 9 / 9 mm) |
| NFR16 | The obstacle subsystem shall complete a coarse scan of 5 angles within 1.2 s. | | S5-U08 | ❌ (1.96 s: servo move + settle) |
| NFR17 | The obstacle subsystem shall measure obstacle distance to within ±1 cm over 2–50 cm. | | S5-M01 | ✅ (10/20/40 cm: +3 / 0 / +3 mm) |
| NFR18 | The robot shall stop at least 10 cm before an obstacle, with no collisions in 10 test runs. | | S5-U04, S5-M03 | — (S5-M03 not run) |
| NFR19 | The system shall reacquire the line within 2 s after a bypass. | | S5-M04 | ❌ (FAIL 11-10; re-test) |
| NFR20 | A hardware watchdog shall reset the robot within 100 ms if Motion Control or IMU Safety stops running, restarting in INITIALISING with the motors off. | **Watchdog disabled** (`S4_WATCHDOG_ENABLE 0`): with it on, the µs timer ran ~13× fast. Reset reporting fixed (no false "watchdog reset" after flashing). | S4-M04, S1-U04 | — (disabled) |
| NF21 | The safety subsystem shall stop the motors within 100 ms of the car being picked up, with no false pick-up stops on speed humps in 10 test runs | See FR27. Firm lift detected in 100 ms (simulated); hump + jolts ignored. | S4-U12, S4-M07 | ⚠️ (S4-M07 not run) |

## How to keep this up to date

When a test result is added to a `TEST_LOG.md`, update the *Status* of the requirements it covers.
Test IDs and requirement IDs never change; a dropped requirement stays in the table marked "dropped".
