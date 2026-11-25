# Subsystem 5 — test log

**Subsystem:** Obstacle handling + Vehicle Controller (Buddy 5)  ·  **Student ID:** 2401151  ·  **Code:** `app_program/subsystem5/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S5-U01 | Profile pack/unpack round trip (8-byte PROFILE event) | IF-16, Tribunal min-bit rule | auto | `subsystem5_test.c` | `[TEST] S5-U01 PASS` |
| S5-U02 | Open space on both sides: plan picks a side | FR23 | auto | `subsystem5_test.c` | `[TEST] S5-U02 PASS` |
| S5-U03 | Left side too narrow: plan goes right | FR22, FR23 | auto | `subsystem5_test.c` | `[TEST] S5-U03 PASS` |
| S5-U04 | Closer than 10 cm: reverse and retry; stop after 3 rescans | FR23, NFR18 | auto | `subsystem5_test.c` | `[TEST] S5-U04 PASS` |
| S5-U05 | Status byte packing (3+2+3 bits) and left/right geometry sign | Tribunal min-bit rule | auto | `subsystem5_test.c` | `[TEST] S5-U05 PASS` |
| S5-U06 | 4 events posted to `mbf_vc_events`, none dropped | IF-14, R-interface | auto | `subsystem5_test.c` | `[TEST] S5-U06 PASS` |
| S5-U07 | Scan task completes a live scan (proves TRIG/ECHO/servo wiring and S2's GPIO IRQ) | FR20, A9 | auto | `subsystem5_test.c`, sensor wired, nothing within 30 cm | `[TEST] S5-U07 PASS` |
| S5-U08 | Coarse scan of 5 angles <= 1200 ms | NFR16, A10 | auto | `subsystem5_test.c` (prints `[S5] coarse scan N ms`) | `[TEST] S5-U08 PASS` |
| S5-M01 | Distance accuracy at 10, 20, 40 cm (flat board, ruler) | NFR17, A9 | manual | set `S5_MANUAL_TESTS 1`; hold board; compare `[S5-M01] ahead = N mm` with ruler | within +/-10 mm |
| S5-M02 | ECHO pin voltage before connecting the sensor | A9 | manual | multimeter on GP14 with divider fitted | <= 3.3 V |
| S5-M03 | Stop distance: robot stops >= 100 mm before a box, 10 runs | NFR18 | manual | line + box ahead, video with ruler in view | 10/10 stop >= 100 mm |
| S5-M04 | Obstacle on the line: stop, scan, bypass, line found again | FR20-FR24, NFR19 | manual | box on the line; serial log shows `[S5]` and `[VC]` lines | rejoins line within 2 s of `[VC] ... recovery` start |
| S5-M05 | Scripted state sequence of the Vehicle Controller | system statechart | manual | press START (GP20), observe `[VC]` log, press STOP (GP21), START again | READY -> RUNNING -> PAUSED -> RUNNING |
| S5-M06 | Line lost for more than 3 s → FAULT | system statechart, FR14 | manual | normal build on the track; run off the end of the line (or cover 30 cm of line with white paper); then a 5 cm gap | FAULT "line lost for more than 3 s" ~3 s after leaving the line; the 5 cm gap does NOT fault |
| S5-M07 | dashboard Scan + go round (box ~30 cm ahead) (2026-11-22/25: stop at 250 mm, step timeouts scale with the move, box filling the whole sweep) | FR20–FR24 | manual | READY; Obstacle scan log card → Scan + go round, 5 runs; type the real width / depth / distance; Download obstacle log → `logs/` | 5/5 go round without touching the box, no "step timeout" FAULT |
| S5-M08 | obstacle loop guard | FR23, NFR19 | manual | box ~15 cm ahead during a mission so the robot keeps backing up and re-trying | after 3 stops in 20 s it PAUSES with "obstacle loop - move or remove the obstacle" instead of looping |
| S5-M09 | obstacle removed → carries on | FR20 | manual | mission; robot stops at the box (PAUSED); take the box away | after ~1 s clear it continues by itself (no RESUME needed) |
| S5-U09 | obstacle profile + bypass plan on the PC: walls / boxes at several distances and widths, real 18 cm scan data where the box fills the whole sweep → goes round with full sideways step, never "back up" forever (2026-11-22) | FR22, FR23 | host | `gcc -Wall -Wextra -I../../app_program/subsystem5 host_profile_test.c ../../app_program/subsystem5/obstacle_profile.c -lm -o hp && ./hp` (in `testing/subsystem5`) | `ALL PASSED` |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-10 | S5-U01 … S5-U07 | n/a (Temp_Test copy, no git) | 2401151 | PASS (7/7) | serial output read live (not saved); full re-run with saved log planned 2026-11-11 | `make NET=lwip MQTT=1 TEST=1`, USB only |
| 2026-11-10 | S5-U08 | n/a (Temp_Test copy, no git) | 2401151 | FAIL | serial output read live (not saved); full re-run with saved log planned 2026-11-11 | coarse scan 1960 ms > 1200 ms (NFR16). Cause: servo slowed to 200 °/s and limited to 45–135° because the servo arm popped off at full speed. Fix to do: fewer / closer angles or faster servo with a firmer arm |
| 2026-11-10 | S5-M06 | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/2026-11-10_s5_m06_line_lost_no_fault.jpg` | robot circled for > 30 s, status "line -100 (LOST)", no FAULT: weak far-left IR reading counted as "line found" and reset the 3 s timer. Fixed (edge-only = lost, 1 s steady line to cancel); re-test 2026-11-11 |
| 2026-11-10 | S5-M04 | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/2026-11-10_s5_m04_going_around_obstacle.jpg`, `logs/2026-11-10_s5_m04_obstacle_scan_eventlog.jpg` | stop, scan and "going around an obstacle" work, but scans often chose "reverse and retry" (closest 18 cm) and one bypass ended in a tilt E-stop / stall. Re-test on the real track 2026-11-11 |
| 2026-11-25 | S5-U09 (PC host) | n/a (Temp_Test copy, no git) | 2401151 | PASS | `logs/2026-11-25_s5_host_profile_test.txt` | run on the PC by the AI assistant after the clipped-side / loop-guard changes |
| 2026-11-25 | S5-U01 … S5-U07 | n/a (Temp_Test copy, no git) | 2401151 | PASS (7/7) | `logs/2026-11-25_test_build_console.txt` | `make NET=lwip MQTT=1 TEST=1`, USB only, COM5, full console saved. Live scan: closest 377 mm, width 168 mm, action 3 (go right) |
| 2026-11-25 | S5-U08 | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/2026-11-25_test_build_console.txt` | coarse scan of 5 angles took 1960 ms (limit 1200 ms, NFR16); same FAIL as 2026-11-10. Time is the servo move + settle wait at each angle |
| 2026-11-25 | S5-M01 | n/a (Temp_Test copy, no git) | 2401151 | PASS | `logs/2026-11-25_s5_m01_distance_10cm.jpg`, `logs/2026-11-25_s5_m01_distance_20cm.jpg`, `logs/2026-11-25_s5_m01_distance_40cm.jpg` | normal build, plastic box, tape from the sensor front; dashboard "last ping": 10 cm → 103 mm (+3), 20 cm → 200 mm (0), 40 cm → 403 mm (+3); all within ±10 mm |
| 2026-11-25 | S5-M07 (run 1) | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/se14_obstacles_2026-11-25-14-48-40.json`, [video](https://youtube.com/shorts/EbZTJiIuOdQ) (`logs/2026-11-25_s5_m07_run1_hit_box.mp4`, not in git) | plastic box (~30 cm wide, ~25 cm deep, estimated from the video) ~25 cm ahead, Scan + go round. Scan: 252–261 mm from 45° to 90°, 294 mm at 112°, no echo at 135° → right side clipped, plan RIGHT, lateral 260, forward 562. Robot went round on the right but turned back in beside the box and pushed it. Causes: depth assumed 150 mm (max) when the box is ~250 mm deep; 260 mm sideways leaves only ~35 mm beside a 30 cm box. Fix: `S5_OBST_CLIP_DEPTH_MM 300` (depth when an edge was not seen) and `S5_BYPASS_LAT_MAX_MM` 260 → 310; same scan would now plan lateral 310, forward 762. Host profile test still ALL PASSED. Re-test after rebuild |
| 2026-11-25 | S5-M07 (runs 2–9) | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/se14_obstacles_2026-11-25-15-08-54.json` | build with depth 300 / sideways 310 / drive-until-passed. 8 scans: 4 bypasses RIGHT (mostly fine, tester), 3 LEFT (struggled: touched the box), 1 no obstacle in range, 1 FAULT (scan 6). Log: a LEFT bypass with both edges found planned only 241 mm sideways / 680 mm forward (inset width 169 mm for a ~30 cm box, depth capped at 150); the right-hand side guard (servo 45°) got almost no echoes, so the robot never extended the forward leg on left bypasses. Fix: `S5_EDGE_COMP_MM 80` (edges moved back out for planning: that scan now plans 310 / 830) and depth cap 150 → 300. Re-test after rebuild |
| 2026-11-25 | S5-M07 (runs 10–14) | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/se14_obstacles_2026-11-25-15-17-07.json` | build with `S5_EDGE_COMP_MM`. Left-hand bypasses still unreliable. Tester found the servo looks LEFT at 90° and straight at 80° on the dashboard (trim −10 not enough): every scan was shifted ~10°, so the box looked further right than it was (right side often "clipped", left edge too far in). Scan 2 put a centred box at −107..−137 mm and planned a LEFT step of only 128 mm. Fix: `S5_SERVO_TRIM_DEG` −10 → −20, and `S5_BYPASS_LAT_MIN_MM 250` (minimum sideways step round any obstacle). Host profile test ALL PASSED. Re-test after rebuild |
| 2026-11-25 | S5-M07 (runs 15–20) | n/a (Temp_Test copy, no git) | 2401151 | FAIL | `logs/se14_obstacles_2026-11-25-15-22-46.json` | servo trim −20 + 250 mm minimum step. Tester: "it feels like it is scanning different things". Log: the same box gave widths 30–203 mm. Whenever the closest reading fell at 45° the fine walk stopped at ~65–75° (width 30 mm, both edges right of centre), although the box read 236–240 mm all the way from 45° to 90°. Cause: `s5_is_obstacle` compared FORWARD distance (flat-face 1/cos model), but the wide HC-SR04 beam returns the nearest point, so a flat face reads the same RANGE at every angle. Fix: a reading also belongs to the obstacle if its range is within `S5_EDGE_JUMP_MM` of the closest. Host profile test ALL PASSED. Re-test after rebuild |
| 2026-11-25 | S5-M07 (after the range fix) | n/a (Temp_Test copy, no git) | 2401151 | PASS (1 run, LEFT bypass) | [video](https://www.youtube.com/shorts/3qpFHz1OqmM) (`logs/2026-11-25_s5_m07_left_bypass_clear.mp4`, not in git), `logs/se14_obstacles_2026-11-25-15-31-14.json` | build with trim −20, 250 mm minimum step, range-based obstacle test. Video: box ~25 cm ahead and offset to the robot's right; robot stepped LEFT, drove past the whole box and turned back in behind it without touching it (box did not move). Same box scanned 3× standing still: width 17.5 / 17.5 / 19.3 cm (was 3–20 cm). Still to do: 4 more runs, both sides |
