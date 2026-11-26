# Subsystem 3 — test log

**Subsystem:** Line following + barcode  ·  **Student ID:** 2500142  ·  **Code:** `app_program/subsystem3/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S3-U01 | barcodes A–D decode to the right command (15 % noise) | FR15 | auto | `subsystem3_test.c` | `[TEST] S3-U01 PASS` |
| S3-U02 | barcodes read backwards decode the same | FR15 | auto | as above | `[TEST] S3-U02 PASS` |
| S3-U03 | 28 elements / flat widths / damaged code rejected | FR15 | auto | as above | `[TEST] S3-U03 PASS` |
| S3-U04 | line position, steering sign, calibration range check; centre + right both black (cross line) holds the steering (2026-11-19); with the centre on the line a grey bar under the left sensor does not steer (2026-11-19) | FR13 | auto | as above | `[TEST] S3-U04 PASS` |
| S3-U05 | line lost in 8 samples (40 ms), found, junction once; a cross-junction is still seen while the barcode reader is busy, bars beside the line are not a junction (2026-11-18) | FR14 | auto | as above | `[TEST] S3-U05 PASS` |
| S3-U06 | edges → command at 3 speeds, both ways, timer wrap, within 100 ms | FR15 | auto | as above | `[TEST] S3-U06 PASS` |
| S3-U07 | spikes shorter than 1 ms inside the code filtered | FR15 | auto | as above | `[TEST] S3-U07 PASS` |
| S3-U08 | too short or damaged code → error; lost last bars (stop `*`) → letter still read from start `*` + letter; lone black mark ignored | FR15 | auto | as above | `[TEST] S3-U08 PASS` |
| S3-U09 | same barcode not read twice inside 300 ms | FR15 | auto | as above | `[TEST] S3-U09 PASS` |
| S3-U13 | thin bars with a blurred sensor: analog signal with a 9 mm spot, 6 mm narrow bars, only 50 % dark, noise → A–Z both directions read, ≥ 50/52 right, no wrong letter (adaptive bar finder + halfway edges + best-fit decode, 2026-11-18) | FR15 | auto | as above | `[TEST] S3-U13 PASS` |
| S3-U14 | junction from the left (barcode) sensor, which sits ~3 cm behind the centre/right pair: a 20 mm cross line → one junction, reported ~45 mm past its middle; a barcode, the track line (60 mm), the pair off the line, or a bend → none (2026-11-18) | FR13 | auto | as above | `[TEST] S3-U14 PASS` |
| S3-U15 | junction from "pair bar, then left sensor" (2nd recorded run, 2026-11-19): centre + right cross a bar, the pair then loses the line and the left sensor sits on the bar for 80 mm → one junction; right-hand corner (left never black), left black > 70 mm after the bar, on a bend, or barcode being read → none; all three black with the robot still (lifted) → no junction, not one every 15 ms (dashboard showed 296) | FR13 | auto | as above | `[TEST] S3-U15 PASS` |
| S3-U10 | IR sensors calibrated, no ADC errors | IF: IR ADC | auto | as above (sweep the sensors over black and white) | `[TEST] S3-U10 PASS` |
| S3-U11 | line task runs every 5 ms (15–25 samples per 100 ms). ⚠ 2026-11-25: the kernel tick is 10 ms (`CNF_TIMER_PERIOD`), so the loop really runs every ~20 ms (≈ 5 per 100 ms): expect a FAIL here; the barcode sensor itself is now sampled every 1 ms by a timer interrupt (`S3_BC_FAST_US`) | NFR | auto | as above | `[TEST] S3-U11 PASS` |
| S3-U12 | GP7 edge interrupt counts edges (≥ 4 in 5 s) | IF: GPIO IRQ | auto | as above (pass a black mark under the barcode sensor) | `[TEST] S3-U12 PASS` |
| S3-M03 | barcode reads with 1 ms sampling + noise filter (2026-11-25) | FR15 | manual | sensor at the new height, saved IR calibration; Barcode scan test card, 450 mm at 50 mm/s; 10 passes on the big barcode and 10 on the small one, type the real letter into each scan; Download scan log → `logs/` | ≥ 9/10 right on the big, ≥ 8/10 on the small barcode; no wrong letter; wide bars not split ("character not in Code 39" gone) |
| S3-M01 | follow the line for a full lap of the track | FR13 | manual | normal build; calibrate IR on the track; START on a straight; video robot + dashboard | robot stays on the line, no FAULT |
| S3-M02 | barcodes A / B / C / D read while driving | FR15 | manual | each barcode on the track 3 times; dashboard "Last barcode" | right letter every time; A left, B right, C straight, D U-turn |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-10 | S3-U01 … S3-U09 | n/a (Temp_Test copy, no git) | 2500142 | PASS (9/9) | serial output read live (not saved); full re-run with saved log planned 2026-11-11 | `make NET=lwip MQTT=1 TEST=1`, USB only. U10–U12 need the IR sweep / barcode mark: record them in the 2026-11-11 re-run |
| 2026-11-25 | S3-U01 … S3-U09, S3-U13 … S3-U15 (PC host) | n/a (Temp_Test copy, no git) | 2500142 | PASS (12/12) | `logs/2026-11-25_s3_host_tests.txt` | PC host test after the 1 ms barcode sampling + median/mean filter; run on the PC by the AI assistant. On-robot U10–U12 not run yet (U11 expected to FAIL, see its test case) |
| 2026-11-25 | S3-U01 … S3-U09, S3-U13 … S3-U15 | n/a (Temp_Test copy, no git) | 2500142 | PASS (12/12) | `logs/2026-11-25_test_build_console.txt` | `make NET=lwip MQTT=1 TEST=1`, USB only, COM5, full console saved. Console shows `fast barcode sampling ON: every 1000 us`. U10–U12 not in this run (need `S3_LIVE_TESTS 1` in subsystem3_test.c) |
| 2026-11-25 | S3-M03 (small barcode) | n/a (Temp_Test copy, no git) | 2500142 | FAIL (6/10) | `logs/se14_scans_2026-11-25-14-03-15.json` | small barcode 'X', 1 ms sampling + median/mean filter: 6/10 read as X, 4/10 "a character not in Code 39", no wrong letter (pass needs ≥ 8/10). Cause in the log: wide bars cut in two while the sensor was still on them (e.g. 56 % → 50 % dark ended the bar); the filter made the sample noise so small that the bar/gap swing fell to 2–4 %. Some passes also hit 100 % (saturated) in the middle of the barcode = sensor closer there (paper not flat?). Fix: a bar now only ends after falling 40 % of the way back to the gap (`S3_BC_FAST_FALL_PCT`); simulated with 10 % wobble 0/52 → 47/52, no wrong letters. Re-test after rebuild |
| 2026-11-25 | S3-M03 (small barcode) | n/a (Temp_Test copy, no git) | 2500142 | PASS (9/10) | `logs/se14_scans_2026-11-25-14-14-28.json` | after the rebuild with `S3_BC_FAST_FALL_PCT 40`, paper taped flat; small barcode 'X', 450 mm at 50 mm/s: 9/10 read as X (8 whole barcode, 1 start '*' + letter), 0 wrong letters, 0 "character not in Code 39" (was 4/10). The one failure ("started but never finished") began part-way into the barcode (robot started too close / on it). Wide bars no longer split; no saturated (100 %) readings |
| 2026-11-25 | S3-M03 (big barcode) | n/a (Temp_Test copy, no git) | 2500142 | PASS (10/10) | `logs/se14_scans_2026-11-25-14-18-16.json` | same build as the small-barcode PASS; big barcode 'F', 450 mm at 50 mm/s, both directions of placement: 10/10 read as F (all whole barcode), 0 failures, 0 wrong letters; 29 bars/gaps every pass, no split bars. S3-M03 overall: PASS (small 9/10 + big 10/10) |
| 2026-11-26 | S3-M01 (partial) | `d5ac000` | 2501989 | PASS (part of the lap) | [video](https://youtu.be/u2grDmzRvJM) | same run as S5-M04: follows the line from the start through the junction, round the right-hand loop and, after the bypass, on to the corner; no FAULT, never leaves the line. Not a full lap, and no dashboard capture |
