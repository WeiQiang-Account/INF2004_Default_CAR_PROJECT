/* s3_config.h - Buddy 3 tunables (line sensing + barcode).
 * Every value is #ifndef-guarded so it can be overridden from the makefile
 * (-DS3_BLACK_IS_HIGH=0 ...). Values marked MEASURE must be confirmed on the
 * real robot - they are starting points, not facts.                          */
#ifndef S3_CONFIG_H
#define S3_CONFIG_H

/* ---- Pins (Week 6 pin table; claim in TEAM.md section 2) ----------------- */
#define S3_PIN_IR_LEFT       26   /* GP26 = ADC0, Grove 6                        */
#define S3_PIN_IR_CENTER     27   /* GP27 = ADC1, Grove 6                        */
#define S3_PIN_IR_RIGHT      28   /* GP28 = ADC2, Grove 7 (VBAT-sense jumper off) */
#define S3_PIN_IR_RIGHT_DO    7   /* right IR digital output: barcode edges      */
#ifndef S3_SWAP_LR
#define S3_SWAP_LR            1   /* 2026-11-06: the line PHYSICALLY on the robot's left showed on the
                                     "R" bar, so it steered away from it. 1 = swap the two outer
                                     readings. Check: from behind, tape under your LEFT -> L bar dark. */
#endif

/* ---- Task priorities: TEAM.md gives S3 the band 16-17 (1 = highest) ------- */
#ifndef S3_PRI_LINE
#define S3_PRI_LINE          16   /* below Motion (14), per the Week 6 design    */
#endif
#ifndef S3_PRI_BARCODE
#define S3_PRI_BARCODE       18   /* below the VC (17), Week 6 priority order */
#endif
/* Stack size is fixed by app_start_task(): TASK_STACK_SIZE = 2048 bytes.     */

/* ---- Sensor polarity (MEASURE on the robot) ------------------------------- */
#ifndef S3_BLACK_IS_HIGH
#define S3_BLACK_IS_HIGH      1   /* 1 = ADC reading goes UP over black          */
#endif
#ifndef S3_BAR_LEVEL_BLACK
#define S3_BAR_LEVEL_BLACK    1   /* GP7 level over a black bar (set the pot)    */
#endif

/* ---- Line following ------------------------------------------------------- */
#define S3_LINE_PERIOD_MS     5   /* Line Follow period (NFR10)                  */
#ifndef S3_CAL_MS
#define S3_CAL_MS         10000   /* calibration window: sweep black AND white (retries until OK) */
#endif
#ifndef S3_MIN_CAL_RANGE
#define S3_MIN_CAL_RANGE    500   /* black/white must differ by this many counts */
#endif
#ifndef S3_BLACK_THRESHOLD
#define S3_BLACK_THRESHOLD  600   /* normalised 0..1000: above = black           */
#endif
#ifndef S3_LINE_PRESENT_MIN
#define S3_LINE_PRESENT_MIN 300   /* one sensor must be at least this dark (0..1000), else = no line */
#endif
#ifndef S3_EDGE_POS
#define S3_EDGE_POS          95   /* |line position| this far out = only a side sensor sees it:
                                     counts as "lost" for the 3 s line-lost timeout (VC)      */
#endif
#ifndef S3_BC_SENSOR_IDX
#define S3_BC_SENSOR_IDX      0   /* which line sensor (0 L, 1 C, 2 R, AFTER S3_SWAP_LR) is the barcode
                                     reader on GP7. GP7 is the DO pin of the GP28 module, which the swap
                                     shows as L: the barcode must be on the robot's LEFT. While a barcode
                                     is being read and the centre sees the line, this sensor is ignored for
                                     steering (the bars beside the line would pull the robot onto them). */
#endif
#ifndef S3_BC_FROM_ADC
#define S3_BC_FROM_ADC        1   /* 2026-11-11: read the barcode from the barcode sensor's ANALOG value
                                     (sampled every 5 ms with hysteresis) instead of its GP7 digital output.
                                     On the robot the GP7 output flickered at every bar edge, so every read
                                     broke off within a few bars (153 edges, 0 reads, 0 failures).
                                     0 = old GP7 edge interrupt.                                        */
#endif
/* Analog barcode sensor -> edges (s3_barcode.c, s3_bcadc_step). 0..1000 = white..black.
 * 2026-11-11: fixed 55 %/35 % thresholds missed thin bars -> peak/valley follower (swing 120).
 * 2026-11-18: thin bars still missed (only ~40-50 % dark on our robot, the spot is wider
 * than a narrow bar): the swing now follows THIS barcode's contrast and the noise, a run
 * may start at 150, and each edge is placed halfway between its peak and low.
 * Simulated (blurred sensor, noise, 26 letters x 2 directions): narrow bar 6 mm with a
 * 9 mm spot 0 % -> 99 %, no wrong letters.                                              */
#define S3_BC_ADC_SWING      40   /* step that counts as a new bar/gap before the contrast is known (max) */
#define S3_BC_ADC_SWING_MIN  20   /* never smaller (noise)                                          */
#define S3_BC_ADC_SWING_PCT   8   /* % of the barcode's contrast (darkest bar - whitest gap)         */
#define S3_BC_ADC_NOISE_K    16   /* and at least 16/4 = 4 x the sample-to-sample noise               */
#define S3_BC_ADC_MIN_BLACK  70   /* the FIRST bar of a barcode must reach this (floor noise is not a bar).
                                     2026-11-20: 150 -> 100, the first (narrow) bar of '*' only reached ~23 %
                                     and was missed (white noise is 0-5 %). 2nd scan log: 100 -> 70, a first
                                     bar peaking at 18 % averaged to 9 % over 3 samples and was missed */
#ifndef S3_BC_FAST_US
#define S3_BC_FAST_US      1000   /* 2026-11-25: read the barcode sensor every 1 ms in a timer interrupt
                                     (the Line Follow loop really runs every ~20 ms: 10 ms kernel tick).
                                     0 = old path, one sample per Line Follow loop.                    */
#endif
#define S3_BC_FAST_MEAN       8   /* 2026-11-25 scan log: with 1 ms samples, wide bars were cut in two (bar
                                     flag dropped while the sensor was still on the bar: single noisy or
                                     spiky readings). Each 1 ms sample now goes through a median of 5
                                     (removes 1-2 sample spikes), then the mean of the last N (1, 2, 4, 8 or
                                     16; noise). Simulated with spikes + noise: 0/52 -> 47-52/52.       */
#define S3_BC_FAST_FALL_PCT  40   /* 2026-11-25 small-barcode log (6/10): with the filter the sample noise is tiny,
                                     so the swing fell to 2-4 % and a wide bar wobbling 56 % -> 50 % dark was cut
                                     into bar + gap + bar ("character not in Code 39"). A bar now only ends when
                                     the signal has fallen 40 % of the way back to the gap before it; real gaps
                                     go (nearly) white, thin bars are unaffected.                          */
#define S3_BC_FAST_ACTIVE  2400   /* fast path, in samples: 2.4 s after the last bar/gap = same barcode  */
#define S3_BC_FAST_SETTLE   150   /* ... 150 ms of steady white = quiet zone: place the last edge        */
#define S3_BC_LINE_MM        30   /* left black (centre white) this long = the track line, not a bar: drop the read */
#define S3_BC_ADC_ACTIVE    240   /* 1.2 s after the last bar/gap still counts as the same barcode     */
#define S3_BC_ADC_SETTLE     20   /* 100 ms of steady white = quiet zone: place the last edge           */
#ifndef S3_SIDE_SEEN
#define S3_SIDE_SEEN        250   /* a side sensor this dark = "the line went to that side" */
#endif
#ifndef S3_WIDE_GAP_SIDE
#define S3_WIDE_GAP_SIDE   (-1)   /* MEASURE: -1 = the BIG gap is between the centre and the LEFT (L bar)
                                     sensor, +1 = between centre and RIGHT. 2026-11-06 photo: left.  */
#endif
#ifndef S3_LINE_LOST_SUM
#define S3_LINE_LOST_SUM    150   /* sum of 3 sensors below this = no line       */
#endif
#define S3_LINE_LOST_SAMPLES  8   /* 8 x 5 ms = 40 ms (FR14: within 50 ms)       */
#define S3_JUNCTION_SAMPLES   3   /* all 3 black for 3 x 5 ms = junction         */
#define S3_JUNC_STRAIGHT_POS  40  /* 2026-11-11: a junction only counts if the robot was going STRAIGHT */
#define S3_JUNC_STRAIGHT_SAMPLES 16 /* (|line position| <= 40) for 16 x 5 ms = 80 ms before it. On bends
                                     the line crossed all 3 sensors diagonally, looked like a junction,
                                     the VC drove 6 cm straight ("forward") and lost the line.        */
#ifndef S3_STEER_KP_X10
#define S3_STEER_KP_X10       7   /* steering gain x10 (10 = 1.0). NEGATIVE inverts it:
                                     use that if the robot steers AWAY from the line  */
#endif

/* ---- Barcode (Code 39 "*X*" = 3 characters) ------------------------------- */
#define S3_BC_ELEMENTS       29   /* 3 chars x 9 elements + 2 gaps               */
#ifndef S3_BC_PARTIAL
#define S3_BC_PARTIAL         1   /* 2026-11-18: accept start '*' + letter when the last bars are lost */
#endif
#ifndef S3_JUNC_FROM_LEFT
#define S3_JUNC_FROM_LEFT     1   /* 2026-11-18: junction = lone cross line under the LEFT sensor (it sits
                                     ~3 cm behind the pair: "all 3 black at once" never happens). 0 = old rule */
#endif
#define S3_JX_BLACK         650   /* left sensor: dark mark starts (0..1000)                        */
#define S3_JX_WHITE         350   /* ... and ends                                                    */
#define S3_JX_MIN_MM          6   /* cross line under the left sensor: at least this long (2026-11-19: 8 -> 6) */
#define S3_JX_PAIR_RECENT    60   /* the pair counts as "on the line" if it saw it in the last 60 x 5 ms = 300 ms
                                     (recorded run 19 Nov: the pair had just lost the line after the crossing) */
#ifndef S3_LEFT_IGNORE_ON_C
#define S3_LEFT_IGNORE_ON_C   1   /* centre on the line: the left (barcode) sensor never steers */
#endif
#define S3_SCAN_MAX        2048   /* scan capture: samples kept per read (10 s)                      */
#define S3_SCAN_PRE          80   /* ... starting this many samples (0.4 s) before the read started  */
#ifndef S3_BC_SLOW_HOLD
#define S3_BC_SLOW_HOLD     160   /* "barcode active" for the speed limit: 160 x 5 ms = 0.8 s after its last bar/gap edge */
#endif
#ifndef S3_HOLD_ON_CROSS
#define S3_HOLD_ON_CROSS      1   /* centre AND right black = a cross line: hold the steering, do not swerve right */
#endif
#define S3_JX_BC_EDGES_MAX    4   /* 2026-11-26: lone mark + more barcode-reader edges than this nearby = barcode */
#define S3_JX_BC_WINDOW_MM   80   /* "nearby": from (mm past the mark + this) back to now                      */
#define S3_JX_MAX_MM         45   /* ... at most (longer = the track line itself)                    */
#define S3_JX_QUIET_BEFORE_MM 25  /* white before it (barcode gaps are shorter)                      */
#define S3_JX_QUIET_AFTER_MM  35  /* white after it, then the junction is reported                    */
#define S3_JX_COUNTS_PER_10MM 121 /* encoder counts per 10 mm (12.08 / mm)                           */
#ifndef S3_JP_ENABLE
#define S3_JP_ENABLE          1   /* 2026-11-19 (2nd recorded run): junction = the PAIR crosses a bar (centre AND
                                     right black) and the LEFT sensor then meets black within S3_JP_WINDOW_MM.
                                     Works when the pair loses the line after the bar (T-junction / gap), where
                                     the lone-mark rule above fails because the robot starts searching */
#endif
#define S3_JP_BAR_SAMPLES     2   /* centre and right both black this many samples (10 ms) = a bar       */
#define S3_JP_MIN_MM          5   /* ... and at least this far (the left sensor is ~30 mm behind the pair;
                                     standing still / lifted = no junction)                             */
#define S3_JP_WINDOW_MM      70   /* left sensor must meet black within this distance after the bar
                                     (it sits ~30 mm behind the pair; tape width + slack)               */
#define S3_BC_BUSY_ELEM       3   /* reader counts as busy (line task) after bar, gap, bar */
#define S3_BC_PARTIAL_ELEMENTS 20 /* '*' + gap + letter + gap                    */
#ifndef S3_BC_FIT
#define S3_BC_FIT             1   /* 2026-11-18: best-fit decode when the normal decode fails (blur) */
#endif
#define S3_FIT_KNOWN_ERR  0.12f   /* the start/stop star and gaps: mean squared error / D^2 per element, at most */
#define S3_FIT_MAX_ERR     2.5f   /* best letter: squared error / D^2 over its 9 elements, at most  */
#define S3_FIT_MARGIN      2.0f   /* the next best letter must fit at least this much worse          */
#define S3_FIT_MARGIN_PART 3.0f   /* ... when the stop '*' is not all there                         */
#define S3_FIT_MIN_GAP     0.8f   /* ... and be at least this far off (/ D^2)                         */
#define S3_BC_QUIET_ENC_MIN  240  /* distance quiet zone: at least ~20 mm of white (encoder counts) */
#define S3_BC_LOST_ENC       720  /* distance: no edge for ~60 mm -> the read is over */
#define S3_BC_MAX_ELEM       41   /* 2026-11-11: keep up to this many, then look for the 29 that decode
                                     (a stray mark before / after the barcode no longer spoils the read) */
#ifndef S3_GLITCH_US
#define S3_GLITCH_US       1000   /* pulses shorter than this are noise (bench: DO chatters ~200 us) */
#endif
#ifndef S3_ABORT_US
#define S3_ABORT_US     1000000   /* no edge for this long (and long vs the widest element) = give up */
#endif
#ifndef S3_BC_WIDTH_FROM_ENC
#define S3_BC_WIDTH_FROM_ENC  1   /* 2026-11-11: measure bars by WHEEL DISTANCE (encoders), not time, so a
                                     slow, uneven or paused pass reads the same (hand pushes timed out:
                                     "started but never finished", bars 160-255+ ms). Falls back to time
                                     if the wheels hardly turned (paper slid under a still robot).       */
#endif
#define S3_BC_MIN_MOVE_ENC  360   /* 2026-11-20: a FAILED read whose bars/gaps cover less than this
                                     (~30 mm of wheel travel) is the robot being lifted / handled, not a
                                     barcode pass: dropped silently (scan log showed one before START) */
#define S3_BC_MIN_ENC_SPAN  120   /* encoder counts (~10 mm) the whole read must cover to use distance */
#define S3_ABORT_ENC_US 4000000   /* distance mode: give up only after 4 s without an edge          */
#ifndef S3_COOLDOWN_US
#define S3_COOLDOWN_US   300000   /* ignore edges after a good read              */
#endif
#define S3_EDGE_BUF_SIZE    128   /* ISR -> task ring buffer, power of 2         */
#define S3_BC_MIN_ERR_ELEMENTS 5  /* a failed read with fewer elements than this is noise (stain, crossing line): dropped silently */
#define S3_BC_POLL_MS         2   /* Barcode task wakes at least this often (glitch window, timeouts) */
#ifndef S3_BC_DECODE_ON_29
#define S3_BC_DECODE_ON_29    1   /* 1 = decode the moment the 29th element ends (meets FR15: <= 100 ms).
                                     0 = also wait for the quiet zone (white gap > 3x widest element), as
                                     in the Week 6 statechart text; that wait alone can exceed 100 ms. */
#endif

/* ---- Console output (tm_printf) ------------------------------------------- */
#ifndef S3_VERBOSE
#define S3_VERBOSE            1   /* print one line per barcode / junction / line-lost event */
#endif
#ifndef S3_STATUS_MS
#define S3_STATUS_MS          0   /* >0: print raw/normalised/steer every N ms (bring-up). 0 = off */
#endif

/* ---- Optional timing pin for the 5 ms jitter test (A2). -1 = off ---------- */
#ifndef S3_TIMING_PIN
#define S3_TIMING_PIN        -1   /* claim a free pin in TEAM.md first (e.g. GP6) */
#endif

/* ---- Template example (consumer) --------------------------------------------
 * Kept ONLY so the template example in S2 (example_producer.c) and S4
 * (task_monitor.c) still builds. They include subsystem3.h and use mbx_samples,
 * mtx_stats and app_stats. Set to 0 once S2 and S4 have replaced their
 * examples, then delete task_consumer.c.   (S2 does the same, see
 * S2_KEEP_TEMPLATE_EXAMPLE.)                                                  */
#ifndef S3_KEEP_TEMPLATE_EXAMPLE
#define S3_KEEP_TEMPLATE_EXAMPLE 0
#endif

#endif /* S3_CONFIG_H */
