/* s5_config.h - Buddy 5 tunables (obstacle handling + system coordination).
 * Every value is #ifndef-guarded so it can be overridden from the makefile
 * (-DS5_ROBOT_WIDTH_MM=170 ...). Values marked MEASURE must be confirmed on
 * the real robot - they are starting points, not facts.                      */
#ifndef S5_CONFIG_H
#define S5_CONFIG_H

/* ---- Pins (Tribunal 1 pin table; claim in TEAM.md section 2) ------------ */
#ifndef S5_PIN_SERVO
#define S5_PIN_SERVO        12   /* PWM slice 6 ch A, 50 Hz                    */
#endif
#ifndef S5_PIN_TRIG
#define S5_PIN_TRIG         0   /* GPIO out (servo header)                    */
#endif
#ifndef S5_PIN_ECHO
#define S5_PIN_ECHO         1   /* GPIO in via 1k/2k divider (A9)             */
#endif
#define S5_PIN_BTN_START    20   /* Vehicle Controller owns buttons + buzzer   */
#define S5_PIN_BTN_STOP     21
#define S5_PIN_BUZZER       22   /* PWM slice 3 ch A                           */

/* ---- Task priorities: TEAM.md gives S5 the band 20-21 (1 = highest) ------ */
#ifndef S5_PRI_VC
#define S5_PRI_VC           17   /* Week 6 order: Line (16) > VC > Barcode (18) */
#endif
#ifndef S5_PRI_SCAN
#define S5_PRI_SCAN         21
#endif
/* Stack size is fixed by app_start_task(): TASK_STACK_SIZE = 2048 bytes. Keep locals small. */

/* ---- Servo ---------------------------------------------------------------- */
#define S5_SYS_CLK_MHZ      SYSCLK /* sysdef.h: 125 -> PWM divider 125 = 1 MHz tick */
#ifndef S5_SERVO_US_0DEG
#define S5_SERVO_US_0DEG    500   /* MEASURE: pulse for 0 deg                  */
#endif
#ifndef S5_SERVO_US_180DEG
#define S5_SERVO_US_180DEG  2400  /* MEASURE: pulse for 180 deg                */
#endif
#define S5_SERVO_REVERSED   0     /* 1 if increasing angle turns to the RIGHT  */
/* HARD LIMITS: no servo command anywhere (scan, bypass guard, dashboard) can go
 * outside these. 2026-11-06: the head popped off at 30/150 (+/-60 deg), so the
 * range is now 45/135 (+/-45 deg). The scan angles follow these automatically.
 * 90 = straight ahead, >90 = left. Widen only if the head is fixed better.    */
#ifndef S5_SERVO_LIMIT_MIN
#define S5_SERVO_LIMIT_MIN  45    /* furthest RIGHT */
#endif
#ifndef S5_SERVO_LIMIT_MAX
#define S5_SERVO_LIMIT_MAX  135   /* furthest LEFT  */
#endif
#define S5_SERVO_MIN_DEG    S5_SERVO_LIMIT_MIN   /* fine-scan edge search stops here */
#define S5_SERVO_MAX_DEG    S5_SERVO_LIMIT_MAX
#define S5_SERVO_CENTRE_DEG 90    /* 90 = straight ahead, >90 = left           */
#ifndef S5_SERVO_DEG_PER_S
#define S5_SERVO_DEG_PER_S  200   /* servo speed in deg/s: lower = slower, gentler on the head. Check the serial line "coarse scan N ms (limit 1200)" for NFR16; raise towards 300 if it is over */
#endif
#define S5_SERVO_STEP_DEG   3     /* size of one small step                                          */
#define S5_SERVO_MIN_SETTLE_MS 30 /* always wait this long after arriving before a ping              */
#ifndef S5_SERVO_TRIM_DEG
#define S5_SERVO_TRIM_DEG   (-20) /* 2026-11-06: centre pointed ~5-15 deg LEFT, so turn 10 deg right.
                                     Still left -> more negative; now right -> towards 0.
                                     2026-11-25: with -10 the sensor still looked LEFT at "90"; it looked straight
                                     at "80" on the dashboard -> -20. Every scan was shifted ~10 deg: the box
                                     looked further right than it was, left-hand bypasses were planned too short. */
#endif
#ifndef S5_SERVO_BOOT_WIGGLE
#define S5_SERVO_BOOT_WIGGLE 1    /* at start-up: look left, right, centre (shows the servo follows the code) */
#endif
#define S5_GUARD_LEFT_DEG   S5_SERVO_LIMIT_MAX   /* watch the obstacle while passing it */
#define S5_GUARD_RIGHT_DEG  S5_SERVO_LIMIT_MIN

/* ---- Timing (ms) ---------------------------------------------------------- */
#define S5_SETTLE_FIRST_MS  150   /* first move of a coarse scan (A10)         */
#define S5_SETTLE_COARSE_MS 100   /* 30 deg step                               */
#define S5_SETTLE_FINE_MS   40    /* 5 deg step                                */
#define S5_PING_TMO_MS      30    /* wait on sem_echo                          */
#define S5_PING_GAP_MS      60    /* between the two pings of a median read    */
#ifndef S5_US_DEBUG_PRINT
#define S5_US_DEBUG_PRINT   0     /* print every 4th ping on the console (debug the ultrasonic) */
#endif
#define S5_PING_MIN_GAP_MS  60    /* never trigger the sensor sooner than this after the last ping */
#define S5_MONITOR_MS       80    /* forward-monitor period (>= S5_PING_MIN_GAP_MS) */
#define S5_FAULT_RETRY_MS   500
#define S5_TRIG_US          12    /* same as the stand-alone test that measured correctly */
#define S5_NOSENSOR_LIMIT   3     /* consecutive "no echo edge at all" -> fault*/

/* ---- Distances (mm) ------------------------------------------------------- */
#define S5_MIN_RANGE_MM     30    /* closer than this = glitch (HC-SR04 minimum ~2-3 cm), ignored */
#define S5_MIN_ECHO_US      ((S5_MIN_RANGE_MM * 2000) / 343)   /* 174 us: shorter ECHO pulses are glitches */
#define S5_ECHO_RISE_TMO_US 2000  /* ECHO must rise within this after the trigger (measured ~215 us) */
#define S5_ECHO_WAIT_US     ((S5_MAX_RANGE_MM * 2000) / 343 + 500)   /* ~3.4 ms: longer = beyond range = clear */
#define S5_MAX_RANGE_MM     500   /* 9-bit packing limit is 511                */
#define S5_OBSTACLE_TRIGGER_MM 250 /* 2026-11-23: 300 -> 250 ("detecting things too far"). stop-and-scan trigger. Braking distance
                                      must keep the robot >= 100 mm away (NFR18).
                                      2026-11-22: 200 -> 300. Obstacle scan log: at ~18 cm the wide
                                      ultrasonic beam saw the 16 cm box at EVERY servo angle (45-135),
                                      both sides looked blocked -> reverse 10 cm + rescan every time.
                                      At ~28-30 cm the sweep reaches past the box and the width came
                                      out 196 mm for 160 mm (safe side) with a sensible plan. */
#define S5_UNLATCH_MARGIN_MM 100  /* path counts as clear again beyond trigger + this ...      */
#define S5_UNLATCH_PINGS    3     /* ... for this many pings in a row                          */
#define S5_REPORT_AGAIN_PINGS 5  /* 2026-11-26: obstacle still ahead after this many pings with no scan: report again */
#define S5_COARSE_CLEAR_MM  400   /* nothing nearer than this -> CONTINUE. 2026-11-11: 300 -> 400: after a
                                     reverse the box was "gone", the robot drove on, stopped, reversed ... */
#define S5_TOO_CLOSE_MM     100   /* bypass guard / reverse threshold          */
#define S5_EDGE_JUMP_MM     60    /* reading farther than closest+this = off the obstacle */
#define S5_CLEAR_MAX_MM     500
#define S5_MIN_WIDTH_MM     30
#define S5_BEAM_INSET_DEG   20    /* the HC-SR04 sees a box ~20-25 deg beyond its edge: pull each edge in.
                                     2026-11-11: with 5, a ~10 cm box read 24-36 cm wide -> "reverse and
                                     retry" twice and a bypass so long it left the track.
                                     MEASURE: dashboard "Obstacle width" vs the real box width */
#define S5_MAX_RESCAN       3

/* ---- Robot geometry (MEASURE) -------------------------------------------- */
#define S5_ROBOT_WIDTH_MM   150
#define S5_ROBOT_LENGTH_MM  180
#define S5_SAFETY_MARGIN_MM 30
#define S5_OBST_MIN_DEPTH_MM 100  /* ultrasound only sees the front face; depth = width, kept in */
#define S5_OBST_MAX_DEPTH_MM 150  /* MIN..MAX (2026-11-11: an over-wide reading drove ~60 cm past the box) */
#define S5_EDGE_COMP_MM      80   /* 2026-11-25 (S5-M07, 8 runs): the 20 deg beam inset made a ~30 cm box read
                                     17-30 cm wide. When BOTH edges were found (no clip) the bypass used that
                                     width: 241 mm sideways and 150 mm depth -> the robot clipped the box
                                     (mostly on left-hand bypasses). For PLANNING the bypass, each edge is
                                     moved this much back out (sideways step and depth); the dashboard
                                     still shows the inset width.                                      */
#define S5_BYPASS_LAT_MIN_MM 250  /* 2026-11-25: never step sideways less than this round a detected obstacle
                                     (a scan once put a centred ~30 cm box at -107..-137 mm -> 128 mm step) */
#define S5_OBST_CLIP_DEPTH_MM 300 /* 2026-11-25 (S5-M07 video): when the sweep could not find a side edge (clipped)
                                     the width - and so the depth - is unknown. A ~30 x 25 cm box got 150 mm
                                     of depth, the robot turned back in beside it and pushed it. Assume this
                                     much depth instead. MEASURE: depth of the demo obstacle + 50 mm */
#define S5_REVERSE_MM       100
#define S5_BYPASS_EXTRA_MM  50    /* extra side clearance on the bypass (2026-11-11: "too close during bypass").
                                     2026-11-22: 20 -> 50, test bypass "barely scraping by": the turns and
                                     moves are not exact, so leave more room */
#define S5_CLIP_CLEAR_MM    250   /* 2026-11-23: a side where the sweep hit the servo limit while still on the box
                                     (wide beam, close box) counts as "not seen blocked" with this much room,
                                     and the bypass on that side uses the full S5_BYPASS_LAT_MAX_MM. Before,
                                     both sides clipped = "blocked" -> reverse + rescan, which looped. */
#define S5_LOOP_N            3    /* this many obstacle stops ...                                      */
#define S5_LOOP_MS       20000    /* ... within this time, none ending in a finished bypass = a loop -> PAUSED */
#define S5_CLEAR_RESUME_MS 1000   /* PAUSED because of an obstacle: path ahead clear this long -> carry on */
#define S5_BYPASS_LAT_MAX_MM 310  /* never step further sideways than this (a bad width must not leave the track).
                                     2026-11-22: 230 -> 260 to make room for the extra clearance.
                                     2026-11-25: 260 -> 310, a ~30 cm wide box left only ~35 mm beside the robot
                                     (half box 150 + half robot 75 = 225 mm). MEASURE: half the demo obstacle
                                     width + 75 + 80 mm */
#define S5_SIDE_BLOCKED_MM  60    /* a side counts as BLOCKED only below this clearance; otherwise the robot
                                     goes round on the more open side instead of reversing (2026-11-11:
                                     beam-widened readings made both sides look "too narrow" -> reverse loop) */
#define S5_GUARD_TOO_CLOSE_MM 70  /* side guard while passing the box: pause only if nearer than this */
/* 2026-11-25: drive past the obstacle until it is really behind the robot (obstacle size unknown).
 * While driving forward beside it, every side-guard echo nearer than S5_PASS_SEE_MM marks "still
 * beside the box". When the planned forward move ends, the robot keeps going until its TAIL is
 * S5_SAFETY_MARGIN_MM past the last spot the guard saw. The guard looks 45 deg forward, so that spot
 * is d x 0.71 ahead of where the sensor was. A missing echo proves nothing (a smooth side at 45 deg
 * reflects the sound away), so this can only make the forward leg LONGER, never shorter.          */
#define S5_PASS_SEE_MM      400   /* guard echo nearer than this = the obstacle (or part of it)       */
#define S5_PASS_MAX_MM      900   /* never drive forward beside an obstacle further than this in total */
#define S5_PASS_MIN_EXTRA_MM 20   /* extend the forward leg only if at least this much is still needed */
#define S5_GUARD_FWD_PCT     71   /* guard looks 45 deg forward: echo spot is d x cos 45 (71 %) ahead  */

/* ---- Vehicle Controller --------------------------------------------------- */
#define S5_VC_TICK_MS       10
#ifndef S5_INIT_TMO_MS
#define S5_INIT_TMO_MS      20000 /* INIT -> FAULT if Motion or IMU not ready (IR calibration: waits, no FAULT) */
#endif
#define S5_CRUISE_MM_S      80    /* line-following speed. 2026-11-07: halved from 200; 2026-11-11: 100 -> 80 (barcode + bends) */
#define S5_CRUISE_DEGRADED_MM_S 80 /* after IMU_LOST (Tribunal: degrade, not E-stop) */
#define S5_CRUISE_MIN_MM_S  40    /* limits for the speed set over MQTT */
#define S5_CRUISE_MAX_MM_S  250
#ifndef S5_BC_TUNE
#define S5_BC_TUNE          1     /* 2026-11-20: short rising tune when a barcode is read completely */
#endif
#ifndef S5_BC_SLOW_MM_S
#define S5_BC_SLOW_MM_S     60    /* 2026-11-19: line speed while a barcode is being read (more samples per
                                     thin bar; widths are measured with the encoders). 0 = off */
#endif
#define S5_CREEP_MM_S       100
#define S5_LINE_TOL_MM      40    /* line is accepted only within +/- this of the expected crossing */
#define S5_LINE_LOST_TMO_MS 3000  /* system statechart                          */
#ifndef S5_LINE_FOUND_MS
#define S5_LINE_FOUND_MS   1000u  /* line must be seen this long to cancel the line-lost timer.
                                     2026-11-10: off the end of the line the robot spins, brushes
                                     the line end for a moment, and that reset the 3 s timer every
                                     time, so it never stopped */
#endif
#define S5_RECOVERY_TARGET_MS 2000 /* NFR19 (logged, not fatal)                 */
#define S5_SEEK_MAX_MM      250   /* after the bypass: creep this far past the expected line before giving up */
#define S5_SEEK_MAX_MS      4000

/* ---- Junctions (2026-11-11 demo: barcode character -> movement at the next cross-junction) */
#ifndef S5_SENSOR_AXLE_MM
#define S5_SENSOR_AXLE_MM    70   /* MEASURE: LEFT (barcode) sensor to the wheel axle, along the travel
                                     direction. 2026-11-18: junctions are now seen by the left sensor
                                     (S3_JUNC_FROM_LEFT); it reports how far it is already past the cross
                                     line, and the robot drives the rest so it turns ON the crossing */
#endif
#define S5_JUNCTION_CLEAR_MM 60   /* "forward": drive straight this far over the crossing, ignoring the
                                     side branches (they pulled the line follower off at the top right) */
#define S5_JUNCTION_IGNORE_MS 1500 /* after a junction move, ignore new junction events this long */
#define S5_PROFILE_TMO_MS   8000  /* VC waits this long for a scan result. 2026-11-06: 4000 was too short once the servo was slowed to 200 deg/s (a full coarse + fine scan took ~5 s -> step-timeout FAULT) */
#define S5_STEP_TMO_MS      6000
#define S5_BTN_DEBOUNCE     3     /* ticks                                      */
#define S5_SENSOR_FAULT_IS_FATAL 1

/* flg_fault bit: motion_types.h already reserves FAULT_BIT_NO_ECHO (1<<3) for us. */
#define S5_BYPASS_SPEED_MM_S 150  /* speed for the distance moves of the bypass */

#endif /* S5_CONFIG_H */
