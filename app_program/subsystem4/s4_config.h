/* s4_config.h - Buddy 4 tunables (IMU safety + terrain).
 * Every value is #ifndef-guarded so it can be overridden from the makefile.
 * Values marked MEASURE must be confirmed on the real robot (Week 6 A7/A8). */
#ifndef S4_CONFIG_H
#define S4_CONFIG_H

/* ---- Pins / bus (Week 6 pin table: MPU-6050 on I2C0, Grove 3) ------------ */
#define S4_PIN_SDA            4    /* GP4 = I2C0 SDA                           */
#define S4_PIN_SCL            5    /* GP5 = I2C0 SCL                           */
#define S4_I2C_HZ        400000u   /* fast mode                                */
#define S4_MPU_ADDR        0x68u   /* AD0 low (GY-521 default)                 */
/* 2026-11-07: the robot has a GY-511 (LSM303: accelerometer + compass, NO gyro)
 * on GP4/GP5. The driver finds whichever chip answers: MPU-6050 at 0x68/0x69,
 * else LSM303 accelerometer at 0x19/0x18. Without a gyro: pitch comes from the
 * accelerometer only (S4_ALPHA_NOGYRO) and the turn rate from the wheel encoders. */
#define S4_LSM_ADDR        0x19u   /* LSM303DLHC / LSM303AGR accelerometer     */
#define S4_I2C_TMO_US      2000u   /* one transfer must finish within this     */

/* ---- Task priorities (1 = highest; TEAM.md section 4) -------------------- */
#ifndef S4_PRI_SAFETY
#define S4_PRI_SAFETY        10    /* ABOVE Motion (14): safety first (Week 6) */
#endif
#ifndef S4_PRI_TERRAIN
#define S4_PRI_TERRAIN       19    /* below Line Follow, VC and Barcode        */
#endif
#define S4_PERIOD_MS         20    /* NFR13: 50 Hz                             */

/* ---- Mounting: which IMU axis points FORWARD (MEASURE) --------------------
 * 1 = Y forward (X to the right, Z up)  -> pitch rate = +gyro X
 * 0 = X forward (Y to the left,  Z up)  -> pitch rate = -gyro Y
 * Flip S4_PITCH_SIGN if "nose up" shows a NEGATIVE pitch in telemetry.       */
#ifndef S4_FWD_AXIS_Y
#define S4_FWD_AXIS_Y         1
#endif
#ifndef S4_PITCH_SIGN
#define S4_PITCH_SIGN        (-1)   /* 2026-11-07: GY-511 showed nose up (IR end lifted) as NEGATIVE, so flipped */
#endif

/* ---- Calibration (FR16) --------------------------------------------------- */
#define S4_CAL_SAMPLES      100    /* 100 x 20 ms = 2 s                        */
#define S4_CAL_STILL_DPS    3.0f   /* gyro must stay below this (robot still)  */
#define S4_CAL_STILL_G      0.05f  /* |a| must stay within 1 g +/- this        */
#define S4_CAL_TRIES          2    /* VC needs "IMU ready" within 5 s          */

/* ---- Safety (statechart 6.4, A8: MEASURE the thresholds) ----------------- */
#define S4_IMPACT_G          2.5f  /* |a| above this = impact (one sample)     */
#define S4_TILT_DEG         40.0f  /* tilt from vertical above this ...        */
#define S4_TILT_SAMPLES       5    /* ... for 5 x 20 ms = tilt fault           */
/* 2026-11-25: was 30 deg / 60 ms. One wheel on a 50 mm one-side hump tilts the robot
 * ~29 deg (24 deg sideways + 17 deg pitch): that was a tip-over E-stop. 40 deg for
 * 100 ms still catches a real fall (the robot is on its side at 90 deg).        */
/* Compass (GY-511) heading, used by Motion to hold a straight line (2026-11-10).
 * Shown on the dashboard as "Compass heading", LEFT turn = heading goes UP.
 * Check: turn the robot LEFT by hand -> the number must go UP. If it goes
 * DOWN, set S4_MAG_SIGN to -1.                                              */
#ifndef S4_MAG_SIGN
#define S4_MAG_SIGN           1
#endif
#ifndef S4_HDG_ALPHA
#define S4_HDG_ALPHA        0.6f   /* smoothing of the compass (0 = none, 0.9 = heavy) */
#endif
#ifndef S4_TILT_ALPHA_NOGYRO
#define S4_TILT_ALPHA_NOGYRO 0.85f /* no gyro: tilt from smoothed accel (~0.1 s), so shaking is not a tip-over */
#endif
#define S4_CLEAR_SAMPLES     50    /* level and calm for 1 s -> release E-stop */
/* ---- Pick-up detection (FR27, NF21; 2026-11-25) ---------------------------
 * The chassis' VERTICAL speed is integrated from the accelerometer:
 *   v += clip(a_z - 1 g) x 9.81 x dt, then v *= LEAK (forgets slowly, so offsets cannot build up).
 * Picked up = rising faster than S4_LIFT_V_MPS for S4_LIFT_SAMPLES samples in a row.
 * A 10-23 mm hump at <= 0.25 m/s lifts the chassis at < 0.1 m/s; a short jolt is cut by the clip
 * and the leak. Only armed while the robot is RUNNING (picking it up in READY to move it is fine). */
#ifndef S4_LIFT_ENABLE
#define S4_LIFT_ENABLE       1
#endif
#define S4_LIFT_CLIP_G     0.6f    /* vertical acceleration used at most +-0.6 g     */
#define S4_LIFT_LEAK       0.85f   /* per 20 ms sample                                */
#define S4_LIFT_V_MPS      0.25f   /* rising faster than this ...                     */
#define S4_LIFT_SAMPLES       3    /* ... for 3 samples (60 ms) = picked up            */
#define S4_LOST_READS         3    /* failed reads in a row -> IMU LOST        */
#define S4_RETRY_MS         500    /* retry period while LOST                  */

/* ---- Pitch filter and hump detection (FR17, NFR15) ----------------------- */
#define S4_ALPHA            0.98f  /* complementary filter: gyro weight        */
#ifndef S4_ALPHA_NOGYRO
#define S4_ALPHA_NOGYRO     0.80f  /* no gyro (GY-511): smooth the accel pitch, ~80 ms lag. Higher = smoother but slower */
#endif
/* 2026-11-07: start/end are tested on the measured HEIGHT, not the pitch. The
 * whole robot only tilts asin(20/230) = 5 deg on a 2 cm hump, so the old
 * "pitch > 5 deg" start missed real humps.                                    */
#ifndef S4_HUMP_START_MM
#define S4_HUMP_START_MM     8.0f  /* probe height above this (~2 deg) ...      */
#endif
#define S4_CLIMB_SAMPLES      3    /* ... for 3 samples while moving = HUMP_START */
#define S4_HUMP_DROP_MM      3.0f  /* this far below the peak = coming down     */
#define S4_HUMP_END_MM       4.0f  /* probe height below this ...               */
#define S4_LEVEL_SAMPLES      5    /* ... for 100 ms = HUMP_DONE               */
#define S4_RAMP_MM          300    /* still rising after this distance = ramp, dropped (distance, so speed does not matter) */
#define S4_TOP_MM            50    /* no new peak for this distance = on the flat top */
#define S4_HUMP_MAX_MM      511    /* 9-bit event argument                     */
/* Hump height uses the robot as a probe (2026-11-07): the leading ground contact
 * is S4_WHEELBASE_MM ahead of the trailing one, and the trailing one later rolls
 * over the same spot. So  height(lead) = height(trail) + WHEELBASE x sin(pitch),
 * where height(trail) is the lead height stored one wheelbase of travel ago.
 * This gives the real height of any hump shape (a peak, or a top shorter than
 * the robot), which "h += sin(pitch) ds" could not: it gave the AVERAGE height
 * under the robot (~12 mm for the 23 mm course hump).                         */
#ifndef S4_WHEELBASE_MM
#define S4_WHEELBASE_MM     80     /* MEASURED 2026-11-07: wheel axle to ball-caster centre, mm */
#endif
#define S4_PROBE_BIN_MM      5     /* distance step of the stored heights       */
#define S4_PROBE_BINS      ((S4_WHEELBASE_MM + (S4_PROBE_BIN_MM / 2)) / S4_PROBE_BIN_MM)
#if (S4_PROBE_BINS < 4) || (S4_PROBE_BINS > 120)
#error "S4_WHEELBASE_MM must be between 20 and 600 mm"
#endif

/* ---- One-side hump (2026-11-25): only ONE wheel goes over it -------------
 * The robot then leans sideways about the line from the other wheel to the
 * caster: height under the lifted wheel = track x (sideways slope), measured
 * from the accelerometer (a_side / a_z). Same start/end heights as above.     */
#ifndef S4_SIDE_TRACK_MM
#define S4_SIDE_TRACK_MM    110    /* wheel to wheel, = TRACK_WIDTH_MM (S2)    */
#endif
#ifndef S4_ROLL_SIGN
#define S4_ROLL_SIGN        (-1)   /* CHECK: lift the robot's LEFT side by hand: the dashboard must say
                                      "left" (hump trace / roll > 0). If it says right, flip it.
                                      2026-11-25 hump log: right-wheel humps showed as "left" -> -1 */
#endif
#define S4_SIDE_ALPHA       0.8f   /* smoothing of the sideways slope (~0.1 s) */
#define S4_SIDE_RAMP_MM     300    /* leaning for this far = sloped floor, not a hump */
/* 2026-11-25 hump log (10 mm ramp under the right wheel, reported 15-16 mm): the robot already
 * leaned 2-4 mm on the flat (floor / IMU not exactly level) and the peak caught +-2 mm noise.
 * Now: heights are measured from the robot's own lean on the flat just before (follows slowly
 * while level), and the peak is the average of the last S4_SIDE_PEAK_N samples.            */
#define S4_SIDE_BASE_K      0.02f  /* baseline follows the flat-ground lean, ~1 s           */
#define S4_SIDE_PEAK_N       16    /* peak = mean of 16 samples (320 ms, ~20 mm at 60 mm/s). 2nd log:
                                      single bumps of +5..10 mm while on the 10 mm ramp     */
#define S4_HUMP_HOLD_SAMPLES 25   /* 2026-11-26: no NEW hump for 0.5 s after turning or speeding up / braking:
                                      the obstacle bypass (pivot turns, start/stop) gave 4 false humps of
                                      4-18 mm (turns lean the robot sideways, braking tips the nose) */
#define S4_MIN_DS_MM        0.2f   /* "moving" for a hump start: >= 10 mm/s (lifting the robot by hand is no hump) */

/* ---- Motion class (FR18, FR19) ------------------------------------------- */
#define S4_TURN_DPS         30.0f  /* |yaw rate| above this = TURNING          */
#define S4_MOVING_MMPS      20.0f  /* wheel speed above this = MOVING          */
#define S4_ACCEL_G          0.15f  /* forward accel above this = ACCELERATING  */
#define S4_CLASS_SAMPLES      3    /* new class must hold 60 ms (stable)       */

/* ---- Hardware watchdog (NFR20) --------------------------------------------
 * Fed by the IMU Safety task only while BOTH it and Motion Control complete
 * their 20 ms cycles. Off in test builds (tests may pause tasks) and in
 * the S2 motor demo.           */
#include "../subsystem2/motion_config.h"	/* S2_MOTOR_DEMO: no motion task, nothing to watch */
/* 2026-11-06: OFF. With the hardware watchdog running, every microsecond
 * measurement went ~13x too small (ultrasonic, barcode) and, once the us tick
 * was corrected, the board reset before USB came up. Bench tests #6/#7 (watchdog
 * off) were clean with and without the tick fix. Re-enable only after it has
 * been re-tested on the robot (TEST_LOG S4-M04).                               */
#ifndef S4_WATCHDOG_ENABLE
#define S4_WATCHDOG_ENABLE    0
#endif
#define S4_WATCHDOG_MS      100    /* 5 x 20 ms                                */
#define S4_MOTION_STALE_CYC   4    /* motion may miss this many of our cycles  */

#ifndef S4_VERBOSE
#define S4_VERBOSE            1    /* one console line per hump / fault event  */
#endif

#endif /* S4_CONFIG_H */
