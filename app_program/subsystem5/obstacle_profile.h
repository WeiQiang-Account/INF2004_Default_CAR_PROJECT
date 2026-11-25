/* obstacle_profile.h - pure-C obstacle maths (no RTOS, no hardware).
 * Builds the profile (location, width, closest point, left/right clearance)
 * from scan readings and chooses the avoidance action (FR21-FR23).
 * Compiles on a PC: see testing/subsystem5/host_profile_test.c.            */
#ifndef OBSTACLE_PROFILE_H
#define OBSTACLE_PROFILE_H
#include <stdint.h>
#include "s5_config.h"

#define S5_DIST_NO_ECHO  0xFFFFu
#define S5_COARSE_N      5

/* 3-bit action (Tribunal min-bit rule) */
typedef enum {
    S5_ACT_CONTINUE = 0, S5_ACT_STOP, S5_ACT_TURN_LEFT,
    S5_ACT_TURN_RIGHT, S5_ACT_REVERSE_RETRY
} s5_action_t;

typedef struct { int16_t angle; uint16_t dist; } s5_reading_t;

typedef struct {
    s5_reading_t coarse[S5_COARSE_N];
    s5_reading_t closest;                 /* nearest obstacle reading            */
    s5_reading_t left_edge, right_edge;   /* last readings still on the obstacle */
    s5_reading_t left_next, right_next;   /* first reading beyond each edge      */
    uint8_t left_clipped, right_clipped;  /* servo limit hit while still on it   */
    uint8_t have_fine;
} s5_scan_data_t;

typedef struct {
    uint8_t  found;
    uint16_t closest_mm;
    int16_t  closest_angle;
    uint16_t width_mm;
    int16_t  xl_mm, xr_mm;                /* edge lateral offsets, + = LEFT of robot centreline */
    uint16_t clr_l_mm, clr_r_mm;          /* free space beyond each edge                         */
    uint8_t  lclip, rclip;                /* sweep hit the servo limit still on the box (edge unknown) */
    s5_action_t action;
} s5_profile_t;

/* 2026-11-22 obstacle scan log (dashboard): every reading of one scan, the profile, the bypass
   plan and the side-guard pings while passing. Plain C, so S1's JSON code can format it. */
#define S5_OLOG_N  40                     /* scan readings kept                  */
#define S5_OLOG_G  60                     /* guard pings kept (60 ms each = 3.6 s) */
typedef struct {
    uint32_t id;                          /* scan number (0 = none yet)          */
    uint8_t  n, attempt;                  /* readings, rescan number             */
    int16_t  a[S5_OLOG_N];                /* servo angle (90 = ahead, > 90 = left) */
    uint16_t d[S5_OLOG_N];                /* mm, S5_DIST_NO_ECHO = nothing       */
    s5_profile_t p;                       /* incl. action                        */
    int8_t   side;                        /* bypass: +1 left, -1 right, 0 none   */
    int16_t  lat_mm, fwd_mm;              /* planned bypass legs                 */
    uint8_t  result;                      /* 0 running, 1 line found again, 2 paused too close,
                                             3 paused other, 4 fault, 5 test scan (robot still) */
    int16_t  guard_deg;
    uint8_t  ng;                          /* guard pings                         */
    uint16_t g[S5_OLOG_G];
} s5_olog_t;

void s5_scan_init(s5_scan_data_t *sd);
void s5_scan_note(s5_scan_data_t *sd, int angle, uint16_t dist); /* tracks closest */
int  s5_is_obstacle(const s5_scan_data_t *sd, int angle, uint16_t dist); /* same forward depth as closest */

int  s5_lateral_mm(int angle_deg, uint16_t dist);   /* + = left  (angle 90 = ahead) */
int  s5_forward_mm(int angle_deg, uint16_t dist);

void        s5_make_profile(const s5_scan_data_t *sd, s5_profile_t *p);
s5_action_t s5_plan_action(const s5_profile_t *p, int rescans_used);

/* Box-shaped bypass geometry. side_left: 1 = go round the left, 0 = right. */
int s5_bypass_lateral_mm(const s5_profile_t *p, int side_left);
int s5_bypass_forward_mm(const s5_profile_t *p);

/* Wire format to the Vehicle Controller: two explicit-mask words (no C bit-field
 * layout dependence). w0: type[31:28] action[27:25] closest[24:16] width[15:7]
 * w1: clrL[31:23] clrR[22:14] (xl+512)[13:4] rclip[1] lclip[0]                  */
void s5_profile_pack(const s5_profile_t *p, uint32_t w[2], uint32_t type);
void s5_profile_unpack(const uint32_t w[2], s5_profile_t *p);

/* One status byte for telemetry: state(3) | stage(2) | action(3) */
#define S5_STATUS_PACK(state, stage, action) \
    ((uint8_t)((((state) & 7u) << 5) | (((stage) & 3u) << 3) | ((action) & 7u)))
#endif
