/* vehicle_ctrl.c - Vehicle Controller (Team task, implemented by Buddy 5).
 * The ONLY task that makes mission decisions (system statechart, section 5):
 *   top level (3 bits): INIT, READY, RUNNING, PAUSED, FAULT, COMPLETE
 *   RUNNING / Region A (2 bits): LINE_FOLLOW, BARCODE_TURN, OBSTACLE_AVOID, LINE_RECOVERY
 *   RUNNING / Region B: terrain flag (hump), driven by IMU events
 * It handles one event at a time from mbf_vc_events and drives Motion Control
 * only through the motion API (single motor owner).
 *
 * Bypass (box-shaped), side = +1 left / -1 right, obstacle on the opposite side:
 *   B1 turn side*90 -> B2 move lat -> B3 turn -side*90 -> B4 move fwd (guard on)
 *   -> B5 turn -side*90 (face the line) -> B6A move lat-TOL -> B6B creep until the
 *   line is seen inside the +/-TOL window -> B7 turn side*90 -> LINE_FOLLOW.        */
#include "subsystem5.h"
#include "s5_port.h"
#include "s5_hw.h"
#include "vc_events.h"

enum { VC_INIT = 0, VC_READY, VC_RUNNING, VC_PAUSED, VC_FAULT, VC_COMPLETE };
enum { NAV_LINE = 0, NAV_BARCODE, NAV_OBSTACLE, NAV_RECOVERY };
enum { OA_IDLE = 0, OA_WAIT_STOP, OA_WAIT_PROFILE, OA_REVERSE,
       B1_TURN, B2_LAT, B3_TURN, B4_FWD, B5_TURN, B6A_MOVE, B6B_SEEK, B6C_STOP, B7_ALIGN, BC_TURN,
       JC_FWD, JC_TURN, JC_CLEAR, SC_FWD, SC_BACK };   /* junction: drive onto the crossing, turn / drive over it */
enum { CAUSE_NONE = 0, CAUSE_INIT, CAUSE_IMPACT, CAUSE_LINE_LOST, CAUSE_TIMEOUT, CAUSE_SENSOR, CAUSE_RECOVERY, CAUSE_MOTION };

EXPORT ID mbf_vc_events;
static volatile uint32_t g_dropped;
static volatile uint8_t  g_status;

static struct {
    uint8_t  state, nav, hist, step;
    int8_t   side;                 /* +1 left, -1 right */
    uint8_t  on_hump, degraded, cause, use_rescan;
    uint16_t hump_peak_mm;
    uint32_t t_state, t_step, t_seek, lost_since, found_since, rescan_at, buzz_off_at;
    uint32_t lost_acc, lost_tick;  /* leaky line-lost timer (ms) and when it was last updated */
    int      lat_mm, fwd_mm;
    int      b4_odo0, b4_seen_at, b4_seen_d, b4_total;   /* forward leg: start odometer, last guard sighting */
    uint32_t b4_gseq;
    uint8_t  seek_hits, btn_start_cnt, btn_stop_cnt;
} vc;

static uint32_t now_ms(void) { SYSTIM t; (void)tk_get_tim(&t); return (uint32_t)t.lo; }
static void update_status(void)
{
    g_status = (uint8_t)((vc.state & 7u) | ((vc.nav & 3u) << 3) | ((vc.on_hump & 1u) << 5) | ((vc.degraded & 1u) << 6));
}
uint8_t  vc_status_byte(void)      { return g_status; }
uint32_t vc_dropped_events(void)   { return g_dropped; }
uint8_t  vc_fault_cause(void)      { return vc.cause; }   /* why the last FAULT happened (CAUSE_*) */

/* ---------------------------------------------------------------- barcode map + junctions
 * 2026-11-11 demo rules: a barcode character is STORED; at the next cross-junction the
 * robot does the movement the MQTT map gives that character. Map order: F U L R. */
static volatile char     g_map[4];             /* 0 = unset. Written by S1 (Wi-Fi task), read here */
static volatile char     g_bc_pend;            /* stored character, 0 = none */
static volatile uint16_t g_j_count;
static volatile uint8_t  g_j_act;
static volatile char     g_j_char;
static volatile uint16_t g_j_past;                   /* mm the junction sensor was already past the crossing */
static uint32_t          g_j_ignore_until;
static volatile uint16_t g_lost_ms;

void s5_set_barcode_map(const char m[4])
{
    for (int i = 0; i < 4; i++) { g_map[i] = (m[i] == '-') ? 0 : m[i]; }
    S5_PRINT("[VC] barcode map: forward %c, U-turn %c, left %c, right %c\n",
             g_map[0] ? g_map[0] : '-', g_map[1] ? g_map[1] : '-', g_map[2] ? g_map[2] : '-', g_map[3] ? g_map[3] : '-');
}
void s5_get_barcode_map(char m[4]) { for (int i = 0; i < 4; i++) { m[i] = g_map[i] ? g_map[i] : '-'; } }
char s5_barcode_pending(void)      { return g_bc_pend; }
uint8_t s5_barcode_action(char c)
{
    static const uint8_t act[4] = { S5_JA_FORWARD, S5_JA_UTURN, S5_JA_LEFT, S5_JA_RIGHT };
    if (c == 0) { return S5_JA_NONE; }
    for (int i = 0; i < 4; i++) { if (g_map[i] == c) { return act[i]; }
    }
    return S5_JA_NONE;                                /* not in the map: just go forward */
}
uint16_t s5_junction_count(void)     { return g_j_count; }
uint8_t  s5_junction_last_act(void)  { return g_j_act; }
char     s5_junction_last_char(void) { return g_j_char; }
uint16_t s5_line_lost_ms(void)       { return g_lost_ms; }

/* ---------------------------------------------------------------- posting API */
int vc_post2(uint32_t w0, uint32_t w1)
{
    uint32_t m[2] = { w0, w1 };
    UINT n = (VC_EV_TYPE(w0) == VC_EV_PROFILE) ? 8 : 4;
    if (tk_snd_mbf(mbf_vc_events, m, n, TMO_POL) != E_OK) { g_dropped++; return -1; }
    return 0;
}
int vc_post(uint32_t w0) { return vc_post2(w0, 0); }

EXPORT void s5_scan_request(UINT bits) { (void)tk_set_flg(flg_scan_req, bits); }

/* ---------------------------------------------------------------- buzzer (GP22, PWM slice 3) */
/* 2026-11-20: short tunes (barcode read). Notes = {Hz (0 = silence), ms}; the PWM runs at 1 MHz
   (divider = clock in MHz), so wrap = 1e6 / Hz - 1. */
typedef struct { uint16_t hz, ms; } s5_note_t;
static const s5_note_t s_tune_ok[] = { {1047, 70}, {0, 25}, {1319, 70}, {0, 25}, {1568, 140} };   /* C6 E6 G6: rising "got it" */
static const s5_note_t *s_tune; static uint8_t s_tune_n, s_tune_i; static uint32_t s_tune_at;
static void tone(unsigned hz)
{
    if (hz == 0u) { s5_pwm_level(S5_PIN_BUZZER, 0u); return; }
    UW wrap = 1000000u / hz - 1u;
    (void)pwm_set_wrap(S5_PIN_BUZZER, wrap);
    s5_pwm_level(S5_PIN_BUZZER, wrap / 2u);
}
static void buzz(unsigned ms_on)
{
    s_tune = 0;                                       /* a plain beep stops a tune */
    (void)pwm_set_wrap(S5_PIN_BUZZER, 499u);
    s5_pwm_level(S5_PIN_BUZZER, 250u);               /* 2 kHz, 50 % */
    vc.buzz_off_at = now_ms() + ms_on;
}
static void play(const s5_note_t *t, uint8_t n)
{
    if (vc.buzz_off_at) { return; }                       /* a warning beep is on: it wins */
    s_tune = t; s_tune_n = n; s_tune_i = 0; s_tune_at = now_ms() + t[0].ms;
    tone(t[0].hz);
}
static void buzz_tick(void)
{
    if (vc.buzz_off_at && (int32_t)(now_ms() - vc.buzz_off_at) >= 0) { s5_pwm_level(S5_PIN_BUZZER, 0u); vc.buzz_off_at = 0; }
    if (s_tune && (int32_t)(now_ms() - s_tune_at) >= 0) {
        if (++s_tune_i >= s_tune_n) { s_tune = 0; tone(0); (void)pwm_set_wrap(S5_PIN_BUZZER, 499u); }
        else { tone(s_tune[s_tune_i].hz); s_tune_at = now_ms() + s_tune[s_tune_i].ms; }
    }
}

/* ---------------------------------------------------------------- helpers */
/* line-following speed: S5_CRUISE_MM_S at start-up, changeable from MQTT {"cmd":"speed","v":N} */
static volatile uint16_t g_cruise = S5_CRUISE_MM_S;
static volatile uint8_t  g_cruise_new;
void     s5_set_cruise(int mm_s)
{
    if (mm_s < S5_CRUISE_MIN_MM_S) { mm_s = S5_CRUISE_MIN_MM_S; }
    if (mm_s > S5_CRUISE_MAX_MM_S) { mm_s = S5_CRUISE_MAX_MM_S; }
    g_cruise = (uint16_t)mm_s; g_cruise_new = 1;
}
uint16_t s5_cruise(void) { return g_cruise; }

/* barcode test scan: request from S1 (Wi-Fi task), carried out in tick() */
static volatile int16_t g_sc_d, g_sc_v;
static volatile uint8_t g_sc_req, g_sc_back, g_sc_active;
int s5_bcscan_request(int d, int v, int back)
{
    uint8_t st = vc_status_byte() & 7u;
    if ((st != VC_READY && st != VC_COMPLETE) || g_sc_active) { return -1; }
    if (d < 50) { d = 50; }
    if (d > 800) { d = 800; }
    if (v < 20) { v = 20; }
    if (v > 150) { v = 150; }
    g_sc_d = (int16_t)d; g_sc_v = (int16_t)v; g_sc_back = back ? 1u : 0u; g_sc_req = 1;
    return 0;
}
int s5_bcscan_active(void) { return g_sc_active || g_sc_req; }

/* 2026-11-22 dashboard "Scan + go round": from READY, do one obstacle stop-scan-bypass on its own
   (no line following before it). line = 1: then find the line and follow on as in a mission;
   line = 0: drive back to where the line would be, face forward and stop (READY). */
static volatile uint8_t g_ob_req, g_ob_test, g_ob_line;
int s5_obypass_request(int line)
{
    uint8_t st = vc_status_byte() & 7u;
    if ((st != VC_READY && st != VC_COMPLETE) || g_sc_active || g_sc_req || g_ob_req) { return -1; }
    g_ob_line = line ? 1u : 0u; g_ob_req = 1;
    return 0;
}
static int g_v_sent = -1;                           /* line speed last sent to Motion */
static int cruise_speed(void)
{
    int v = g_cruise;
    if (vc.degraded && v > S5_CRUISE_DEGRADED_MM_S) { v = S5_CRUISE_DEGRADED_MM_S; }
    if ((S5_BC_SLOW_MM_S > 0) && (v > S5_BC_SLOW_MM_S) && s5_hook_barcode_active()) { v = S5_BC_SLOW_MM_S; }
    return v;
}
static void cruise(void)
{
    int v = cruise_speed();
    g_v_sent = v;
    s5_motion_drive(v);
}

static void to_state(int s) { vc.state = (uint8_t)s; vc.t_state = now_ms(); update_status(); }

static void enter_fault(int cause)
{
    s5_motion_stop();
    s5_scan_request(S5_REQ_GUARD_OFF);
    g_ob_test = 0; g_ob_req = 0;
    vc.cause = (uint8_t)cause; vc.step = OA_IDLE; vc.lost_since = 0; vc.found_since = 0; vc.lost_acc = 0; vc.rescan_at = 0;
    if (vc.nav == NAV_OBSTACLE || vc.nav == NAV_RECOVERY) { s5_olog_result(4); }
    to_state(VC_FAULT);
    buzz(1000);
    S5_PRINT("[VC] FAULT cause=%d\n", cause);
}

static void pause_mission(const char *why)
{
    vc.hist = vc.nav;                                /* shallow history (H) */
    s5_motion_stop();
    s5_scan_request(S5_REQ_GUARD_OFF);
    vc.lost_since = 0; vc.found_since = 0; vc.lost_acc = 0; vc.rescan_at = 0;
    if (vc.nav == NAV_OBSTACLE || vc.nav == NAV_RECOVERY) { s5_olog_result((why[0] == 't' && why[1] == 'o' && why[2] == 'o') ? 2 : 3); }
    to_state(VC_PAUSED);
    buzz(300);
    S5_PRINT("[VC] PAUSED (%s), history nav=%d\n", why, vc.hist);
}

static void nav_to(int n) { if (n != vc.nav) { vc.lost_since = 0; vc.found_since = 0; vc.lost_acc = 0; } vc.nav = (uint8_t)n; update_status(); }   /* fresh line-lost timer per mode */

/* 2026-11-23: the step timeout grows with the length of a move. A fixed 6 s was too short for the
   ~720 mm forward leg once the robot stopped 30 cm from the box: 85 % at 150 mm/s + the last 15 %
   at the 60 mm/s approach speed ~ 6.0-6.5 s -> "step timeout" FAULT in the middle of a good bypass.
   Allow an average of 50 mm/s + 2 s, never less than S5_STEP_TMO_MS (turns keep 6 s). */
static uint32_t g_step_tmo = S5_STEP_TMO_MS;
static void step_to(int s) { vc.step = (uint8_t)s; vc.t_step = now_ms(); g_step_tmo = S5_STEP_TMO_MS; }
static void move_tmo(int mm)
{
    uint32_t a = (uint32_t)(mm < 0 ? -mm : mm);
    uint32_t t = 2000u + (a * 1000u) / 50u;
    g_step_tmo = (t > S5_STEP_TMO_MS) ? t : S5_STEP_TMO_MS;
}

static void finish_bypass(void)
{
    s5_olog_result(1);
    if (g_ob_test && !g_ob_line) {                   /* dashboard test: stop here */
        g_ob_test = 0;
        s5_motion_stop();
        s5_scan_request(S5_REQ_BYPASS_DONE);
        nav_to(NAV_LINE); vc.step = OA_IDLE;
        to_state(VC_READY);
        S5_PRINT("[VC] test bypass done - READY\n");
        return;
    }
    g_ob_test = 0;
    s5_scan_request(S5_REQ_BYPASS_DONE);             /* S5: reset attempts, unlatch, back to monitor */
    nav_to(NAV_LINE); vc.step = OA_IDLE;
    cruise();
    S5_PRINT("[VC] line re-acquired, %u ms since recovery start\n", (unsigned)(now_ms() - vc.t_seek));
}

/* ---------------------------------------------------------------- obstacle sequence */
/* 2026-11-23: obstacle loop guard + carry on when the obstacle is taken away while PAUSED */
static uint32_t g_enc_t[S5_LOOP_N];                  /* times of the last obstacle stops */
static uint8_t  g_enc_n, g_pause_obst;
static uint32_t g_clear_since;
static void pause_obstacle(const char *why) { pause_mission(why); g_pause_obst = 1; g_clear_since = 0; }

static void oa_begin(void)                           /* FR23 handoff: stop first, scan only at v = 0 */
{
    uint32_t t = now_ms();
    for (int i = 0; i < S5_LOOP_N - 1; i++) { g_enc_t[i] = g_enc_t[i + 1]; }
    g_enc_t[S5_LOOP_N - 1] = t;
    if (g_enc_n < S5_LOOP_N) { g_enc_n++; }
    if (g_enc_n >= S5_LOOP_N && (t - g_enc_t[0]) < S5_LOOP_MS) {
        g_enc_n = 0;                                 /* stopped 3 x in 20 s without getting round: a loop */
        s5_motion_stop();
        pause_obstacle("obstacle loop - move or remove the obstacle");
        return;
    }
    nav_to(NAV_OBSTACLE);
    vc.use_rescan = 0;
    s5_motion_clear_done();
    s5_motion_stop();
    step_to(OA_WAIT_STOP);
}

static void issue_step(int s)
{
    s5_motion_clear_done();
    step_to(s);
    switch (s) {
    case B1_TURN:  s5_motion_turn( vc.side * 90);              break;
    case B2_LAT:   s5_motion_move(vc.lat_mm); move_tmo(vc.lat_mm); break;
    case B3_TURN:  s5_motion_turn(-vc.side * 90);              break;
    case B4_FWD:   s5_scan_request(vc.side > 0 ? S5_REQ_GUARD_R : S5_REQ_GUARD_L);   /* obstacle is on the other side */
                   { uint16_t gd; vc.b4_gseq = s5_guard_reading(&gd); }
                   vc.b4_odo0 = s5_odometer_mm(); vc.b4_seen_at = -1; vc.b4_seen_d = 0; vc.b4_total = vc.fwd_mm;
                   s5_motion_move(vc.fwd_mm); move_tmo(vc.fwd_mm); break;
    case B5_TURN:  s5_scan_request(S5_REQ_GUARD_OFF);
                   s5_motion_turn(-vc.side * 90);              break;
    case B6A_MOVE: vc.seek_hits = 0;
                   s5_motion_move((g_ob_test && !g_ob_line) ? vc.lat_mm : (vc.lat_mm - S5_LINE_TOL_MM));
                   move_tmo(vc.lat_mm); break;
    case B7_ALIGN: s5_motion_turn( vc.side * 90);              break;
    case OA_REVERSE: s5_motion_move(-S5_REVERSE_MM);           break;
    case JC_FWD: {                                                      /* axle onto the crossing */
                   int d = (int)S5_SENSOR_AXLE_MM - (int)g_j_past;
                   s5_motion_move(d < 5 ? 5 : d);              break; }
    case JC_CLEAR: s5_motion_move(S5_JUNCTION_CLEAR_MM);       break;   /* straight over it */
    case JC_TURN:  s5_motion_turn(g_j_act == S5_JA_LEFT ? 90 : g_j_act == S5_JA_RIGHT ? -90 : 180); break;
    default: break;
    }
}

static void start_seek(void)
{
    nav_to(NAV_RECOVERY);
    step_to(B6B_SEEK);
    vc.t_seek = now_ms();
    vc.seek_hits = 0;
    s5_motion_drive(S5_CREEP_MM_S);
}

static void on_move_done(void)
{
    switch (vc.step) {
    case OA_WAIT_STOP:                               /* v = 0 confirmed: now the sweep is trustworthy */
        s5_scan_request(vc.use_rescan ? S5_REQ_RESCAN : S5_REQ_SCAN);
        step_to(OA_WAIT_PROFILE); break;
    case OA_REVERSE:
        s5_scan_request(S5_REQ_RESCAN);
        step_to(OA_WAIT_PROFILE); break;
    case B1_TURN: issue_step(B2_LAT);  break;
    case B2_LAT:  issue_step(B3_TURN); break;
    case B3_TURN: issue_step(B4_FWD);  break;
    case B4_FWD: {                                   /* past the obstacle? (see S5_PASS_SEE_MM) */
        int done = s5_odometer_mm() - vc.b4_odo0;
        if (vc.b4_seen_at >= 0) {
            int need = vc.b4_seen_at + (vc.b4_seen_d * S5_GUARD_FWD_PCT) / 100 + S5_ROBOT_LENGTH_MM + S5_SAFETY_MARGIN_MM;
            int more = need - done;
            if (more > S5_PASS_MAX_MM - vc.b4_total) { more = S5_PASS_MAX_MM - vc.b4_total; }
            if (more > S5_PASS_MIN_EXTRA_MM) {                         /* still beside it: keep going, guard stays on */
                S5_PRINT("[VC] obstacle still beside the robot (seen %d mm at %d mm): %d mm more\n",
                         vc.b4_seen_d, vc.b4_seen_at, more);
                vc.b4_total += more;
                s5_olog_plan(vc.side, vc.lat_mm, vc.b4_total);
                s5_motion_clear_done(); s5_motion_move(more); move_tmo(more); vc.t_step = now_ms();
                break;
            }
        }
        issue_step(B5_TURN); break;
    }
    case B5_TURN:
        nav_to(NAV_RECOVERY); vc.t_seek = now_ms();
        if (vc.lat_mm - S5_LINE_TOL_MM > 20) { issue_step(B6A_MOVE); }
        else if (g_ob_test && !g_ob_line) { issue_step(B7_ALIGN); }
        else { start_seek(); }
        break;
    case B6A_MOVE: if (g_ob_test && !g_ob_line) { issue_step(B7_ALIGN); } else { start_seek(); } break;
    case B6C_STOP: issue_step(B7_ALIGN); break;     /* turn only after the stop is acknowledged */
    case B7_ALIGN: g_enc_n = 0; finish_bypass(); break;   /* a real bypass done: not a loop */
    case BC_TURN:  nav_to(NAV_LINE); vc.step = OA_IDLE; cruise(); break;
    case JC_FWD:   issue_step(JC_TURN); break;
    case JC_TURN:
    case JC_CLEAR:                                   /* junction done: back to line following */
        g_j_ignore_until = now_ms() + S5_JUNCTION_IGNORE_MS;
        nav_to(NAV_LINE); vc.step = OA_IDLE; cruise(); break;
    default: break;
    }
}

static void junction_begin(void)
{
    static const char *const nm[] = { "forward (nothing stored)", "forward", "U-turn", "left", "right" };
    char c = g_bc_pend;
    uint8_t a = s5_barcode_action(c);
    g_bc_pend = 0;                                   /* used up */
    g_j_char  = c;
    g_j_act   = (a == S5_JA_NONE) ? S5_JA_FORWARD : a;
    g_j_count++;
    S5_PRINT("[VC] junction %u: barcode '%c' -> %s\n", (unsigned)g_j_count, c ? c : '-', nm[a < 5 ? a : 0]);
    nav_to(NAV_BARCODE);
    if (g_j_act == S5_JA_FORWARD) { issue_step(JC_CLEAR); }
    else { issue_step(JC_FWD); }
}

static void on_profile(const uint32_t w[2])
{
    if (vc.step != OA_WAIT_PROFILE) { return; }          /* stale */
    s5_profile_t p; s5_profile_unpack(w, &p);
    S5_PRINT("[VC] profile: action=%d closest=%u width=%u clrL=%u clrR=%u\n",
              (int)p.action, p.closest_mm, p.width_mm, p.clr_l_mm, p.clr_r_mm);
    switch (p.action) {
    case S5_ACT_CONTINUE:
        finish_bypass(); break;                      /* nothing in the way after all */
    case S5_ACT_TURN_LEFT:
    case S5_ACT_TURN_RIGHT: {
        int left = (p.action == S5_ACT_TURN_LEFT);
        vc.side   = left ? 1 : -1;
        vc.lat_mm = s5_bypass_lateral_mm(&p, left);
        vc.fwd_mm = s5_bypass_forward_mm(&p);
        S5_PRINT("[VC] bypass %s: lateral %d mm, forward %d mm\n", left ? "LEFT" : "RIGHT", vc.lat_mm, vc.fwd_mm);
        s5_olog_plan(vc.side, vc.lat_mm, vc.fwd_mm);
        issue_step(B1_TURN); break; }
    case S5_ACT_REVERSE_RETRY:
        issue_step(OA_REVERSE); break;
    case S5_ACT_STOP:
    default:
        vc.use_rescan = 1; vc.rescan_at = now_ms() + 500;
        vc.step = OA_IDLE; break;                    /* blocked: look again in 500 ms (bounded by S5's rescan limit) */
    }
}

/* ---------------------------------------------------------------- mission control */
static void start_run(void)
{
    if (s5_servo_is_manual()) { s5_servo_manual(-1); }           /* dashboard servo test: back to automatic */
    g_sc_active = 0; g_sc_req = 0;                           /* START ends a barcode test scan */
    g_ob_test = 0; g_ob_req = 0;                             /* ... and a test bypass */
    g_pause_obst = 0; g_enc_n = 0;
    s5_scan_request(S5_REQ_GUARD_OFF);                       /* fresh start: re-arm obstacle detection */
    s5_motion_reset();   /* 2026-11-07: an E-stop while READY (robot picked up / knocked) left S2 in
                            FAULT, which ignores DRIVE, so START did nothing. No-op if S2 is fine. */
    to_state(VC_RUNNING); nav_to(NAV_LINE); vc.step = OA_IDLE; vc.lost_since = 0; vc.found_since = 0; vc.lost_acc = 0;
    g_bc_pend = 0; g_j_ignore_until = now_ms();                /* fresh run: nothing stored */
    cruise();
    S5_PRINT("[VC] RUNNING\n");
}

static void resume(void)
{
    g_pause_obst = 0; g_clear_since = 0;
    if (s5_servo_is_manual()) { s5_servo_manual(-1); }
    s5_motion_reset();                               /* same as start_run(): clear an S2 E-stop seen while PAUSED */
    to_state(VC_RUNNING);
    switch (vc.hist) {
    case NAV_OBSTACLE:                               /* restart the scan from standstill */
        nav_to(NAV_OBSTACLE); vc.use_rescan = 1; s5_scan_request(S5_REQ_RESCAN); step_to(OA_WAIT_PROFILE); break;
    case NAV_RECOVERY:
        start_seek(); break;
    default:                                         /* LINE_FOLLOW, or a barcode turn that was interrupted */
        nav_to(NAV_LINE); vc.step = OA_IDLE; cruise(); break;
    }
    S5_PRINT("[VC] RESUMED nav=%d\n", vc.nav);
}

static void on_start(void)
{
    switch (vc.state) {
    case VC_READY:    start_run(); break;
    case VC_PAUSED:   resume();    break;
    case VC_FAULT:    s5_motion_reset(); to_state(VC_INIT); break;     /* S2 accepts reset only once the cause is cleared */
    case VC_COMPLETE: to_state(VC_READY); break;
    default: break;
    }
}
static void on_stop(void)
{
    if (vc.step == SC_FWD || vc.step == SC_BACK) {  /* stop a barcode test scan */
        s5_motion_stop(); vc.step = OA_IDLE; g_sc_active = 0; g_sc_req = 0; return;
    }
    if (vc.state == VC_RUNNING) { pause_mission("stop pressed"); }
    else if (vc.state == VC_PAUSED) { g_ob_test = 0; g_pause_obst = 0; to_state(VC_READY); nav_to(NAV_LINE); }   /* cancel */
}

static void on_event(const uint32_t w[2])
{
    unsigned type = VC_EV_TYPE(w[0]);
    uint32_t arg  = VC_EV_ARG(w[0]);

    if (type == VC_EV_IMPACT) { if (vc.state == VC_RUNNING || vc.state == VC_PAUSED) { enter_fault(CAUSE_IMPACT); } return; }
    if (type == VC_EV_IMU_LOST) { vc.degraded = 1; update_status(); if (vc.state == VC_RUNNING && vc.nav == NAV_LINE) { cruise(); } return; }
    if (type == VC_EV_HUMP_START) { vc.on_hump = 1; update_status(); return; }
    if (type == VC_EV_HUMP_DONE)  { vc.on_hump = 0; vc.hump_peak_mm = (uint16_t)(arg & 0x1FF); update_status();
                                    S5_PRINT("[VC] hump peak %u mm\n", vc.hump_peak_mm); return; }
    if (type == VC_EV_SENSOR_FAULT) {
        if (arg && S5_SENSOR_FAULT_IS_FATAL && vc.state == VC_RUNNING) { enter_fault(CAUSE_SENSOR); }
        return;
    }
    if (type == VC_EV_BARCODE && S5_BC_TUNE && VC_BARCODE_VALID(arg)) {   /* 2026-11-20: a whole barcode was read */
        play(s_tune_ok, (uint8_t)(sizeof(s_tune_ok) / sizeof(s_tune_ok[0])));
    }
    if (vc.state != VC_RUNNING) { return; }              /* everything below only matters while running */

    switch (type) {
    case VC_EV_BARCODE:                              /* 2026-11-11: store it; act at the next junction */
        if (vc.nav != NAV_LINE || !VC_BARCODE_VALID(arg)) { break; }     /* ignored during bypass */
        g_bc_pend = VC_BARCODE_CHAR(arg);
        S5_PRINT("[VC] barcode '%c' stored (map -> action %u)\n", g_bc_pend, (unsigned)s5_barcode_action(g_bc_pend));
        break;
    case VC_EV_JUNCTION:
        if (vc.nav == NAV_LINE && vc.step == OA_IDLE && (int32_t)(now_ms() - g_j_ignore_until) >= 0) {
            g_j_past = (uint16_t)(S3_JUNC_ARG_IS_MM ? (arg & 0xFFu) : 0u);   /* S3: mm already past the cross line */
            junction_begin();
        }
        break;
    case VC_EV_LINE_LOST:  if (vc.nav == NAV_LINE && !vc.lost_since) { vc.lost_since = now_ms(); } break;
    case VC_EV_LINE_FOUND: if (s5_hook_line_lost() < 0) { vc.lost_since = 0; } break;   /* polled path decides (needs a steady line) */
    case VC_EV_OBSTACLE:
        if (vc.nav == NAV_LINE) {
            oa_begin();
        } else if (vc.nav != NAV_OBSTACLE) {         /* S5 sends it again while the box is still there */
            S5_PRINT("[VC] obstacle at %u mm while nav=%d: not line following yet, waiting\n", (unsigned)arg, (int)vc.nav);
        } else {
            /* already handling it */
        }
        break;
    case VC_EV_PROFILE:    on_profile(w); break;
    case VC_EV_TOO_CLOSE:  if (vc.nav == NAV_OBSTACLE && vc.step == B4_FWD) { pause_mission("too close during bypass"); } break;
    case VC_EV_NO_PATH:    if (vc.nav == NAV_OBSTACLE) { vc.step = OA_IDLE; pause_obstacle("no clear path after rescans"); } break;
    case VC_EV_FINISH:     s5_motion_stop(); to_state(VC_COMPLETE); buzz(600); S5_PRINT("[VC] MISSION COMPLETE, hump peak %u mm\n", vc.hump_peak_mm); break;
    default: break;
    }
}

/* ---------------------------------------------------------------- 10 ms housekeeping */
static int btn(unsigned pin, uint8_t *cnt)
{
    if (!s5_gpio_get(pin)) { if (*cnt < 255) { (*cnt)++; } } else { *cnt = 0; }      /* active low, pull-up */
    return *cnt == S5_BTN_DEBOUNCE;                                           /* fires once per press */
}

static void tick(void)
{
    uint32_t t = now_ms();
    buzz_tick();

    int go_start = btn(S5_PIN_BTN_START, &vc.btn_start_cnt);
    int go_stop  = btn(S5_PIN_BTN_STOP,  &vc.btn_stop_cnt);
    int r = s5_hook_remote_poll();
    if (r == 1) { go_start = 1; }
    if (r == 2) { go_stop = 1; }
    if (go_stop) {  on_stop(); }                          /* stop wins over start */
    else if (go_start) { on_start(); }

    if ((vc.state == VC_RUNNING || vc.state == VC_PAUSED) && s5_motion_faulted()) { enter_fault(CAUSE_MOTION); }

    /* ---- test bypass (dashboard): stop-scan-go round from READY ---- */
    if (g_ob_req && (vc.state == VC_READY || vc.state == VC_COMPLETE) && vc.step == OA_IDLE) {
        g_ob_req = 0; g_ob_test = 1;
        if (s5_servo_is_manual()) { s5_servo_manual(-1); }
        s5_motion_reset();
        s5_scan_request(S5_REQ_GUARD_OFF);
        to_state(VC_RUNNING);
        oa_begin();                                  /* stop (already still) -> scan -> plan -> bypass */
        S5_PRINT("[VC] test bypass (%s)\n", g_ob_line ? "then find the line" : "stop where the line would be");
    }

    /* ---- barcode test scan (dashboard): straight over the barcode, slowly, then back ---- */
    if (g_sc_req && (vc.state == VC_READY || vc.state == VC_COMPLETE) && vc.step == OA_IDLE) {
        g_sc_req = 0; g_sc_active = 1;
        if (s5_servo_is_manual()) { s5_servo_manual(-1); }
        s5_motion_reset();
        s5_motion_clear_done(); s5_motion_move_v(g_sc_d, g_sc_v); step_to(SC_FWD);
        S5_PRINT("[VC] barcode scan: %d mm at %d mm/s%s\n", g_sc_d, g_sc_v, g_sc_back ? ", then back" : "");
    }
    if (vc.step == SC_FWD || vc.step == SC_BACK) {
        uint32_t limit = (uint32_t)g_sc_d * 1000u / (uint32_t)g_sc_v + 4000u;
        if (vc.state != VC_READY && vc.state != VC_COMPLETE) { vc.step = OA_IDLE; g_sc_active = 0; }
        else if (s5_motion_wait_done(TMO_POL) == E_OK) {
            if (vc.step == SC_FWD && g_sc_back) { s5_motion_clear_done(); s5_motion_move_v(-g_sc_d, g_sc_v); step_to(SC_BACK); }
            else { vc.step = OA_IDLE; g_sc_active = 0; S5_PRINT("[VC] barcode scan done\n"); }
        } else if (t - vc.t_step > limit) { s5_motion_stop(); vc.step = OA_IDLE; g_sc_active = 0; }
    }

    /* PAUSED because of an obstacle and the way ahead is now clear for 1 s: carry on by itself */
    if (vc.state == VC_PAUSED && g_pause_obst) {
        uint16_t d = s5_last_distance_mm();
        if (d == 0xFFFFu || d >= S5_OBSTACLE_TRIGGER_MM + S5_UNLATCH_MARGIN_MM) {
            if (!g_clear_since) { g_clear_since = t; }
            else if (t - g_clear_since >= S5_CLEAR_RESUME_MS) { S5_PRINT("[VC] obstacle gone - carrying on\n"); resume(); }
        } else { g_clear_since = 0; }
    }

    switch (vc.state) {
    case VC_INIT:
        /* READY only once Motion passed its self-test, the IMU is calibrated (or LOST) and the
           IR sensors are calibrated: otherwise START would drive with no steering */
        if (s5_motion_ready() && s5_hook_imu_ready() && s5_hook_line_ready()) { to_state(VC_READY); S5_PRINT("[VC] READY - press START (GP20)\n"); }
        else if (s5_motion_ready() && s5_hook_imu_ready()) {
            /* only the IR calibration is missing: wait as long as it takes (S3 keeps retrying), no FAULT */
            if (t - vc.t_state > S5_INIT_TMO_MS) { vc.t_state = t; S5_PRINT("[VC] waiting for IR calibration - sweep the sensors over black and white\n"); }
        }
        else if (t - vc.t_state > S5_INIT_TMO_MS) { enter_fault(CAUSE_INIT); }
        break;

    case VC_RUNNING:
        if (vc.step == B4_FWD) {                       /* forward leg: note every guard echo of the obstacle */
            uint16_t gd; uint32_t gs = s5_guard_reading(&gd);
            if (gs != vc.b4_gseq) {
                vc.b4_gseq = gs;
                if (gd != S5_DIST_NO_ECHO && gd < S5_PASS_SEE_MM) {
                    vc.b4_seen_at = s5_odometer_mm() - vc.b4_odo0; vc.b4_seen_d = (int)gd;
                }
            }
        }
        if (vc.rescan_at && (int32_t)(t - vc.rescan_at) >= 0) {
            vc.rescan_at = 0; vc.use_rescan = 1; s5_scan_request(S5_REQ_RESCAN); step_to(OA_WAIT_PROFILE);
        }
        if (vc.step == B6B_SEEK) {                    /* creep until the original line shows up in the window */
            uint32_t el = t - vc.t_seek;
            int moved = (int)(el * S5_CREEP_MM_S / 1000u);                        /* time-based distance estimate */
            if (s5_hook_line_detected()) { if (++vc.seek_hits >= 2) {                  /* 2 ticks = 20 ms debounce */
                    if (el > S5_RECOVERY_TARGET_MS) { S5_PRINT("[VC] NFR19 exceeded: %u ms\n", (unsigned)el); }
                    s5_motion_clear_done(); s5_motion_stop(); step_to(B6C_STOP);
            } } else { vc.seek_hits = 0; }
            if (vc.step == B6B_SEEK && (moved > S5_SEEK_MAX_MM || el > S5_SEEK_MAX_MS)) { enter_fault(CAUSE_RECOVERY); }
        } else if (vc.step == B6A_MOVE && s5_hook_line_detected() && ++vc.seek_hits >= 2) {
            /* 2026-11-11: the line came up sooner than the (estimated) lateral distance: stop on it */
            s5_motion_clear_done(); s5_motion_stop(); step_to(B6C_STOP);
        } else if (vc.step != OA_IDLE && vc.step != OA_WAIT_PROFILE) {
            if (s5_motion_wait_done(TMO_POL) == E_OK) { on_move_done(); }
            else if (t - vc.t_step > g_step_tmo) { enter_fault(CAUSE_TIMEOUT); }
        } else if (vc.step == OA_WAIT_PROFILE && t - vc.t_step > S5_PROFILE_TMO_MS) {
            enter_fault(CAUSE_TIMEOUT);
        }
        if (vc.nav == NAV_LINE) {
            int lost = s5_hook_line_lost();
            if (lost >= 0) {
                /* 2026-11-11: LEAKY timer. Lost time adds up; time on the line takes it off
                   twice as fast. The old "reset only after 1 s of steady line" kept counting
                   during normal following (the line brushes the edge sensor on bends), so the
                   dashboard bar only ever went up. Circling off the end of the line is mostly
                   "lost", so it still reaches 3 s and FAULTs.                              */
                uint32_t dt = vc.lost_tick ? (t - vc.lost_tick) : 0u;
                if (dt > 100u) { dt = 100u; }                    /* after a pause / long gap */
                if (lost) { vc.lost_acc += dt; }
                else { vc.lost_acc = (vc.lost_acc > 2u * dt) ? (vc.lost_acc - 2u * dt) : 0u; }
                vc.lost_since = vc.lost_acc ? 1u : 0u;       /* keeps the event path quiet */
                if (vc.lost_acc > S5_LINE_LOST_TMO_MS) { enter_fault(CAUSE_LINE_LOST); }
            } else if (vc.lost_since) {                 /* no Line Follow status: event-based */
                if (s5_hook_line_detected()) { vc.lost_since = 0; }
                else if (t - vc.lost_since > S5_LINE_LOST_TMO_MS) { enter_fault(CAUSE_LINE_LOST); }
            }
        }
        break;
    default: break;
    }
    vc.lost_tick = t;
    if (g_cruise_new) {                              /* new speed from MQTT: use it now if following the line */
        g_cruise_new = 0;
        if (vc.state == VC_RUNNING && vc.nav == NAV_LINE && vc.step == OA_IDLE) { cruise(); }
        S5_PRINT("[VC] line-following speed %u mm/s\n", (unsigned)g_cruise);
    }
    /* 2026-11-19: slow down over a barcode, back to the set speed after it */
    if (vc.state == VC_RUNNING && vc.nav == NAV_LINE && vc.step == OA_IDLE && cruise_speed() != g_v_sent) { cruise(); }
    g_lost_ms = (vc.state == VC_RUNNING && vc.nav == NAV_LINE)
              ? (uint16_t)((vc.lost_acc > 60000u) ? 60000u : vc.lost_acc) : 0u;
}

EXPORT void s5_vc_task(INT stacd, void *exinf)
{
    UB *b;
    UINT i;
    uint32_t m[2];
    INT n;

    (void)stacd; (void)exinf;
    s5_pwm_unreset();
    s5_gpio_in_init(S5_PIN_BTN_START, 1, 0);          /* Robo Pico buttons: active low, pull-up */
    s5_gpio_in_init(S5_PIN_BTN_STOP,  1, 0);
    s5_pwm_start(S5_PIN_BUZZER, S5_SYS_CLK_MHZ, 499u);   /* 2 kHz, off until buzz() */

    b = (UB*)&vc;
    for (i = 0; i < sizeof vc; i++) { b[i] = 0; }
    vc.side = 1;
    to_state(VC_INIT);
    S5_PRINT("[VC] INITIALISING\n");

    for (;;) {
        n = tk_rcv_mbf(mbf_vc_events, m, S5_VC_TICK_MS);
        while (n > 0) {                               /* drain everything queued, in order */
            if (n < 8) { m[1] = 0; }
            on_event(m);
            n = tk_rcv_mbf(mbf_vc_events, m, TMO_POL);
        }
        tick();
    }
}
