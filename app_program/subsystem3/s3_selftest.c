/*
 *	s3_selftest.c
 *	Self-checks of Buddy 3's pure logic. See s3_selftest.h.
 *	Compiled only for the test image (APP_TEST) or a PC build (S3_HOST_TEST).
 */
#if defined(S3_HOST_TEST) || (defined(APP_TEST) && APP_TEST)

#include "s3_logic.h"
#ifdef S3_HOST_TEST
#include <stdio.h>
#endif
#include "s3_selftest.h"

/* ---------------------------------------------------------------- helpers */
static const char *const PAT[5] = {      /* * A B C D, 1 = wide (independent of the decoder's own table) */
    "010010100", "100001001", "001001001", "101001000", "000011001"
};

/* every Code 39 character (standard table, typed in again here so the test does
   not trust the decoder's own copy): character, 9 elements, 1 = wide          */
static const struct { char ch; const char *p; } ALL39[] = {
    {'0',"000110100"},{'1',"100100001"},{'2',"001100001"},{'3',"101100000"},{'4',"000110001"},
    {'5',"100110000"},{'6',"001110000"},{'7',"000100101"},{'8',"100100100"},{'9',"001100100"},
    {'A',"100001001"},{'B',"001001001"},{'C',"101001000"},{'D',"000011001"},{'E',"100011000"},
    {'F',"001011000"},{'G',"000001101"},{'H',"100001100"},{'I',"001001100"},{'J',"000011100"},
    {'K',"100000011"},{'L',"001000011"},{'M',"101000010"},{'N',"000010011"},{'O',"100010010"},
    {'P',"001010010"},{'Q',"000000111"},{'R',"100000110"},{'S',"001000110"},{'T',"000010110"},
    {'U',"110000001"},{'V',"011000001"},{'W',"111000000"},{'X',"010010001"},{'Y',"110010000"},
    {'Z',"011010000"},{'-',"010000101"},{'.',"110000100"},{' ',"011000100"},{'$',"010101000"},
    {'/',"010100010"},{'+',"010001010"},{'%',"000101010"}
};
#define N_ALL39 ((int)(sizeof(ALL39) / sizeof(ALL39[0])))

static uint32_t rng_state = 12345u;
static int rnd(int lo, int hi)           /* small LCG, same on every machine */
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return lo + (int)((rng_state >> 16) % (uint32_t)(hi - lo + 1));
}

/* the 29 element widths of  * X *  with X's pattern 'mid' */
static void make_widths_p(const char *mid, uint32_t narrow, int wide_x10, int jitter_pct, uint32_t *w)
{
    int idx = 0;
    for (int c = 0; c < 3; c++) {
        const char *p = (c == 1) ? mid : PAT[0];
        for (int k = 0; k < 9; k++) {
            uint32_t base = (p[k] == '1') ? (narrow * (uint32_t)wide_x10 / 10u) : narrow;
            if ((idx % 2) == 1) { base = base * 9u / 10u; }                  /* spaces print a little thinner than bars */
            w[idx++] = base * (uint32_t)(100 + (jitter_pct ? rnd(-jitter_pct, jitter_pct) : 0)) / 100u;
        }
        if (c < 2) { w[idx++] = narrow * 9u / 10u; }                          /* narrow gap between characters */
    }
}

/* x = 1..4 means A..D */
static void make_widths(int x, uint32_t narrow, int wide_x10, int jitter_pct, uint32_t *w)
{
    make_widths_p(PAT[x], narrow, wide_x10, jitter_pct, w);
}

static void reverse29(const uint32_t *a, uint32_t *b)
{
    for (int i = 0; i < S3_BC_ELEMENTS; i++) { b[i] = a[S3_BC_ELEMENTS - 1 - i]; }
}

/* ---------------------------------------------------------------- decoder */
int s3_st_decode_fwd(void)
{
    uint32_t w[S3_BC_ELEMENTS];
    char ch; s3_cmd_t cmd;
    int ok = 1;

    for (int x = 1; x <= 4; x++) {
        for (int t = 0; t < 50; t++) {
            make_widths(x, 100, 30, 15, w);
            if (s3_decode(w, S3_BC_ELEMENTS, &ch, &cmd) != S3_DEC_OK) { ok = 0; }
            else if ((ch != 'A' + x - 1) || ((int)cmd != x - 1)) {      ok = 0; }
        }
    }
    for (int i = 0; i < N_ALL39; i++) {                  /* 2026-11-11: every character, A-Z and the rest */
        for (int t = 0; t < 10; t++) {
            make_widths_p(ALL39[i].p, 100, 30, 15, w);
            if ((s3_decode(w, S3_BC_ELEMENTS, &ch, &cmd) != S3_DEC_OK) || (ch != ALL39[i].ch)) { ok = 0; }
        }
    }
    return ok;
}

int s3_st_decode_rev(void)
{
    uint32_t w[S3_BC_ELEMENTS], r[S3_BC_ELEMENTS];
    char ch; s3_cmd_t cmd;
    int ok = 1;

    for (int x = 1; x <= 4; x++) {
        for (int t = 0; t < 50; t++) {
            make_widths(x, 100, 30, 15, w);
            reverse29(w, r);
            if (s3_decode(r, S3_BC_ELEMENTS, &ch, &cmd) != S3_DEC_OK) { ok = 0; }
            else if ((ch != 'A' + x - 1) || ((int)cmd != x - 1)) {      ok = 0; }
        }
    }
    for (int i = 0; i < N_ALL39; i++) {                  /* every character read backwards decodes the same */
        for (int t = 0; t < 10; t++) {
            make_widths_p(ALL39[i].p, 100, 30, 15, w);
            reverse29(w, r);
            if ((s3_decode(r, S3_BC_ELEMENTS, &ch, &cmd) != S3_DEC_OK) || (ch != ALL39[i].ch)) { ok = 0; }
        }
    }
    return ok;
}

int s3_st_decode_reject(void)
{
    uint32_t w[S3_BC_ELEMENTS];
    char ch; s3_cmd_t cmd;
    int ok = 1;

    make_widths(1, 100, 30, 0, w);
    if (s3_decode(w, S3_BC_ELEMENTS - 1, &ch, &cmd) != S3_DEC_ERR_COUNT) { ok = 0; }   /* 28 elements */

    for (int i = 0; i < S3_BC_ELEMENTS; i++) { w[i] = 100; }                            /* nothing is wider */
    if (s3_decode(w, S3_BC_ELEMENTS, &ch, &cmd) != S3_DEC_ERR_RATIO) { ok = 0; }

    make_widths(1, 100, 30, 0, w);                                                   /* damage a character */
    w[3] = 300; w[4] = 300;
    if (s3_decode(w, S3_BC_ELEMENTS, &ch, &cmd) == S3_DEC_OK) { ok = 0; }

    make_widths(1, 100, 30, 0, w);                                                   /* wrong gap: not narrow */
    w[9] = 300;
    if (s3_decode(w, S3_BC_ELEMENTS, &ch, &cmd) == S3_DEC_OK) { ok = 0; }
    return ok;
}

/* ---------------------------------------------------------------- line logic */
#define RAW_LO  300
#define RAW_HI  3500

/* raw reading of a sensor that is 'b' (0..1000) black, for the configured polarity */
static uint16_t raw_for(int b)
{
#if S3_BLACK_IS_HIGH
    return (uint16_t)(RAW_LO + (RAW_HI - RAW_LO) * b / 1000);
#else
    return (uint16_t)(RAW_HI - (RAW_HI - RAW_LO) * b / 1000);
#endif
}

static void set3(uint16_t r[3], int bl, int bc, int br) { r[0] = raw_for(bl); r[1] = raw_for(bc); r[2] = raw_for(br); }

static void calibrate_ok(s3_line_t *l)
{
    uint16_t r[3];
    s3_line_cal_begin(l);
    set3(r, 0, 0, 0);       s3_line_cal_feed(l, r);     /* white */
    set3(r, 1000, 1000, 1000); s3_line_cal_feed(l, r);  /* black */
    (void)s3_line_cal_end(l);
}

int s3_st_line_steer(void)
{
    static s3_line_t l;
    s3_line_out_t o;
    uint16_t r[3];
    int ok = 1;

    /* calibration refuses a sensor that never changed (unplugged / too far from the surface) */
    s3_line_cal_begin(&l);
    for (int i = 0; i < 20; i++) { r[0] = 200; r[1] = 3000; r[2] = 3000;
                                   s3_line_cal_feed(&l, r);
                                   r[0] = 230; s3_line_cal_feed(&l, r); r[0] = 200; r[1] = 300; r[2] = 300; s3_line_cal_feed(&l, r); }
    if (s3_line_cal_end(&l)) { ok = 0; }                    /* sensor 0 only moved 30 counts: must fail */

    calibrate_ok(&l);
    if (!l.calibrated) { return 0; }

    set3(r, 0, 1000, 0);   s3_line_step(&l, r, false, &o);          /* line centred */
    if (o.pos != 0 || o.steer != 0 || !o.centre_black || !o.any_black) { ok = 0; }

    set3(r, 0, 700, 500);  s3_line_step(&l, r, false, &o);          /* line towards the RIGHT sensor */
    if (!(o.pos > 30 && o.pos < 50)) { ok = 0; }
#if S3_STEER_KP_X10 > 0
    if (!(o.steer > 0)) { ok = 0; }                                      /* + = steer right (motion_types.h) */
#else
    if (!(o.steer < 0)) { ok = 0; }
#endif

#if S3_HOLD_ON_CROSS
    {   /* 2026-11-19: centre AND right black (a cross line) holds the previous steering */
        int8_t before;
        set3(r, 0, 1000, 0); s3_line_step(&l, r, false, &o); before = o.steer;
        set3(r, 0, 1000, 1000); s3_line_step(&l, r, false, &o);
        if (o.steer != before) { ok = 0; }
    }
#endif
#if S3_LEFT_IGNORE_ON_C
    set3(r, 500, 700, 0);  s3_line_step(&l, r, false, &o);          /* centre on the line, grey under the left */
    if (o.pos != 0) { ok = 0; }                                          /* (a barcode bar): does not steer */
#endif
    set3(r, 400, 500, 0);  s3_line_step(&l, r, false, &o);          /* towards the LEFT sensor (centre off) */
    if (!(o.pos < -30 && o.pos > -50)) { ok = 0; }
    if ((o.steer > 0) == (S3_STEER_KP_X10 > 0)) { ok = 0; }              /* opposite sign to the right case */

    set3(r, 0, 0, 1000);   s3_line_step(&l, r, false, &o);          /* only the right sensor: full scale */
    if (o.pos != 100) { ok = 0; }
    if (o.steer > 100 || o.steer < -100) { ok = 0; }                     /* limited */
    return ok;
}

int s3_st_line_events(void)
{
    static s3_line_t l;
    s3_line_out_t o;
    uint16_t r[3];
    int ok = 1, lost = 0, found = 0, junc = 0, first_lost_at = -1;
    int8_t steer_before_loss;

    calibrate_ok(&l);

    for (int i = 0; i < 10; i++) { set3(r, 0, 1000, 0); s3_line_step(&l, r, false, &o); if (o.events) { ok = 0; } }   /* on the line: no events */

    set3(r, 0, 700, 500); s3_line_step(&l, r, false, &o);          /* a steering value to be held */
    steer_before_loss = o.steer;

    for (int i = 1; i <= 30; i++) {                                  /* the line disappears */
        set3(r, 0, 0, 0); s3_line_step(&l, r, false, &o);
        if (o.events & S3_LINE_EVT_LOST) { lost++; if (first_lost_at < 0) { first_lost_at = i; } }
        if (i < S3_LINE_LOST_SAMPLES) {                              /* not lost yet: steering held */
            if (o.steer != steer_before_loss) { ok = 0; }
        } else {                                                     /* lost: full steer to the side last seen (right) */
            if (o.steer != ((S3_STEER_KP_X10 > 0) ? 100 : -100)) { ok = 0; }
        }
    }
    if (lost != 1) { ok = 0; }
    if (first_lost_at != S3_LINE_LOST_SAMPLES) { ok = 0; }               /* 8 samples x 5 ms = 40 ms < 50 ms (FR14) */
    if (S3_LINE_LOST_SAMPLES * S3_LINE_PERIOD_MS > 50) { ok = 0; }

    /* centre was the last to see it: lost -> steer to the wide-gap side */
    for (int i = 0; i < 5; i++) { set3(r, 0, 1000, 0); s3_line_step(&l, r, false, &o); }
    for (int i = 0; i < S3_LINE_LOST_SAMPLES; i++) { set3(r, 0, 0, 0); s3_line_step(&l, r, false, &o); }
    if (!o.lost) { ok = 0; }
    if ((o.steer > 0) != ((S3_WIDE_GAP_SIDE * S3_STEER_KP_X10) > 0) || (o.steer == 0)) { ok = 0; }

    /* noise on white floor (small readings) is NOT a line: no position, no "found" */
    for (int i = 0; i < 5; i++) {
        set3(r, 0, 80, 120); s3_line_step(&l, r, false, &o);
        if (o.events & S3_LINE_EVT_FOUND) { ok = 0; }
        if (!o.lost) { ok = 0; }
    }

    for (int i = 0; i < 5; i++) {                                    /* the line returns */
        set3(r, 0, 1000, 0); s3_line_step(&l, r, false, &o);
        if (o.events & S3_LINE_EVT_FOUND) { found++; }
    }
    if (found != 1) { ok = 0; }

    /* a bend: the line crosses all three sensors diagonally after strong steering = NOT a junction */
    for (int i = 0; i < 30; i++) { set3(r, 0, 300, 1000); s3_line_step(&l, r, false, &o); }    /* far right */
    for (int i = 0; i < 6; i++) { set3(r, 1000, 1000, 1000); s3_line_step(&l, r, false, &o); if (o.events & S3_LINE_EVT_JUNCTION) { ok = 0; } }

    /* junction: all three black after going straight. 2 samples = nothing, 3rd = ONE event, no repeat */
    for (int i = 0; i < S3_JUNC_STRAIGHT_SAMPLES + 2; i++) { set3(r, 0, 1000, 0); s3_line_step(&l, r, false, &o); }
    for (int i = 1; i <= 30; i++) {
        set3(r, 1000, 1000, 1000); s3_line_step(&l, r, false, &o);
        if (o.events & S3_LINE_EVT_JUNCTION) { junc++; if (i != S3_JUNCTION_SAMPLES) { ok = 0; } }
    }
    if (junc != 1) { ok = 0; }

    set3(r, 0, 1000, 0); s3_line_step(&l, r, false, &o);             /* leave and come back: a second junction */
    junc = 0;
    for (int i = 0; i < 10; i++) { set3(r, 1000, 1000, 1000); s3_line_step(&l, r, false, &o); if (o.events & S3_LINE_EVT_JUNCTION) { junc++; } }
    if (junc != 1) { ok = 0; }

    /* 2026-11-18: the barcode reader is busy (it starts on the cross line itself): the
       junction must STILL be seen, once (it used to be hidden -> no junction move) */
    set3(r, 0, 1000, 0); s3_line_step(&l, r, true, &o);
    junc = 0;
    for (int i = 0; i < 10; i++) { set3(r, 1000, 1000, 1000); s3_line_step(&l, r, true, &o); if (o.events & S3_LINE_EVT_JUNCTION) { junc++; } }
    if (junc != 1) { ok = 0; }
    /* ... but bars beside the line under the left sensor (right sensor white) are no junction,
       and while reading they do not pull the steering onto the bars */
    for (int i = 0; i < S3_JUNC_STRAIGHT_SAMPLES + 2; i++) { set3(r, 0, 1000, 0); s3_line_step(&l, r, true, &o); }
    junc = 0;
    for (int i = 0; i < 10; i++) {
        set3(r, 1000, 1000, 0); s3_line_step(&l, r, true, &o);
        if (o.events & S3_LINE_EVT_JUNCTION) { junc++; }
        if (o.pos != 0) { ok = 0; }
    }
    if (junc != 0) { ok = 0; }
    return ok;
}

/* ---------------------------------------------------------------- barcode state machine */
#define BLACK ((uint8_t)S3_BAR_LEVEL_BLACK)
#define WHITE ((uint8_t)(1 - S3_BAR_LEVEL_BLACK))
#define MAX_EDGES 80

typedef struct { uint32_t t; uint8_t lv; } st_edge_t;

/* the edges of 29 widths: the start of element i has level BLACK for bars (even i) and WHITE for spaces,
 * plus the trailing edge of the last bar. Returns the number of edges (30). */
static int edges_from_widths(const uint32_t *w, uint32_t t0, st_edge_t *e)
{
    uint32_t t = t0;
    int n = 0;
    for (int i = 0; i < S3_BC_ELEMENTS; i++) {
        e[n].t = t; e[n].lv = ((i % 2) == 0) ? BLACK : WHITE; n++;
        t += w[i];
    }
    e[n].t = t; e[n].lv = WHITE; n++;
    return n;
}

typedef struct { int cmds; int errors; int first_value; s3_bc_evtype_t first_type; uint32_t first_at_us; } st_result_t;

static void note(st_result_t *res, const s3_bc_ev_t *ev, uint32_t now)
{
    if (ev->type == S3_BC_EV_NONE) { return; }
    if (ev->type == S3_BC_EV_CMD) {   res->cmds++; }
    if (ev->type == S3_BC_EV_ERROR) { res->errors++; }
    if (res->first_type == S3_BC_EV_NONE) { res->first_type = ev->type; res->first_value = ev->value; res->first_at_us = now; }
}

/* run the edges through the state machine, polling every 1 ms in between and for 'tail_us' after the last edge */
static st_result_t run(s3_bc_t *b, const st_edge_t *e, int n, uint32_t tail_us)
{
    st_result_t res = { 0, 0, 0, S3_BC_EV_NONE, 0 };
    s3_bc_ev_t ev;
    uint32_t now = e[0].t - 2000u;

    for (int i = 0; i < n; i++) {
        while ((int32_t)(e[i].t - now) > 0) {
            now += 1000u; if ((int32_t)(now - e[i].t) > 0) { now = e[i].t; }
            s3_bc_poll(b, now, &ev); note(&res, &ev, now);
        }
        s3_bc_edge(b, e[i].t, 0, e[i].lv, &ev); note(&res, &ev, e[i].t);
    }
    {
        uint32_t end = e[n - 1].t + tail_us;
        while ((int32_t)(end - now) > 0) { now += 1000u; s3_bc_poll(b, now, &ev); note(&res, &ev, now); }
    }
    return res;
}

static s3_bc_t bc;
static st_edge_t edges[MAX_EDGES];
static uint32_t widths[S3_BC_ELEMENTS], rev[S3_BC_ELEMENTS];

int s3_st_bc_speeds(void)
{
    static const uint32_t narrow[3] = { 3000u, 25000u, 100000u };   /* fast, robot speed, slow hand sweep (us) */
    static const uint32_t starts[2] = { 1000000u, 0xFFFF0000u };    /* normal, and the 32-bit us timer wraps mid-code */
    int ok = 1;

    for (int x = 1; x <= 4; x++) {
        for (int s = 0; s < 3; s++) {
            for (int dir = 0; dir < 2; dir++) {
                for (int st = 0; st < 2; st++) {
                    make_widths(x, narrow[s], 25 + 5 * (x % 2), 12, widths);      /* wide = 2.5x or 3.0x, 12 % noise */
                    if (dir) { reverse29(widths, rev); edges_from_widths(rev, starts[st], edges); }
                    else { edges_from_widths(widths, starts[st], edges); }
                    s3_bc_init(&bc);
                    st_result_t r = run(&bc, edges, 30, 4000000u);
                    if (r.cmds != 1 || r.errors != 0 || r.first_type != S3_BC_EV_CMD || r.first_value != 'A' + x - 1) { ok = 0; }
#if S3_BC_DECODE_ON_29
                    /* FR15: the command is out within 100 ms of the stop bar (glitch window + poll = a few ms) */
                    if (r.first_at_us - edges[29].t > 100000u) { ok = 0; }
                    if ((int32_t)(r.first_at_us - edges[29].t) > 5000) { ok = 0; }
#endif
                }
            }
        }
    }
    return ok;
}

int s3_st_bc_glitch(void)
{
    int ok = 1;

    for (int x = 1; x <= 4; x++) {
        static st_edge_t g[MAX_EDGES];   /* static: 1 KB initial-task stack in the TEST build */
        int n = 0;

        make_widths(x, 25000u, 30, 8, widths);
        edges_from_widths(widths, 1000000u, edges);
        /* after every 3rd edge insert a 200 us spike: two edges that cancel each other */
        for (int i = 0; i < 30; i++) {
            g[n++] = edges[i];
            if (i % 3 == 1 && i < 29) {
                g[n].t = edges[i].t + 8000u; g[n].lv = (uint8_t)(1 - edges[i].lv); n++;
                g[n].t = edges[i].t + 8200u; g[n].lv = edges[i].lv; n++;
            }
        }
        s3_bc_init(&bc);
        st_result_t r = run(&bc, g, n, 3000000u);
        if (r.cmds != 1 || r.errors != 0 || r.first_value != 'A' + x - 1) { ok = 0; }
    }
    return ok;
}

int s3_st_bc_errors(void)
{
    int ok = 1;
    st_result_t r;

    /* (a) the read stops after 15 elements (start '*' + part of the letter):
       must end in ONE error, never a command */
    make_widths(2, 25000u, 30, 0, widths);
    edges_from_widths(widths, 1000000u, edges);
    s3_bc_init(&bc);
    r = run(&bc, edges, 16, 3000000u);
    if (r.cmds != 0 || r.errors != 1 || r.first_value != S3_BC_ERR_TIMEOUT) { ok = 0; }

    /* (a2) 2026-11-18: the last bar never ends (28 edges). The start '*' + letter are whole,
       so the letter is still read (partial read), with no error */
    s3_bc_init(&bc);
    r = run(&bc, edges, 29, 3000000u);
#if S3_BC_PARTIAL
    if (r.cmds != 1 || r.errors != 0 || !bc.last_partial) { ok = 0; }
#else
    if (r.cmds != 0 || r.errors != 1 || r.first_value != S3_BC_ERR_TIMEOUT) { ok = 0; }
#endif

    /* (b) a damaged LETTER (two narrow elements printed wide: 5 wide of 9): error, never a
       command. (2026-11-18: damage in the start '*' alone is now read through by the best-fit
       decode, because the letter itself is still whole.) */
    make_widths(2, 25000u, 30, 0, widths);
    widths[11] = widths[13] = 75000u;
    edges_from_widths(widths, 1000000u, edges);
    s3_bc_init(&bc);
    r = run(&bc, edges, 30, 3000000u);
    if (r.cmds != 0 || r.errors != 1) { ok = 0; }

    /* (c) one lost edge (the pin level repeats): error 'missed edge' */
    make_widths(2, 25000u, 30, 0, widths);
    edges_from_widths(widths, 1000000u, edges);
    for (int i = 10; i < 29; i++) { edges[i] = edges[i + 1]; }           /* delete edge 10 */
    s3_bc_init(&bc);
    r = run(&bc, edges, 29, 3000000u);
    if (r.cmds != 0 || r.errors < 1) { ok = 0; }

    /* (d) a lone black mark (a junction line, a stain): silently ignored, no event at all */
    edges[0].t = 1000000u; edges[0].lv = BLACK;
    edges[1].t = 1060000u; edges[1].lv = WHITE;
    s3_bc_init(&bc);
    r = run(&bc, edges, 2, 3000000u);
    if (r.cmds != 0 || r.errors != 0) { ok = 0; }
    if (s3_bc_busy(&bc)) { ok = 0; }                                      /* back to waiting */

    /* (e) a first edge that is WHITE does not start a read */
    edges[0].t = 1000000u; edges[0].lv = WHITE;
    s3_bc_init(&bc);
    r = run(&bc, edges, 1, 500000u);
    if (r.cmds != 0 || r.errors != 0 || s3_bc_busy(&bc)) { ok = 0; }
    return ok;
}

int s3_st_bc_cooldown(void)
{
    static const uint32_t starts[2] = { 1000000u, 0xFFFD0000u };    /* normal, and the 32-bit us timer wraps inside the cooldown */
    int ok = 1;
    static st_edge_t two[2 * MAX_EDGES];
    st_result_t r;

    for (int st = 0; st < 2; st++) {
        /* the same barcode twice, 150 ms apart (inside the 300 ms cooldown): only the first is read */
        make_widths(3, 8000u, 30, 0, widths);
        edges_from_widths(widths, starts[st], edges);
        for (int i = 0; i < 30; i++) { two[i] = edges[i]; }
        edges_from_widths(widths, edges[29].t + 150000u, edges);
        for (int i = 0; i < 30; i++) { two[30 + i] = edges[i]; }
        s3_bc_init(&bc);
        r = run(&bc, two, 60, 2000000u);
        if (r.cmds != 1) { ok = 0; }

        /* 600 ms apart (cooldown over): both are read */
        edges_from_widths(widths, starts[st], edges);
        for (int i = 0; i < 30; i++) { two[i] = edges[i]; }
        edges_from_widths(widths, edges[29].t + 600000u, edges);
        for (int i = 0; i < 30; i++) { two[30 + i] = edges[i]; }
        s3_bc_init(&bc);
        r = run(&bc, two, 60, 2000000u);
        if (r.cmds != 2) { ok = 0; }
    }

    /* the 32-bit us timer wraps INSIDE the cooldown: the first code ends 100 ms before the wrap, the
       cooldown ends 200 ms after it, and a second code (60 ms later, all of it inside the cooldown) must be ignored */
    make_widths(3, 3000u, 30, 0, widths);
    edges_from_widths(widths, 0u, edges);
    {
        uint32_t span = edges[29].t;
        edges_from_widths(widths, 0xFFFE795Fu - span, edges);
    }
    for (int i = 0; i < 30; i++) { two[i] = edges[i]; }
    edges_from_widths(widths, edges[29].t + 60000u, edges);
    for (int i = 0; i < 30; i++) { two[30 + i] = edges[i]; }
    s3_bc_init(&bc);
    r = run(&bc, two, 60, 2000000u);
    if (r.cmds != 1) { ok = 0; }
    return ok;
}


/* ---------------------------------------------------------------------------------
 * S3-U13 (2026-11-18): a BLURRED analog barcode signal, like our tilted sensor gives.
 * Narrow 6 mm, wide 15 mm, sensor spot 9 mm wide (Gaussian, at half height), 50 % contrast,
 * +-8 noise, a sample every 0.4 mm (80 mm/s, 5 ms). s3_bcadc_step turns it into edges,
 * the barcode state machine decodes. All 26 letters, both directions: at least 50 of 52
 * right and NO wrong letter. (The old fixed-swing follower read none of these.)
 * --------------------------------------------------------------------------------- */
#define AN_RES      2                       /* model resolution: 2 per mm */
#define AN_LEN      (520 * AN_RES)
#define AN_HALF     23                      /* Gaussian spot, 9 mm wide at half height (taps every 0.5 mm) */
static const uint16_t an_kern[AN_HALF + 1] = { 1000, 991, 966, 926, 872, 807, 735, 657, 578, 500, 425, 355,
                                               292, 235, 187, 146, 112, 84, 62, 46, 33, 23, 16, 11 };
static uint8_t       an_refl[AN_LEN];
static s3_bcadc_t    an_adc;
static const s3_bcadc_cfg_t an_cfg = { S3_BC_ADC_SWING, S3_BC_ADC_SWING_MIN, S3_BC_ADC_SWING_PCT,
                                       S3_BC_ADC_MIN_BLACK, S3_BC_ADC_ACTIVE, S3_BC_ADC_SETTLE, S3_BC_ADC_NOISE_K, 0 };

static int an_read(const char *mid, int backwards)
{
    int el[S3_BC_ELEMENTS], k = 0, got = 0;
    const char *p3[3] = { PAT[0], mid, PAT[0] };
    for (int c = 0; c < 3; c++) {
        for (int j = 0; j < 9; j++) { el[k++] = (p3[c][j] == '1') ? 15 * AN_RES : 6 * AN_RES; }
        if (c < 2) { el[k++] = 6 * AN_RES; }
    }
    if (backwards) { for (int i = 0; i < 14; i++) { int t = el[i]; el[i] = el[28 - i]; el[28 - i] = t; }
    }
    for (int i = 0; i < AN_LEN; i++) { an_refl[i] = 0; }
    { int x = 60 * AN_RES; for (int i = 0; i < S3_BC_ELEMENTS; i++) { if ((i % 2) == 0) { for (int j = x; j < x + el[i]; j++) { an_refl[j] = 1; } 
}x += el[i]; } }

    s3_bcadc_init(&an_adc);
    s3_bc_init(&bc);
    bc.use_enc = true;
    s3_bc_ev_t ev;
    uint32_t t = 1000;
    for (int x4 = 0; x4 < (AN_LEN / AN_RES - 20) * 10; x4 += 4) {       /* x4 = position in 0.1 mm */
        int c = (x4 * AN_RES) / 10, acc = 0, ws = 0;
        for (int j = -AN_HALF; j <= AN_HALF; j++) {
            int w = an_kern[(j < 0) ? -j : j];
            int q = c + j;
            if ((q >= 0) && (q < AN_LEN)) { acc += w * an_refl[q]; }   /* max 47 x 1000: fits int */
            ws += w;
        }
        int v = 20 + (500 * acc) / ws + rnd(-8, 8);
        int32_t enc = (int32_t)((x4 * 12077) / 10000);                 /* 12.08 counts/mm */
        s3_edge_t e;
        if (s3_bcadc_step(&an_adc, &an_cfg, (int16_t)v, t, enc, &e)) {
            s3_bc_edge(&bc, e.t_us, e.enc, e.level, &ev);
            if (ev.type == S3_BC_EV_CMD) { got = ev.value; } else if ((ev.type == S3_BC_EV_ERROR) && !got) { got = -1; }
        }
        t += 5000;
        bc.now_enc = enc; bc.have_now_enc = true;
        s3_bc_poll(&bc, t, &ev);
        if (ev.type == S3_BC_EV_CMD) { got = ev.value; } else if ((ev.type == S3_BC_EV_ERROR) && !got) { got = -1; }
    }
    return got;
}

int s3_st_bc_analog(void)
{
    int right = 0, wrong = 0;
    for (int i = 0; i < N_ALL39; i++) {
        char ch = ALL39[i].ch;
        if ((ch < 'A') || (ch > 'Z')) { continue; }
        for (int b = 0; b < 2; b++) {
            int r = an_read(ALL39[i].p, b);
            if (r == ch) { right++; } else if (r > 0) { wrong++; }

        }
    }
#ifdef S3_HOST_TEST
    printf("         analog blurred barcode: %d/52 right, %d wrong\n", right, wrong);
#endif
    return (right >= 50) && (wrong == 0);
}

/* ---------------------------------------------------------------------------------
 * S3-U14 (2026-11-18): junction from the LEFT sensor (it is ~3 cm behind the pair, so
 * "all 3 black at once" never happens). A 20 mm cross line -> ONE junction, reported
 * ~45 mm past its middle; a barcode, the track line (60 mm black), a mark while the pair
 * is off the line, or while not going straight -> no junction.
 * --------------------------------------------------------------------------------- */
static int jx_run(const int *mm, int n, bool pair, bool straight, int16_t *past_out)
{
    /* mm[] = lengths of alternating white / black stretches under the left sensor, starting white */
    s3_jx_t j; s3_jx_init(&j);
    int hits = 0, pos01 = 0;                    /* position in 0.1 mm, 4 mm per sample (80 mm/s) */
    for (int k = 0; k < n; k++) {
        int end = pos01 + mm[k] * 10;
        for (; pos01 < end; pos01 += 4) {
            int16_t v = (k % 2) ? 1000 : 0;
            int16_t past = 0;
            int32_t enc = (int32_t)((pos01 * 12077) / 10000);
            if (s3_jx_step(&j, v, pair, straight, enc, &past)) { hits++; *past_out = past; }
        }
    }
    return hits;
}

int s3_st_junction_left(void)
{
    int ok = 1; int16_t past = -1;
    static const int cross[]   = { 100, 20, 150 };
    static const int barcode[] = { 100, 6, 15, 6, 6, 15, 6, 15, 6, 6, 6, 6, 6, 15, 6, 15, 15, 6, 6, 6, 6, 6, 15, 6, 6, 15, 6, 15, 6, 6, 150 };
    static const int line[]    = { 100, 60, 150 };
    static const int two[]     = { 100, 20, 20, 20, 150 };          /* two marks 20 mm apart: not lone */
    if (jx_run(cross, 3, true, true, &past) != 1) { ok = 0; }
    if ((past < S3_JX_QUIET_AFTER_MM) || (past > S3_JX_QUIET_AFTER_MM + 20)) { ok = 0; }
    if (jx_run(barcode, 31, true, true, &past) != 0) { ok = 0; }
    if (jx_run(line, 3, true, true, &past) != 0) { ok = 0; }
    if (jx_run(two, 5, true, true, &past) != 0) { ok = 0; }
    if (jx_run(cross, 3, false, true, &past) != 0) { ok = 0; }          /* pair not on the line */
    if (jx_run(cross, 3, true, false, &past) != 0) { ok = 0; }          /* on a bend */
    return ok;
}

/* ---------------------------------------------------------------------------------
 * S3-U15 (2026-11-19, 2nd recorded run): junction from "pair bar, then left sensor".
 * The pair crosses a bar (centre + right black), loses the line, the left sensor meets
 * the bar ~30 mm later and stays on it (robot searching) -> ONE junction. No left black
 * after the bar, left black too late (> window), not straight, or barcode busy -> none.
 * --------------------------------------------------------------------------------- */
static int jp_run(int left_at_mm, int left_len_mm, bool straight, bool busy)
{
    s3_jp_t p; s3_jp_init(&p);
    int hits = 0;
    for (int pos01 = 0; pos01 < 2500; pos01 += 4) {          /* 0.1 mm, 250 mm */
        int mm = pos01 / 10;
        int16_t c = (mm < 100 || (mm >= 100 && mm < 118)) ? 1000 : 0;   /* line, then the bar, then nothing */
        int16_t r = (mm >= 100 && mm < 118) ? 1000 : 0;
        int16_t l = (left_at_mm >= 0 && mm >= left_at_mm && mm < left_at_mm + left_len_mm) ? 1000 : 0;
        if (mm >= 118) { c = 0; }
        int32_t enc = (int32_t)((pos01 * 12077) / 10000);
        if (s3_jp_step(&p, l, c, r, straight, busy, enc)) { hits++; }
    }
    return hits;
}

int s3_st_junction_pair(void)
{
    int ok = 1;
    if (jp_run(130, 80, true, false) != 1) { ok = 0; }            /* the recorded case: long left mark  */
    if (jp_run(130, 18, true, false) != 1) { ok = 0; }            /* normal crossing                    */
    if (jp_run(-1, 0, true, false) != 0) { ok = 0; }              /* right-hand corner: left never black */
    if (jp_run(118 + S3_JP_WINDOW_MM + 15, 18, true, false) != 0) { ok = 0; }   /* too far after the bar */
    if (jp_run(130, 18, false, false) != 0) { ok = 0; }           /* on a bend                          */
    if (jp_run(130, 18, true, true) != 0) { ok = 0; }             /* barcode being read                 */
    {   /* robot lifted / standing on black: all three black, encoder still -> no junction, ever */
        s3_jp_t p; s3_jp_init(&p); int hits = 0;
        for (int k = 0; k < 2000; k++) { if (s3_jp_step(&p, 1000, 1000, 1000, true, false, 5000)) { hits++; }
        }
        /* pair black first, left black 2 samples later, still not moving */
        for (int k = 0; k < 200; k++) { if (s3_jp_step(&p, (k % 50) > 2 ? 1000 : 0, (k % 50) ? 1000 : 0, (k % 50) ? 1000 : 0, true, false, 5000)) { hits++; }
        }
        if (hits != 0) { ok = 0; }
    }
    return ok;
}

#endif /* S3_HOST_TEST || APP_TEST */
