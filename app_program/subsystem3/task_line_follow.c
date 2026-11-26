/*
 *	task_line_follow.c
 *	Subsystem 3 -- the Line Follow task (priority S3_PRI_LINE, every 5 ms).
 *
 *	1. Calibrate: sweep the 3 IR sensors over black AND white (S3_CAL_MS).
 *	2. Every 5 ms: read the ADC, find the line (s3_line.c), publish the steering
 *	   to Motion Control (steer_publish, IF-09) and post junction / line-lost /
 *	   line-found events to the Vehicle Controller (vc_post).
 *	It is the ONLY task that touches the ADC (TEAM.md section 3).
 *
 *	APIs used: tk_dly_tsk, tk_get_tim, tm_printf, steer_publish (S2), vc_post (S5)
 */

#include "subsystem3.h"
#include "drv_ir.h"
#include "../subsystem2/motion_types.h"		/* steer_publish() */
#include "../subsystem5/vc_events.h"		/* vc_post(), VC_EV_* */
#include "../subsystem2/drv_encoder.h"		/* encoder_read(): barcode widths by distance */

LOCAL s3_line_t		line;
LOCAL volatile UH	raw_now[3];
LOCAL volatile H	pos_now;
LOCAL volatile UB	ready_flag, any_black_flag, lost_flag;
LOCAL volatile UW	junc_count;
UW   s3_junction_count(void) { return junc_count; }
/* ---- barcode from the ANALOG value (S3_BC_FROM_ADC): this task (5 ms; really ~20 ms, see drv_ir.c) turns the barcode
   sensor's reading into clean edges with hysteresis and hands them to the Barcode task.
   One producer (this task), one consumer (Barcode task): a small ring, head moved last. */
#define BC_RING 64u
LOCAL s3_edge_t		bc_ring[BC_RING];
LOCAL volatile UW	bc_head, bc_tail, bc_edges;
LOCAL UB		bc_lvl;				/* 1 = over a bar now */
#define S3_MB()		__asm volatile("dmb" ::: "memory")
BOOL s3_adc_edge_pop(s3_edge_t *e)
{
	UW t = bc_tail;
	if (t == bc_head) { return FALSE; }
	S3_MB();
	*e = bc_ring[t & (BC_RING - 1u)];
	S3_MB();
	bc_tail = t + 1u;
	return TRUE;
}
/* raw barcode-sensor samples for the dashboard's barcode test page: one byte per 5 ms,
   0..100 = darkness %, +128 = the reader counts it as a BAR. Written only here. */
#define RAW_RING 2048u	/* 10 s of 5 ms samples (2026-11-20: scan capture of slow / big barcodes) */
LOCAL UB		raw_ring[RAW_RING];
LOCAL UB		raw_c[RAW_RING], raw_r[RAW_RING];	/* 2026-11-18: centre / right too, for a recorded run */
LOCAL volatile UW	raw_total;
/* all three sensors: l = as above; c = centre 0..100, +128 = junction reported this sample;
   r = right 0..100, +128 = the old "all 3 black" rule would have fired */
INT s3_bcraw_get3(UW *from, UB *l, UB *c, UB *r, INT max)
{
	UW tot = raw_total, f = *from;
	INT n = 0;
	if ((tot - f) > RAW_RING) { f = tot - RAW_RING; }
	while ((f != tot) && (n < max)) {
		UW k = f & (RAW_RING - 1u);
		l[n] = raw_ring[k]; c[n] = raw_c[k]; r[n] = raw_r[k]; n++; f++;
	}
	*from = f;
	return n;
}
UW  s3_raw_total(void) { return raw_total; }
INT s3_bcraw_get(UW *from, UB *out, INT max)
{
	UW tot = raw_total, f = *from;
	INT n = 0;
	if ((tot - f) > RAW_RING) { f = tot - RAW_RING; }		/* reader fell behind: skip ahead */
	while ((f != tot) && (n < max)) { out[n++] = raw_ring[f & (RAW_RING - 1u)]; f++; }
	*from = f;
	return n;
}
LOCAL UW		jx_tick;		/* line samples (5 ms) since start */
LOCAL volatile UW	bc_edge_tick = 0x80000000u;	/* jx_tick of the last barcode edge */
LOCAL s3_bcadc_t		bc_adc;			/* analog -> edges (s3_barcode.c), 2026-11-18 */
LOCAL const s3_bcadc_cfg_t	bc_adc_cfg = { S3_BC_ADC_SWING, S3_BC_ADC_SWING_MIN, S3_BC_ADC_SWING_PCT,
					       S3_BC_ADC_MIN_BLACK, S3_BC_ADC_ACTIVE, S3_BC_ADC_SETTLE, S3_BC_ADC_NOISE_K };
/* 2026-11-25: same detector, 1 ms samples from the timer interrupt (drv_ir.c, S3_BC_FAST_US) */
LOCAL const s3_bcadc_cfg_t	bc_fast_cfg = { S3_BC_ADC_SWING, S3_BC_ADC_SWING_MIN, S3_BC_ADC_SWING_PCT,
					       S3_BC_ADC_MIN_BLACK, S3_BC_FAST_ACTIVE, S3_BC_FAST_SETTLE, S3_BC_ADC_NOISE_K,
					       S3_BC_FAST_FALL_PCT };
LOCAL UB		bc_fast;		/* 1 = fast sampling is running */
/* 1 ms sample filter: median of 5 (spikes), then mean of S3_BC_FAST_MEAN (noise). The output is
   paired with the time / encoder count of a sample from FILT_DELAY ms ago (the filter's own delay),
   so every edge is shifted the same way and the bar widths are unchanged. */
#define FILT_HIST	16u				/* power of 2, > FILT_DELAY */
#define FILT_DELAY	(2 + (S3_BC_FAST_MEAN / 2))
LOCAL struct {
	int16_t		med[5];
	int16_t		avg[16];
	int32_t		sum;
	uint32_t	t[FILT_HIST];
	int32_t		enc[FILT_HIST];
	UW		n;
} bf;
LOCAL void bf_reset(void) { bf.n = 0; bf.sum = 0; }
/* returns FALSE while the filter is still filling up */
LOCAL BOOL bf_step(int16_t v, uint32_t t, int32_t enc, int16_t *out, uint32_t *ot, int32_t *oenc)
{
	int16_t a[5], x;
	INT i, j;
	UW k = bf.n;
	for (i = 0; i < 4; i++) { bf.med[i] = bf.med[i + 1]; }
	bf.med[4] = v;
	bf.t[k & (FILT_HIST - 1u)] = t; bf.enc[k & (FILT_HIST - 1u)] = enc;
	bf.n = k + 1u;
	if (k < 4u) { return FALSE; }
	for (i = 0; i < 5; i++) { a[i] = bf.med[i]; }
	for (i = 1; i < 5; i++) { x = a[i]; for (j = i - 1; (j >= 0) && (a[j] > x); j--) { a[j + 1] = a[j]; } a[j + 1] = x; }
	x = a[2];					/* median of the last 5 */
	{
		UW m = k - 4u;				/* medians produced so far, this one included: m + 1 */
		bf.sum += x;
		if (m >= (UW)S3_BC_FAST_MEAN) { bf.sum -= bf.avg[m & ((UW)S3_BC_FAST_MEAN - 1u)]; }
		bf.avg[m & ((UW)S3_BC_FAST_MEAN - 1u)] = x;
		if (m + 1u < (UW)S3_BC_FAST_MEAN) { return FALSE; }
	}
	*out  = (int16_t)(bf.sum / S3_BC_FAST_MEAN);
	*ot   = bf.t[(k - FILT_DELAY) & (FILT_HIST - 1u)];
	*oenc = bf.enc[(k - FILT_DELAY) & (FILT_HIST - 1u)];
	return TRUE;
}
/* push one item to the Barcode task (an edge, or S3_BC_LEVEL_ABORT) */
LOCAL void bc_push(const s3_edge_t *e)
{
	UW h = bc_head;
	if ((UW)(h - bc_tail) < BC_RING) {
		bc_ring[h & (BC_RING - 1u)] = *e;
		S3_MB();
		bc_head = h + 1u;
		(void)tk_set_flg(flg_bar_edge, FLG_S3_EDGE);
	}
}
/* 2026-11-18: the TRACK line is under the barcode sensor (left black, centre white: the robot
   has drifted). That is not a barcode: drop any read in progress quietly and start fresh,
   so line brushes on bends do not pile up into fake "barcodes" that keep the reader busy. */
LOCAL UB bc_on_line;
LOCAL BOOL lb_on;			/* left black + centre white right now */
LOCAL int32_t lb_start;			/* ... since this encoder count */
LOCAL void bc_line_check(int16_t left, int16_t centre, int32_t enc)
{
	/* 2026-11-20 (scan log, A4 barcode 'F'): the WIDE bars reach ~60 % under the left sensor,
	   which is above S3_BLACK_THRESHOLD, and in the scan test the centre is on white. Every wide
	   bar counted as "track line", the read was thrown away and restarted mid-barcode (9 of 12
	   passes failed with "started but never finished"). The track line stays black for far
	   longer than any bar: only call it the line after S3_BC_LINE_MM of black. */
	int32_t d;
	UB on = 0u;
	if ((left > S3_BLACK_THRESHOLD) && (centre < S3_SIDE_SEEN)) {
		if (!lb_on) { lb_on = TRUE; lb_start = enc; }
		d = enc - lb_start; if (d < 0) { d = -d; }
		on = ((d * 10) >= ((int32_t)S3_BC_LINE_MM * S3_JX_COUNTS_PER_10MM)) ? 1u : 0u;
	} else {
		lb_on = FALSE;
	}
	if (on && !bc_on_line) {
		s3_edge_t e;
		e.t_us = ir_time_us(); e.enc = 0; e.level = S3_BC_LEVEL_ABORT;
		s3_bcadc_init(&bc_adc);
		bc_lvl = 0;
		bc_push(&e);
	}
	bc_on_line = on;
}
LOCAL s3_jx_t		jx;			/* junction from the left sensor (S3_JUNC_FROM_LEFT) */
LOCAL s3_jp_t		jp;			/* junction: pair bar, then the left sensor (S3_JP_ENABLE) */
LOCAL INT		junc_past;		/* mm the left sensor was past the cross line (0 = old rule) */
LOCAL UW		jx_straight_at = 0x80000000u;
LOCAL UB		old3;
LOCAL UW		junc_at = 0x80000000u;	/* jx_tick of the last junction report (one report per crossing) */
LOCAL UW		pair_seen_at = 0x80000000u;	/* jx_tick when the centre/right pair last saw the line */			/* the old "all 3 black" rule fired (recorded run only) */
/* 2026-11-26: positions of the last barcode-reader edges. A real cross line gives the reader 2 edges;
   a barcode gives up to 30. A lone-mark junction is rejected if the reader saw more than
   S3_JX_BC_EDGES_MAX edges around it (after a re-calibration on the darker barcode, only one wide
   bar crossed the junction rule's 65 % threshold, so a barcode looked like a lone cross line). */
#define BC_EDGE_HIST	16u				/* power of 2 */
LOCAL int32_t		bc_edge_enc[BC_EDGE_HIST];
LOCAL INT bc_edges_near(int32_t enc_now, int32_t window)
{
	INT n = 0;
	UW k, total = bc_edges;
	UW m = (total < BC_EDGE_HIST) ? total : BC_EDGE_HIST;
	for (k = 1u; k <= m; k++) {
		int32_t d = enc_now - bc_edge_enc[(total - k) & (BC_EDGE_HIST - 1u)];
		if (d < 0) { d = -d; }
		if (d <= window) { n++; }
	}
	return n;
}
LOCAL void bc_adc_step(const s3_bcadc_cfg_t *cfg, int16_t v, uint32_t t_us, int32_t enc)
{
	/* adaptive peak/valley follower; each edge is placed halfway between its peak and low,
	   with the time and encoder count of that spot (see s3_logic.h) */
	s3_edge_t e;
	if (bc_on_line) { bc_lvl = 0; return; }		/* the track line, not a barcode */
	if (s3_bcadc_step(&bc_adc, cfg, v, t_us, enc, &e)) {
		bc_edge_enc[bc_edges & (BC_EDGE_HIST - 1u)] = e.enc;	/* where it was (junction check) */
		bc_edges++;
		bc_edge_tick = jx_tick;
		bc_push(&e);
	}
	bc_lvl = bc_adc.lvl;
}
/* Buddy 5's Vehicle Controller slows down while this is 1 (strong definition, weak default 0 in
   subsystem5/s5_port.c): over a bar now, the reader busy, or a bar/gap edge in the last 0.8 s.
   Bar widths come from the wheel encoders, so the speed change does not distort them. */
int s5_hook_barcode_active(void)
{
	return (bc_lvl || s3_barcode_busy() || ((UW)(jx_tick - bc_edge_tick) < (UW)S3_BC_SLOW_HOLD)) ? 1 : 0;
}
UW   s3_bar_edges(void)      { return S3_BC_FROM_ADC ? bc_edges : ir_edge_count(); }

UH   s3_ir_raw(INT s)      { return raw_now[(s < 0 || s > 2) ? 0 : s]; }
INT  s3_line_position(void) { return pos_now; }
BOOL s3_line_ready(void)    { return ready_flag != 0; }
BOOL s3_line_lost(void)     { return lost_flag != 0; }

/* Buddy 5's Vehicle Controller asks this while it searches for the original line after a bypass.
   Strong definition: overrides the weak default (returns 0) in subsystem5/s5_port.c. */
int s5_hook_line_detected(void)
{
	return (ready_flag != 0) && (any_black_flag != 0);
}

/* VC: is the line lost right now? Polled every VC tick for the 3 s line-lost
   timeout (2026-11-10: the one-off LINE_LOST event plus a cancel on any dark
   blip let the timeout switch itself off for good on a floor with joints). */
int s5_hook_line_lost(void)
{
	H p = pos_now;
	if (ready_flag == 0) { return -1; }
	if (lost_flag != 0) { return 1; }
	/* 2026-11-10: off the end of the line the robot circled for ever. Only the
	   weak far-left sensor half-saw the floor (position pinned at -100), which
	   counted as "found" and kept cancelling the 3 s timer. A line seen ONLY at
	   the very edge is not a line we are following: count it as lost too.
	   (A real sharp corner sits at the edge for well under 3 s.) */
	if (p <= -S3_EDGE_POS || p >= S3_EDGE_POS) { return 1; }
	return 0;
}

/* The VC waits for this before READY (no steering until the IR sensors are calibrated). */
int s5_hook_line_ready(void)
{
	return ready_flag != 0;
}

LOCAL uint32_t now_ms(void) { SYSTIM t; (void)tk_get_tim(&t); return (uint32_t)t.lo; }

/* Calibration: min and max of every sensor while the robot is moved over black and white (A5) */
/* 2026-11-22: a SAVED calibration (dashboard) can be applied instead of the start-up sweep, and
   a new sweep can be asked for. raw_min/raw_max per sensor, L C R (after S3_SWAP_LR). */
LOCAL volatile UB	cal_ext, cal_redo;
LOCAL uint16_t		cal_ext_v[6];
LOCAL BOOL cal_apply_ext(void)
{
	INT i;
	if (!cal_ext) { return FALSE; }
	S3_MB();
	for (i = 0; i < 3; i++) { line.raw_min[i] = cal_ext_v[2 * i]; line.raw_max[i] = cal_ext_v[2 * i + 1]; }
	line.calibrated = true;
	cal_ext = 0;
	S3_PRINT("[S3] calibration from the dashboard  L %u..%u  C %u..%u  R %u..%u\n",
		 (UW)line.raw_min[0], (UW)line.raw_max[0], (UW)line.raw_min[1],
		 (UW)line.raw_max[1], (UW)line.raw_min[2], (UW)line.raw_max[2]);
	return TRUE;
}
INT s3_cal_get(uint16_t v[6])
{
	INT i;
	if (!ready_flag) { return 0; }
	for (i = 0; i < 3; i++) { v[2 * i] = line.raw_min[i]; v[2 * i + 1] = line.raw_max[i]; }
	return 1;
}
INT s3_cal_set(const uint16_t v[6])
{
	INT i;
	for (i = 0; i < 3; i++) {
		if ((v[2 * i + 1] > 4095u) || ((INT)v[2 * i + 1] - (INT)v[2 * i] < S3_MIN_CAL_RANGE)) { return -1; }
	}
	for (i = 0; i < 6; i++) { cal_ext_v[i] = v[i]; }
	S3_MB();
	cal_ext = 1;
	return 0;
}
void s3_cal_redo(void) { cal_redo = 1; }

/* drop the 1 ms samples taken during calibration (old, and scaled with the old calibration) */
LOCAL void bf_reset(void);
LOCAL void fast_flush(void) { s3_fast_smp_t fs; while (ir_fast_pop(&fs)) { } bf_reset(); }

LOCAL void calibrate(void)
{
	uint16_t	raw[3];
	UW		n, loops = S3_CAL_MS / S3_LINE_PERIOD_MS;
	INT		i;

	while (1) {
		S3_PRINT("[S3] calibrating %d s: sweep ALL THREE IR sensors over BLACK and WHITE now\n",
			 (INT)(S3_CAL_MS / 1000));
		s3_line_cal_begin(&line);
		for (n = 0; n < loops; n++) {
			if (cal_apply_ext()) { return; }		/* saved calibration arrived: no sweep needed */
			if (ir_adc_read3(raw)) {
				s3_line_cal_feed(&line, raw);
				for (i = 0; i < 3; i++) { raw_now[i] = raw[i]; }
			}
			(void)tk_dly_tsk(S3_LINE_PERIOD_MS);
		}
		if (s3_line_cal_end(&line)) {
			S3_PRINT("[S3] calibration OK  L %u..%u  C %u..%u  R %u..%u\n",
				 (UW)line.raw_min[0], (UW)line.raw_max[0], (UW)line.raw_min[1],
				 (UW)line.raw_max[1], (UW)line.raw_min[2], (UW)line.raw_max[2]);
			return;
		}
		S3_PRINT("[S3] calibration FAILED (needs a swing of %d on every sensor): "
			 "L %u..%u  C %u..%u  R %u..%u. Check wiring/height, retrying\n", (INT)S3_MIN_CAL_RANGE,
			 (UW)line.raw_min[0], (UW)line.raw_max[0], (UW)line.raw_min[1],
			 (UW)line.raw_max[1], (UW)line.raw_min[2], (UW)line.raw_max[2]);
	}
}

EXPORT void line_follow_task(INT stacd, void *exinf)
{
	uint16_t	raw[3];
	s3_line_out_t	out;
	uint32_t	next;
	INT		d;
#if S3_STATUS_MS > 0
	UW		tick = 0;
#endif
#if S3_TIMING_PIN >= 0
	UINT		lvl = 0;
#endif

	(void)stacd; (void)exinf;

#if S3_TIMING_PIN >= 0
	(void)gpio_set_pin(S3_TIMING_PIN, GPIO_MODE_OUT);
#endif
	s3_bcadc_init(&bc_adc);
	s3_jx_init(&jx);
	s3_jp_init(&jp);
	bc_fast = ir_fast_start() ? 1u : 0u;	/* before calibrate(): from now on the interrupt owns the ADC */
	calibrate();
	fast_flush();
	ready_flag = 1;
	next = now_ms();

	while (1) {
		(void)cal_apply_ext();				/* saved calibration sent later: use it from now on */
		if (cal_redo) {					/* dashboard: sweep again (robot not running) */
			cal_redo = 0; ready_flag = 0;
			calibrate();
			fast_flush();
			ready_flag = 1; next = now_ms();
		}
#if S3_TIMING_PIN >= 0
		lvl ^= 1u;
		(void)gpio_set_val(S3_TIMING_PIN, lvl);		/* scope/logic analyser: period should be 2 x 5 ms */
#endif
		if (ir_adc_read3(raw)) {
			INT i;
			for (i = 0; i < 3; i++) { raw_now[i] = raw[i]; }
			{
				int16_t bv = s3_line_norm(&line, S3_BC_SENSOR_IDX, raw[S3_BC_SENSOR_IDX]);
				int16_t cv = s3_line_norm(&line, 1, raw[1]);		/* raw[1] = centre */
				int16_t pk = bc_fast ? 0 : bv;			/* darkest (filtered) fast sample this loop (log) */
				UB lv_any = 0u;
#if S3_BC_FROM_ADC
				if (bc_fast) {
					s3_fast_smp_t fs;
					int16_t fv; uint32_t ft; int32_t fe;
					while (ir_fast_pop(&fs)) {			/* every 1 ms sample since the last loop */
						if (!bf_step(s3_line_norm(&line, S3_BC_SENSOR_IDX, fs.v), fs.t_us, fs.enc, &fv, &ft, &fe)) { continue; }
						if (fv > pk) { pk = fv; }
						bc_line_check(fv, cv, fe);
						bc_adc_step(&bc_fast_cfg, fv, ft, fe);
						lv_any |= bc_lvl;
					}
				} else {
					int32_t el, er;
					encoder_read(&el, &er);
					bc_line_check(bv, cv, (el + er) / 2);
					bc_adc_step(&bc_adc_cfg, bv, ir_time_us(), (el + er) / 2);
					lv_any = bc_lvl;
				}
#endif
				/* recorded run / scan log: one value per loop. Fast path: the darkest sample
				   since the last loop, so a thin bar between two loops still shows. */
				raw_ring[raw_total & (RAW_RING - 1u)] = (UB)((pk / 10) | ((bc_lvl || lv_any) ? 0x80 : 0));
			}
			{
			/* "going straight" in the last 0.5 s: the pair itself crosses the cross line ~3 cm
			   before the left sensor does, and that briefly looks like a bend */
			jx_tick++;
			if (line.straight_count >= S3_JUNC_STRAIGHT_SAMPLES) { jx_straight_at = jx_tick; }
			BOOL straight = ((UW)(jx_tick - jx_straight_at) < 100u);
			BOOL straight_now = ((UW)(jx_tick - jx_straight_at) < 20u);	/* straight within the last 100 ms
								   (the line slides towards the right sensor just before the bar) */
			old3 = 0u;
			s3_line_step(&line, raw, s3_barcode_busy(), &out);
#if S3_JUNC_FROM_LEFT
			old3 = ((out.events & S3_LINE_EVT_JUNCTION) != 0u) ? 1u : 0u;	/* kept for the recorded run only */
			out.events &= (uint8_t)~S3_LINE_EVT_JUNCTION;		/* the old "all 3 black" rule cannot work here */
			{
				int16_t past = 0;
				int32_t l, r;
				encoder_read(&l, &r);
				if ((out.norm[1] > S3_BLACK_THRESHOLD) || (out.norm[2] > S3_BLACK_THRESHOLD)) { pair_seen_at = jx_tick; }
				int16_t lv = s3_line_norm(&line, S3_BC_SENSOR_IDX, raw[S3_BC_SENSOR_IDX]);
				if (s3_jx_step(&jx, lv,
					       (UW)(jx_tick - pair_seen_at) < (UW)S3_JX_PAIR_RECENT,
					       straight && !out.lost, (l + r) / 2, &past)
				    && ((UW)(jx_tick - junc_at) >= 100u)) {	/* 2026-11-19 run 3: the lone-mark rule reported
									   the same crossing again 85 ms after the pair rule */
					int32_t win = (((int32_t)past + S3_JX_BC_WINDOW_MM) * S3_JX_COUNTS_PER_10MM) / 10;
					INT near = bc_edges_near((l + r) / 2, win);
					if (near > S3_JX_BC_EDGES_MAX) {
						S3_PRINT("[S3] lone mark with %d barcode edges around it: a barcode, not a junction\n", (INT)near);
					} else {
						junc_at = jx_tick;
						out.events |= S3_LINE_EVT_JUNCTION;
						junc_past = (past > 255) ? 255 : ((past < 0) ? 0 : past);
						s3_jp_init(&jp);
					}
				}
#if S3_JP_ENABLE
				/* raw norms: s3_line_step may zero the left one while centre + right are black */
				if (s3_jp_step(&jp, lv, s3_line_norm(&line, 1, raw[1]), s3_line_norm(&line, 2, raw[2]),
					       straight_now, s3_barcode_busy(), (l + r) / 2)
				    && ((UW)(jx_tick - junc_at) >= 100u)) {
					junc_at = jx_tick;
					out.events |= S3_LINE_EVT_JUNCTION;
					junc_past = 0;			/* left sensor at the near edge of the bar */
					s3_jx_init(&jx);		/* no second report from the lone-mark rule */
				}
#endif
			}
#endif
			}
			pos_now        = out.pos;
			lost_flag      = out.lost ? 1 : 0;
			any_black_flag = out.any_black ? 1 : 0;

			steer_publish((int8_t)out.steer);		/* IF-09: one 16-bit store, seq + correction */

			{	/* recorded run: centre / right, then publish this sample (raw_total moved last) */
				UW k = raw_total & (RAW_RING - 1u);
				int16_t cn = out.norm[1], rn = out.norm[2];
				raw_c[k] = (UB)(((cn < 0 ? 0 : cn) / 10) | (((out.events & S3_LINE_EVT_JUNCTION) != 0u) ? 0x80 : 0));
				raw_r[k] = (UB)(((rn < 0 ? 0 : rn) / 10) | (old3 ? 0x80 : 0));
				S3_MB();
				raw_total++;
			}
			if ((out.events & S3_LINE_EVT_JUNCTION) != 0u) {
				junc_count++;
				(void)vc_post(VC_EV_MAKE(VC_EV_JUNCTION, (uint32_t)junc_past));	/* mm past the crossing */
#if S3_VERBOSE
				S3_PRINT("[S3] junction, line pos %d\n", (INT)out.pos);
#endif
			}
			if ((out.events & S3_LINE_EVT_LOST) != 0u) {
				(void)vc_post(VC_EV_MAKE(VC_EV_LINE_LOST, 0));
#if S3_VERBOSE
				S3_PRINT("[S3] line LOST\n");
#endif
			}
			if ((out.events & S3_LINE_EVT_FOUND) != 0u) {
				(void)vc_post(VC_EV_MAKE(VC_EV_LINE_FOUND, 0));
#if S3_VERBOSE
				S3_PRINT("[S3] line found\n");
#endif
			}
#if S3_STATUS_MS > 0
			if ((++tick * S3_LINE_PERIOD_MS) >= S3_STATUS_MS) {
				tick = 0;
				S3_PRINT("[S3] raw %u %u %u  norm %d %d %d  pos %d steer %d lost %d\n",
					 (UW)raw[0], (UW)raw[1], (UW)raw[2], (INT)out.norm[0], (INT)out.norm[1],
					 (INT)out.norm[2], (INT)out.pos, (INT)out.steer, (INT)out.lost);
			}
#endif
		}
		/* ADC timed out: publish nothing. Motion Control sees the stale sequence number after
		   60 ms and drives straight (safe), instead of using a wrong value. */

		/* drift-free 5 ms period: wait until the NEXT slot, not "5 ms from now" */
		next += S3_LINE_PERIOD_MS;
		d = (INT)(int32_t)(next - now_ms());
		if (d > 0) {
			(void)tk_dly_tsk((RELTIM)d);
		} else {
			next = now_ms();			/* we are late: resynchronise instead of racing to catch up */
			(void)tk_dly_tsk(1);			/* always let lower-priority tasks run */
		}
	}
}
