/*
 *	task_imu_terrain.c
 *	Subsystem 4 -- IMU Terrain (S4_PRI_TERRAIN), woken by every new sample (20 ms).
 *
 *	Region A (hump): pitch from the complementary filter; h += sin(pitch) x ds,
 *	  ds = mean left/right encoder distance (IF-12), so the error does not grow
 *	  with time (NFR15). HUMP_START / HUMP_DONE (peak = max h) go to the VC.
 *	Region B (motion class): STATIONARY / MOVING / TURNING / ACCELERATING and
 *	  the yaw rate (FR18, FR19), read by the VC and telemetry through getters.
 *	While the IMU is LOST, hump detection is off (degraded mode).
 *
 *	APIs used: tk_wai_flg, encoder_read (S2), vc_post (S5)
 */
#include "subsystem4.h"
#include "../subsystem2/drv_encoder.h"		/* encoder_read() */
#include "../subsystem2/motion_config.h"	/* MM_PER_COUNT (measured CPR 2535, wheel 63 mm) */
#include "../subsystem5/vc_events.h"		/* vc_post(), VC_EV_* */
#include "drv_mpu6050.h"			/* mpu_has_gyro() */

LOCAL s4_pitch_t	pitch;
LOCAL s4_hump_t		hump;
LOCAL UINT		hold;			/* samples left without new humps (turn / speed change), 2026-11-26 */
LOCAL s4_side_t		side;			/* one-side hump (one wheel lifted), 2026-11-25 */
/* one hump = one "episode": START when either rule starts, DONE when both are back on the flat;
   the reported height is the higher of the two (a one-side hump also tips the nose a little). */
LOCAL struct { UB active, got; float peak; INT side; UH last, max, n; } ep;
LOCAL s4_class_t	mclass;

/* ---- hump trace (2026-11-25, dashboard "Hump test"): every 20 ms sample of the pitch, the probe
 * height and the distance goes into a ring (10 s). After each hump (DONE or RAMP, plus 0.5 s) or
 * when the dashboard asks ("htrace": the last 8 s, for a hump that was NOT detected), the samples
 * are copied into a snapshot that Buddy 1 publishes on se14/robot/hscan.
 * Snapshot sample = 9 bytes, big-endian: pitch 0.1 deg (int16), probe height 0.1 mm (int16),
 * one-side height 0.1 mm (int16, + = left wheel up), distance 0.5 mm from the first sample (uint16),
 * state (uint8: bits 0-1 hump state, bit 2 one-side hump active). */
#define HT_RING		512u			/* power of 2: 10.24 s */
#define HT_PRE		50u			/* 1 s before HUMP_START */
#define HT_POST		25u			/* 0.5 s after DONE / RAMP */
typedef struct { int16_t p10, h10, s10; float dist; uint8_t st; } ht_smp_t;
LOCAL ht_smp_t		ht_ring[HT_RING];
LOCAL UW		ht_n;			/* samples recorded */
LOCAL float		ht_dist;		/* distance travelled (mm, forward +) */
LOCAL UW		ht_start_at;		/* ht_n at the last HUMP_START */
LOCAL UW		ht_snap_at;		/* take the snapshot when ht_n reaches this (0 = none pending) */
LOCAL UB		ht_kind;		/* of the pending snapshot: 1 hump, 2 ramp, 3 dashboard */
LOCAL volatile UB	ht_req;			/* dashboard asked for one */
LOCAL struct {
	UW	id;
	UB	kind;
	UH	peak, max, humps, n;
	B	side;				/* of the reported hump: 0 both wheels, +1 left, -1 right */
	UB	d[S4_HTRACE_MAX * S4_HTRACE_BYTES];
} ht_snap;
LOCAL volatile UW	ht_ver;			/* odd while ht_snap is being written */

#define HT_I16_LIM	32000.0f		/* keep x10 values inside int16_t */
#define HT_DIST_PER_MM	2.0f			/* distance stored in 0.5 mm steps */
LOCAL int16_t clamp16(float v) { return (int16_t)((v > HT_I16_LIM) ? HT_I16_LIM : ((v < -HT_I16_LIM) ? -HT_I16_LIM : v)); }
LOCAL void ht_record(float p, float ds, const s4_hump_t *h, const s4_side_t *sd)
{
	ht_smp_t *e = &ht_ring[ht_n & (HT_RING - 1u)];
	float hh = h->h_mm * 10.0f, pp = p * 10.0f;
	e->s10 = clamp16(sd->h_mm * 10.0f * (float)sd->side);
	ht_dist += ds;
	e->p10 = clamp16(pp);
	e->h10 = clamp16(hh);
	e->dist = ht_dist;
	e->st = (uint8_t)((uint8_t)h->state | (sd->state ? 4u : 0u));
	ht_n++;
}

LOCAL void ht_snapshot(UW from, UB kind, const s4_hump_t *h)
{
	UW n, i;
	float d0;
	if ((UW)(ht_n - from) > ht_n) { from = 0u; }		/* just after start-up: fewer samples exist */
	if ((ht_n - from) > S4_HTRACE_MAX) { from = ht_n - S4_HTRACE_MAX; }
	if ((ht_n - from) > HT_RING) { from = ht_n - HT_RING; }
	n = ht_n - from;
	if (n == 0u) { return; }
	d0 = ht_ring[from & (HT_RING - 1u)].dist;
	ht_ver++; __asm volatile("dmb" ::: "memory");
	for (i = 0; i < n; i++) {
		const ht_smp_t *e = &ht_ring[(from + i) & (HT_RING - 1u)];
		UB *o = &ht_snap.d[i * S4_HTRACE_BYTES];
		float dd = (e->dist - d0) * HT_DIST_PER_MM;
		UH du = (UH)((dd < 0.0f) ? 0 : ((dd > 65535.0f) ? 65535 : dd));
		o[0] = (UB)((UH)e->p10 >> 8); o[1] = (UB)e->p10;
		o[2] = (UB)((UH)e->h10 >> 8); o[3] = (UB)e->h10;
		o[4] = (UB)((UH)e->s10 >> 8); o[5] = (UB)e->s10;
		o[6] = (UB)(du >> 8);         o[7] = (UB)du;
		o[8] = e->st;
	}
	ht_snap.kind  = kind;
	ht_snap.peak  = (kind == 1u) ? h->last_peak_mm : 0u;
	ht_snap.side  = (B)((kind == 1u) ? ep.side : 0);
	ht_snap.max   = h->max_peak_mm;
	ht_snap.humps = h->humps;
	ht_snap.n     = (UH)n;
	ht_snap.id++;
	if (ht_snap.id == 0u) { ht_snap.id = 1u; }
	__asm volatile("dmb" ::: "memory"); ht_ver++;
}

/* Buddy 1 (Wi-Fi task): read the snapshot. 0 = changed while reading / none */
void s4_htrace_request(void) { ht_req = 1u; }
UW   s4_htrace_id(void) { return ht_snap.id; }
INT  s4_htrace_head(UW id, UINT *kind, UINT *peak, UINT *max, UINT *humps, INT *sd)
{
	UW v = ht_ver;
	INT n;
	__asm volatile("dmb" ::: "memory");
	if ((v & 1u) || (ht_snap.id != id)) { return 0; }
	*kind = ht_snap.kind; *peak = ht_snap.peak; *max = ht_snap.max; *humps = ht_snap.humps; *sd = ht_snap.side;
	n = (INT)ht_snap.n;
	__asm volatile("dmb" ::: "memory");
	return (v == ht_ver) ? n : 0;
}
/* samples off.. (max 'max' samples) as S4_HTRACE_BYTES each into out; returns samples, 0 = end, -1 = stale */
INT  s4_htrace_samples(UW id, INT off, UB *out, INT max)
{
	UW v = ht_ver;
	INT n, i;
	__asm volatile("dmb" ::: "memory");
	if ((v & 1u) || (ht_snap.id != id)) { return -1; }
	n = (INT)ht_snap.n - off;
	if (n > max) { n = max; }
	if (n < 0) { n = 0; }
	for (i = 0; i < n * (INT)S4_HTRACE_BYTES; i++) { out[i] = ht_snap.d[off * (INT)S4_HTRACE_BYTES + i]; }
	__asm volatile("dmb" ::: "memory");
	return (v == ht_ver) ? n : -1;
}

EXPORT void imu_terrain_task(INT stacd, void *exinf)
{
	UINT		ptn;
	ER		er;
	s4_shared_t	sh;
	int32_t		l, r, l0, r0;
	UW		last_seq = 0;
	const float	dt = (float)S4_PERIOD_MS / 1000.0f;
	float		spd_prev = 0.0f, acc_g = 0.0f;

	(void)stacd; (void)exinf;
	s4_pitch_init(&pitch);
	s4_hump_init(&hump);
	s4_side_init(&side);
	s4_class_init(&mclass);
	encoder_read(&l0, &r0);

	for (;;) {
		er = tk_wai_flg(flg_imu_new, FLG_S4_SAMPLE, TWF_ORW | TWF_BITCLR, &ptn, 5 * S4_PERIOD_MS);

		encoder_read(&l, &r);
		{
			float ds = ((float)((l - l0) + (r - r0)) * 0.5f) * MM_PER_COUNT;   /* mean of both wheels */
			float spd = ds / dt;
			/* turn rate from the wheels (left turn = +), used when the IMU has no gyro (GY-511) */
			float wyaw = (((float)((r - r0) - (l - l0)) * MM_PER_COUNT) / TRACK_WIDTH_MM) / dt * 57.29578f;
			float yaw;
			float dv = spd - spd_prev;		/* speed change over this 20 ms */
			float p, lin;
			uint8_t ev, sev;
			float ds_h;
			s4_mclass_t c;
			l0 = l;
			r0 = r;
			spd_prev = spd;

			if ((er != E_OK) || (s4_imu_state() == S4_IMU_LOST)) {
				/* no IMU: no humps; motion class from the wheels only */
				s4_hump_init(&hump);
				s4_side_init(&side);
				ep.active = 0u;
				hump.last_peak_mm = ep.last; hump.max_peak_mm = ep.max; hump.humps = ep.n;	/* keep the run's results */
				c = s4_class_step(&mclass, wyaw, spd, 0.0f);
				s4_terrain_publish(0, (UINT)c, (INT)wyaw, &hump);
				continue;
			}
			s4_shared_read(&sh);
			if (!sh.valid || (sh.seq == last_seq)) {
				continue;
			}
			last_seq = sh.seq;

			pitch.alpha = mpu_has_gyro() ? S4_ALPHA : S4_ALPHA_NOGYRO;
			yaw = mpu_has_gyro() ? s4_yaw_rate_dps(&sh.s) : wyaw;
			if (!mpu_has_gyro()) {
				/* robot's own speed change from the wheels, lightly smoothed */
				acc_g = (0.5f * acc_g) + (0.5f * ((dv / dt) / 9810.0f));
				s4_remove_fwd_accel(&sh.s, acc_g);
			}
			p = s4_pitch_step(&pitch, &sh.s, dt);
			lin = mpu_has_gyro() ? (s4_fwd_accel_g(&sh.s) - s4_sinf(p * S4_DEG2RAD))   /* remove gravity along the slope */
					     : acc_g;
			c = s4_class_step(&mclass, yaw, spd, lin);
			{	/* 2026-11-26: turning / speeding up / braking is not a hump: hold off new humps */
				float ay = (yaw < 0.0f) ? -yaw : yaw;
				if ((ay > S4_TURN_DPS) || (c == S4_TURNING) || (c == S4_ACCELERATING)) {
					hold = S4_HUMP_HOLD_SAMPLES;
				} else if (hold > 0u) {
					hold--;
				} else {
					/* steady: humps may start */
				}
			}
			ds_h = ((hold > 0u) && (hump.state == S4_FLAT) && (side.state == 0u)) ? 0.0f : ds;	/* no start while held */
			ev  = s4_hump_step(&hump, p, ds_h, S4_PERIOD_MS);	/* both wheels: pitch probe */
			sev = s4_side_step(&side, &sh.s, ds_h);			/* one wheel: sideways lean */
			ht_record(p, ds, &hump, &side);
			if (((ev == S4_HUMP_EV_START) || (sev == S4_HUMP_EV_START)) && !ep.active) {
				ep.active = 1u; ep.got = 0u; ep.peak = 0.0f; ep.side = 0;
				ht_start_at = ht_n - 1u;
				(void)vc_post(VC_EV_MAKE(VC_EV_HUMP_START, 0));
#if S4_VERBOSE
				S4_PRINT("[S4] hump START (%s, pitch %d.%d deg)\n", (sev == S4_HUMP_EV_START) ? "one side" : "both wheels",
					 (INT)p, (INT)(((p < 0.0f) ? -p : p) * 10.0f) % 10);
#endif
			}
			if (ev == S4_HUMP_EV_DONE) {
				ep.got = 1u;
				if ((float)hump.last_peak_mm > ep.peak) { ep.peak = (float)hump.last_peak_mm; ep.side = 0; }
			}
			if (sev == S4_HUMP_EV_DONE) {
				ep.got = 1u;
				if ((side.peak_mm + 0.5f) > ep.peak) { ep.peak = side.peak_mm + 0.5f; ep.side = side.peak_side; }
			}
			if ((ev == S4_HUMP_EV_RAMP) || (sev == S4_HUMP_EV_RAMP)) {
#if S4_VERBOSE
				S4_PRINT("[S4] %s: kept rising/leaning for 300 mm = ramp, ignored\n", (sev == S4_HUMP_EV_RAMP) ? "one side" : "climb");
#endif
			}
			if (ep.active && (hump.state == S4_FLAT) && (side.state == 0u)) {
				ep.active = 0u;
				if (ep.got) {
					uint16_t mm = (ep.peak >= (float)S4_HUMP_MAX_MM) ? (uint16_t)S4_HUMP_MAX_MM : (uint16_t)ep.peak;
					ep.last = mm;
					if (mm > ep.max) { ep.max = mm; }
					if (ep.n < 0xFFFFu) { ep.n++; }
					hump.last_peak_mm = ep.last; hump.max_peak_mm = ep.max; hump.humps = ep.n;
					(void)vc_post(VC_EV_MAKE(VC_EV_HUMP_DONE, mm));	/* FR17: within 200 ms of leaving */
#if S4_VERBOSE
					S4_PRINT("[S4] hump DONE: peak %d mm%s (highest so far %d mm)\n", (INT)mm,
						 (ep.side > 0) ? ", LEFT wheel only" : ((ep.side < 0) ? ", RIGHT wheel only" : ""), (INT)ep.max);
#endif
					ht_snap_at = ht_n + HT_POST; if (ht_snap_at == 0u) { ht_snap_at = 1u; }
					ht_kind = 1u;
				} else {
					ht_snap_at = ht_n + HT_POST; if (ht_snap_at == 0u) { ht_snap_at = 1u; }
					ht_kind = 2u;					/* ramp: dropped */
				}
			}
			hump.last_peak_mm = ep.last; hump.max_peak_mm = ep.max; hump.humps = ep.n;	/* results of BOTH rules */
			if (ht_req) {				/* dashboard: the last 8 s now */
				ht_req = 0u;
				ht_snapshot(ht_n - S4_HTRACE_MAX, 3u, &hump);
			} else if ((ht_snap_at != 0u) && (ht_n == ht_snap_at)) {
				UW from = ht_start_at - HT_PRE;
				if ((UW)(ht_n - from) > S4_HTRACE_MAX) { from = ht_n - S4_HTRACE_MAX; }
				ht_snapshot(from, ht_kind, &hump);
				ht_snap_at = 0u;
			}
			{	/* telemetry: "on a hump" / height now from whichever rule is active */
				static s4_hump_t pub;
				pub = hump;
				if ((side.state != 0u) && ((hump.state == S4_FLAT) || (side.h_mm > hump.h_mm))) {
					if (hump.state == S4_FLAT) { pub.state = S4_CLIMBING; }
					pub.h_mm = side.h_mm;
				}
				s4_terrain_publish((INT)(p * 10.0f), (UINT)c, (INT)yaw, &pub);
			}
		}
	}
}
