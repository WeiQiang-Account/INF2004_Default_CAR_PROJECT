/*
 *	drv_ir.c
 *	Subsystem 3 -- IR hardware.
 *
 *	ADC: read with the RP2040 registers directly (same style as S5's s5_hw.h),
 *	because the kernel's ADC device driver would need tk_opn_dev and an
 *	interrupt per conversion. ONE task (Line Follow) reads it: TEAM.md section 3.
 *
 *	GP7 edges: the shared GPIO interrupt (S2, drv_gpio_irq.c) calls our branch
 *	with a timestamp it took at IRQ entry. The branch ONLY stores
 *	(time, encoder count, level) in a ring buffer and sets flg_bar_edge
 *	(< 2 us rule, IF-11).
 *
 *	APIs used: gpio_irq_register (S2), encoder_read (S2, IF-12), tk_set_flg,
 *	           libbsp gpio_set_pin, sysdef.h register macros
 */
#include "subsystem3.h"
#include "drv_ir.h"
#include "../subsystem2/drv_gpio_irq.h"	/* gpio_irq_register(), GPIO_EVT_* */
#include "../subsystem2/drv_encoder.h"		/* encoder_read() */

/* RP2040 ADC registers (datasheet 4.9). Own names: the kernel's ADC driver uses ADC_CS etc. */
#define S3_ADC_BASE		0x4004C000u
#define S3_ADC_CS		(S3_ADC_BASE + 0x00)
#define S3_ADC_RESULT		(S3_ADC_BASE + 0x04)
#define S3_ADC_DIV		(S3_ADC_BASE + 0x10)
#define S3_ADC_CS_EN		(1u << 0)
#define S3_ADC_CS_START_ONCE	(1u << 2)
#define S3_ADC_CS_READY		(1u << 8)
#define S3_ADC_CS_AINSEL_POS	12
#define S3_GPIO_FUNC_NULL	31u			/* pin function "none" (analog) */

LOCAL const UB	adc_pin[3] = { S3_PIN_IR_LEFT, S3_PIN_IR_CENTER, S3_PIN_IR_RIGHT };	/* ADC0..ADC2 = GP26..GP28 */
LOCAL volatile UW	adc_errors;

/* ------------------------------------------------------------------ edge ring buffer */
LOCAL volatile s3_edge_t	edge_buf[S3_EDGE_BUF_SIZE];
LOCAL volatile UW	edge_head;		/* written only by the IRQ  */
LOCAL volatile UW	edge_tail;		/* written only by the task */
LOCAL volatile UW	edge_total;
LOCAL volatile UW	edge_lost;

#define MEM_BARRIER()	__asm volatile("dmb" ::: "memory")	/* the IRQ runs on core 1, the task may run on core 0 */

/* Runs inside the shared GPIO IRQ (core 1): store the edge, wake the task. Nothing else. */
LOCAL void edge_branch(uint32_t gpio, uint32_t events, uint32_t levels, uint32_t t_us)
{
	UW	h = edge_head;
	UW	lv;
	W	l, r;

	(void)gpio;
	if (((events & GPIO_EVT_RISE) != 0u) && ((events & GPIO_EVT_FALL) != 0u)) {
		return;				/* rise AND fall latched together: a spike shorter than the IRQ latency */
	}
	lv = ((events & GPIO_EVT_RISE) != 0u) ? 1u : 0u;	/* direction of THIS edge (levels may already have moved on) */
	(void)levels;

	edge_total++;
	if ((UW)(h - edge_tail) >= S3_EDGE_BUF_SIZE) {		/* buffer full: count it, never block */
		edge_lost++;
		return;
	}
	encoder_read((int32_t *)&l, (int32_t *)&r);		/* IF-12: two aligned 32-bit reads */
	edge_buf[h & (S3_EDGE_BUF_SIZE - 1)].t_us  = t_us;
	edge_buf[h & (S3_EDGE_BUF_SIZE - 1)].enc   = (l + r) / 2;
	edge_buf[h & (S3_EDGE_BUF_SIZE - 1)].level = (UB)lv;
	MEM_BARRIER();
	edge_head = h + 1;				/* move head LAST: the task never sees a half-written entry */

	(void)tk_set_flg(flg_bar_edge, FLG_S3_EDGE);
}

BOOL ir_edge_pop(s3_edge_t *e)
{
	UW	t = edge_tail;

	if (t == edge_head) {
		return FALSE;
	}
	MEM_BARRIER();
	e->t_us  = edge_buf[t & (S3_EDGE_BUF_SIZE - 1)].t_us;
	e->enc   = edge_buf[t & (S3_EDGE_BUF_SIZE - 1)].enc;
	e->level = edge_buf[t & (S3_EDGE_BUF_SIZE - 1)].level;
	MEM_BARRIER();
	edge_tail = t + 1;
	return TRUE;
}

UW ir_edge_count(void)   { return edge_total; }
UW ir_edge_dropped(void) { return edge_lost; }
UW ir_adc_errors(void)   { return adc_errors; }
UW ir_time_us(void)      { return in_w(TIMER_TIMERAWL); }

/* ------------------------------------------------------------------ hardware setup */
void ir_hw_init(void)
{
	INT	i;

	/* ADC out of reset (same guard as S2's motor_init: only CLEAR the bit) */
	if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_ADC) == 0u) {
		clr_w(RESETS_RESET, RESETS_RESET_ADC);
		while ((in_w(RESETS_RESET_DONE) & RESETS_RESET_ADC) == 0u) { }
	}
	out_w(S3_ADC_CS, S3_ADC_CS_EN);

	/* GP26..GP28: analog. No digital input buffer, no pull resistors (the default pull-down would load the sensor) */
	for (i = 0; i < 3; i++) {
		clr_w(GPIO(adc_pin[i]), GPIO_IE | GPIO_PUE | GPIO_PDE);
		out_w(GPIO_CTRL(adc_pin[i]), S3_GPIO_FUNC_NULL);
	}

	/* GP7: digital input, no pull; edges arrive through S2's shared GPIO IRQ */
	(void)gpio_set_pin(S3_PIN_IR_RIGHT_DO, GPIO_MODE_IN);
	clr_w(GPIO(S3_PIN_IR_RIGHT_DO), GPIO_PUE | GPIO_PDE);
	gpio_irq_register(S3_PIN_IR_RIGHT_DO, edge_branch);	/* IF-11; enabled by motion_task on core 1 */
}

/* One conversion on ADC input 'ch' (0..2). 12-bit result. */
LOCAL BOOL adc_one(UINT ch, uint16_t *out)
{
	UW	n;

	out_w(S3_ADC_CS, S3_ADC_CS_EN | (ch << S3_ADC_CS_AINSEL_POS) | S3_ADC_CS_START_ONCE);
	for (n = 0; n < 2000u; n++) {			/* a conversion takes ~2 us; 2000 loops is far more than enough */
		if ((in_w(S3_ADC_CS) & S3_ADC_CS_READY) != 0u) {
			*out = (uint16_t)(in_w(S3_ADC_RESULT) & 0x0FFFu);
			return TRUE;
		}
	}
	adc_errors++;
	return FALSE;
}

#if S3_BC_FAST_US > 0
LOCAL BOOL fast_get3(uint16_t raw[3]);
LOCAL volatile UB	fast_on;		/* the 1 ms timer interrupt owns the ADC now */
#endif

BOOL ir_adc_read3(uint16_t raw[3])
{
	BOOL	ok = TRUE;
	UINT	ch;

#if S3_BC_FAST_US > 0
	if (fast_on) { return fast_get3(raw); }	/* never start a conversion while the interrupt owns the ADC */
#endif

	for (ch = 0; ch < 3; ch++) {
		if (!adc_one(ch, &raw[ch])) {
			raw[ch] = 0;
			ok = FALSE;
		}
	}
#if S3_SWAP_LR
	{	/* the outer sensors are wired the other way round on this robot */
		uint16_t t = raw[0];
		raw[0] = raw[2];
		raw[2] = t;
	}
#endif
	return ok;
}

/* ------------------------------------------------------------------ fast barcode sampling
 * 2026-11-25: the kernel tick is 10 ms (CNF_TIMER_PERIOD), and tk_dly_tsk adds one tick, so the
 * Line Follow loop really runs every ~20 ms, not 5 ms: a thin bar got 1-3 samples, fewer with the
 * sensor higher up (blurred spot). A hardware timer alarm (ALARM3, IRQ 3, unused by anything else)
 * now reads all three IR inputs every S3_BC_FAST_US. The interrupt is the ONLY ADC user while it
 * runs: the task gets the newest three values from ir_adc_read3(), and every barcode-sensor
 * sample (value, time, encoder count) from ir_fast_pop(). Line following itself is unchanged.  */
#if S3_BC_FAST_US > 0
#define S3_ALARM_NUM		3u
#define S3_ALARM_IRQ		(3)			/* TIMER_IRQ_3 */
#define S3_ALARM_INTPRI		(3)			/* lowest: never delays the encoder / GPIO interrupt */
#define S3_FAST_RING		256u			/* power of 2: 256 ms of samples */
#define S3_FAST_MIN_LEAD_US	50			/* next alarm must be at least this far ahead */
#define S3_FAST_READ_TRIES	8			/* sequence-lock retries when reading the newest values */
#define S3_FAST_START_WAIT_US	20000u			/* wait this long for the first interrupt at start-up */

LOCAL s3_fast_smp_t	fast_ring[S3_FAST_RING];
LOCAL volatile UW	fast_head, fast_tail, fast_lost, fast_n;
LOCAL volatile uint16_t	fast_raw[3];
LOCAL volatile UW	fast_seq;		/* odd while fast_raw is being written */
LOCAL volatile UB	fast_ok;
LOCAL UW		fast_next;

LOCAL void fast_hdr(UINT intno)
{
	uint16_t	r[3];
	UW		t, h;
	UINT		ch;
	BOOL		ok = TRUE;
	W		l, rr;

	(void)intno;
	out_w(TIMER_INTR, 1u << S3_ALARM_NUM);		/* clear */
	t = in_w(TIMER_TIMERAWL);
	fast_next += S3_BC_FAST_US;
	if ((INT)(fast_next - t) < S3_FAST_MIN_LEAD_US) { fast_next = t + S3_BC_FAST_US; }	/* late: resynchronise */
	out_w(TIMER_ALARM3, fast_next);			/* writing the alarm arms it */

	for (ch = 0; ch < 3; ch++) {
		if (!adc_one(ch, &r[ch])) { r[ch] = 0; ok = FALSE; }
	}
#if S3_SWAP_LR
	{ uint16_t x = r[0]; r[0] = r[2]; r[2] = x; }
#endif
	fast_seq++; MEM_BARRIER();
	fast_raw[0] = r[0]; fast_raw[1] = r[1]; fast_raw[2] = r[2]; fast_ok = (UB)ok;
	MEM_BARRIER(); fast_seq++;
	fast_n++;

	h = fast_head;
	if ((UW)(h - fast_tail) >= S3_FAST_RING) { fast_lost++; return; }
	encoder_read((int32_t *)&l, (int32_t *)&rr);
	fast_ring[h & (S3_FAST_RING - 1u)].v    = r[S3_BC_SENSOR_IDX];
	fast_ring[h & (S3_FAST_RING - 1u)].t_us = t;
	fast_ring[h & (S3_FAST_RING - 1u)].enc  = (l + rr) / 2;
	MEM_BARRIER();
	fast_head = h + 1u;
}

LOCAL BOOL fast_get3(uint16_t raw[3])
{
	UW s;
	INT tries;
	BOOL ok = FALSE;
	for (tries = 0; tries < S3_FAST_READ_TRIES; tries++) {
		s = fast_seq; MEM_BARRIER();
		if (s & 1u) { continue; }
		raw[0] = fast_raw[0]; raw[1] = fast_raw[1]; raw[2] = fast_raw[2]; ok = fast_ok;
		MEM_BARRIER();
		if (s == fast_seq) { return ok; }
	}
	return FALSE;
}

/* call once from the Line Follow task. The interrupt runs on the core that called this. */
BOOL ir_fast_start(void)
{
	T_DINT	dint;
	ER	er;
	UINT	imask;
	UW	reg   = NVIC_IPR_BASE + ((S3_ALARM_IRQ / 4) * 4);
	UINT	shift = (S3_ALARM_IRQ % 4) * 8;
	UW	v, t0;

	if (fast_on) { return TRUE; }
	dint.intatr = TA_HLNG;
	dint.inthdr = (FP)fast_hdr;
	er = tk_def_int(S3_ALARM_IRQ, &dint);
	if (er != E_OK) {
		S3_PRINT("[S3] fast barcode sampling NOT started (tk_def_int %d): 20 ms sampling\n", (INT)er);
		return FALSE;
	}
	fast_head = fast_tail = 0u;
	DI(imask);
	/* NVIC priority: whole-word read-modify-write (Cortex-M0+, see drv_gpio_irq.c) */
	v  = in_w(reg);
	v &= ~(0xFFu << shift);
	v |= (((UW)S3_ALARM_INTPRI & 0x3u) << 6) << shift;
	out_w(reg, v);
	out_w(TIMER_INTR, 1u << S3_ALARM_NUM);
	out_w(TIMER_INTE, in_w(TIMER_INTE) | (1u << S3_ALARM_NUM));
	out_w(NVIC_ICPR(S3_ALARM_IRQ), 1u << (S3_ALARM_IRQ % 32));
	out_w(NVIC_ISER(S3_ALARM_IRQ), 1u << (S3_ALARM_IRQ % 32));
	fast_on = 1u;					/* from here on only the interrupt converts */
	fast_next = in_w(TIMER_TIMERAWL) + S3_BC_FAST_US;
	out_w(TIMER_ALARM3, fast_next);
	EI(imask);

	t0 = in_w(TIMER_TIMERAWL);			/* wait (max 20 ms) for the first sample */
	while ((fast_n == 0u) && ((UW)(in_w(TIMER_TIMERAWL) - t0) < S3_FAST_START_WAIT_US)) { }
	if (fast_n == 0u) {
		DI(imask);
		out_w(TIMER_INTE, in_w(TIMER_INTE) & ~(1u << S3_ALARM_NUM));
		fast_on = 0u;
		EI(imask);
		S3_PRINT("[S3] fast barcode sampling: no interrupt, back to 20 ms sampling\n");
		return FALSE;
	}
	S3_PRINT("[S3] fast barcode sampling ON: every %d us\n", (INT)S3_BC_FAST_US);
	return TRUE;
}

BOOL ir_fast_on(void) { return fast_on != 0u; }
UW   ir_fast_lost(void) { return fast_lost; }

BOOL ir_fast_pop(s3_fast_smp_t *s)
{
	UW t = fast_tail;
	if (t == fast_head) { return FALSE; }
	MEM_BARRIER();
	*s = fast_ring[t & (S3_FAST_RING - 1u)];
	MEM_BARRIER();
	fast_tail = t + 1u;
	return TRUE;
}
#else
BOOL ir_fast_start(void) { return FALSE; }
BOOL ir_fast_on(void) { return FALSE; }
UW   ir_fast_lost(void) { return 0; }
BOOL ir_fast_pop(s3_fast_smp_t *s) { (void)s; return FALSE; }
#endif
