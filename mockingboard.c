/* mockingboard.c -- dual Mockingboard card for a2emu-vera.
 *
 * One Mockingboard card holds two 6522 VIAs and two AY-3-8913 PSGs:
 *   subunit 0: 6522 at slot offsets $00-$0F and AY 0 (left channel)
 *   subunit 1: 6522 at slot offsets $80-$8F and AY 1 (right channel)
 * The card is accessed at its slot ROM window $Cn00-$CnFF and at the slot I/O
 * select window $C0n0-$C0nF.  Up to two cards can be installed (normally slot
 * 4 and slot 5), giving four AYs / twelve tone channels.
 *
 * The VIA register/timer/interrupt protocol follows Apple2TS's MIT-licensed
 * Mockingboard model (mockingboard.ts), including the latch/write command wire
 * protocol and the 6522 timer quirks that Apple II music players depend on.
 * The AY-3-8913 synthesis and stereo mixing follow the AppleWin model.
 */

#include "mockingboard.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MB_CPU_HZ 1020484.0
#define MB_AY_REGS 16

#define MB_IFR_T1 0x40u
#define MB_IFR_T2 0x20u
#define MB_IFR_IRQ 0x80u
#define MB_ACR_T1_CONT 0x40u
#define MB_ACR_T2_PULSE 0x20u

/* AppleWin's measured AY volume table, scaled to about 2/3 * 42*256 per voice. */
static const uint32_t MB_AY_LEVELS[16] = {
	0x0000u, 0x0385u, 0x053Du, 0x0770u,
	0x0AD7u, 0x0FD5u, 0x15B0u, 0x230Cu,
	0x2B4Cu, 0x43C1u, 0x5A4Bu, 0x732Fu,
	0x9204u, 0xAFF1u, 0xD921u, 0xFFFFu
};
#define MB_AY_AMPL (42u * 256u * 2u / 3u)

typedef struct {
	uint8_t orb, ora, ddrb, ddra, shr, acr, pcr;
	uint8_t ier;                 /* enable bits, low 7 */
	uint8_t ifr;                 /* flags low 7 + IRQ summary bit 7 */
	uint8_t t1_cl, t1_ch;        /* Timer 1 counter */
	uint8_t t1_ll, t1_lh;        /* Timer 1 latch */
	uint8_t t2_cl, t2_ch;        /* Timer 2 counter */
	uint8_t t2_ll;               /* Timer 2 latch low (high is written via T2CH) */
	uint8_t t1_started, t1_fired, t2_started, t2_fired;
	uint8_t reg_latch;

	uint8_t ay_regs[MB_AY_REGS];
	uint8_t ay_sel;
	uint8_t ay_valid;

	/* AY-3-8913 generator state */
	double   tone_phase[3];
	uint8_t  tone_high[3];
	double   env_cycles;
	uint32_t env_tick, env_internal_tick;
	uint32_t noise_tick, noise_rng;
	uint8_t  noise_toggle;
	int      env_counter;
	uint8_t  env_first, env_rev;
} mb_sub_t;

typedef struct {
	uint8_t present;
	uint8_t slot;
	mb_sub_t sub[MOCKINGBOARD_MAX_SUBUNITS];
} mb_card_t;

static mb_card_t g_cards[MOCKINGBOARD_MAX_CARDS];
static int       g_card_count;
static unsigned  g_last_tick;

static const uint8_t MB_SNAP_MAGIC[8] = { 'M', 'B', 'S', 'N', 'P', '1', 0, 0 };

typedef struct {
	uint8_t   count;
	uint8_t   slots[MOCKINGBOARD_MAX_CARDS];
	mb_card_t cards[MOCKINGBOARD_MAX_CARDS];
} mb_snapshot_t;

/* ------------------------------------------------------------------ helpers */

static int clamp16(int v) {
	if (v < -32768) return -32768;
	if (v > 32767) return 32767;
	return v;
}

static int ay_level(int volume) {
	volume &= 15;
	return (int)((MB_AY_LEVELS[volume] * MB_AY_AMPL + 0x8000u) / 0xFFFFu);
}

static void ifr_refresh(mb_sub_t *s) {
	s->ifr = (uint8_t)((s->ifr & 0x7Fu) |
		((s->ifr & s->ier & 0x7Fu) ? MB_IFR_IRQ : 0u));
}

static void ifr_clear(mb_sub_t *s, uint8_t bit) {
	s->ifr &= (uint8_t)~bit;
	ifr_refresh(s);
}

static void ay_synth_reset(mb_sub_t *s) {
	memset(s->tone_phase, 0, sizeof s->tone_phase);
	memset(s->tone_high, 0, sizeof s->tone_high);
	s->env_cycles = 0.0;
	s->env_tick = 0;
	s->env_internal_tick = 0;
	s->noise_tick = 0;
	s->noise_rng = 1;
	s->noise_toggle = 0;
	s->env_counter = 15;
	s->env_first = 1;
	s->env_rev = 0;
}

static void ay_reset(mb_sub_t *s) {
	memset(s->ay_regs, 0, sizeof s->ay_regs);
	s->ay_sel = 0;
	s->ay_valid = 0;
	ay_synth_reset(s);
}

static void sub_reset(mb_sub_t *s) {
	memset(s, 0, sizeof *s);
	/* AppleWin sets Timer 1's latch to $FFFF on reset: Mockingboard detection
	 * routines read it back and fail when it is 0 (AppleWin 6522.cpp Reset). */
	s->t1_ll = 0xFF;
	s->t1_lh = 0xFF;
	ay_synth_reset(s);
	/* reset leaves all enables/flags clear and both timers stopped */
}

static void card_reset(mb_card_t *c) {
	uint8_t slot = c->slot;
	memset(c, 0, sizeof *c);
	c->present = 1;
	c->slot = slot;
	sub_reset(&c->sub[0]);
	sub_reset(&c->sub[1]);
}

static uint16_t t1_period(const mb_sub_t *s) {
	uint16_t p = (uint16_t)s->ay_regs[0] |
		((uint16_t)(s->ay_regs[1] & 0x0F) << 8);
	return p ? p : 1;
}

static uint16_t t2_period(const mb_sub_t *s) {
	uint16_t p = (uint16_t)s->ay_regs[2] |
		((uint16_t)(s->ay_regs[3] & 0x0F) << 8);
	return p ? p : 1;
}

static uint16_t t3_period(const mb_sub_t *s) {
	uint16_t p = (uint16_t)s->ay_regs[4] |
		((uint16_t)(s->ay_regs[5] & 0x0F) << 8);
	return p ? p : 1;
}

static uint8_t ay_read_reg(const mb_sub_t *s, int reg) {
	uint8_t v;
	reg &= 15;
	v = s->ay_regs[reg];
	switch (reg) {
	case 1: case 3: case 5: case 13:
		v &= 0x0F;
		break;
	case 6: case 8: case 9: case 10:
		v &= 0x1F;
		break;
	case 7:                       /* AY-3-8913: no port B enable bits */
		v &= 0x3F;
		break;
	case 14:
		v = 14;               /* ports do not exist on an AY-3-8913 */
		break;
	case 15:
		v = 15;
		break;
	default:
		break;
	}
	return v;
}

static void ay_write_reg(mb_sub_t *s, int reg, uint8_t value) {
	reg &= 15;
	s->ay_regs[reg] = value;
	if (reg < 6) {
		int ch = reg >> 1;
		double half = 8.0 * (double)(reg < 2 ? t1_period(s) :
			reg < 4 ? t2_period(s) : t3_period(s));
		if (s->tone_phase[ch] >= half)
			s->tone_phase[ch] -= half * (double)(long)(s->tone_phase[ch] / half);
	} else if (reg == 6) {
		s->noise_tick = 0;
	} else if (reg == 13) {
		s->env_cycles = 0.0;
		s->env_tick = 0;
		s->env_internal_tick = 0;
		s->env_first = 1;
		s->env_rev = 0;
		s->env_counter = (value & 0x04) ? 0 : 15;
	}
}

/* The 6522's ORB low bits are the AY control bus (BC1, BDIR, /RESET):
 * bit 2 = 0 resets the PSG; with bit 2 = 1, bits 1:0 select INACTIVE (4),
 * READ (5), WRITE (6), LATCH (7). */
static void mb_handle_orb(mb_sub_t *s) {
	uint8_t orb = s->orb;
	if (!(orb & 0x04u)) {
		ay_reset(s);
		return;
	}
	switch (orb & 0x07u) {
	case 5:                       /* READ: drive the addressed AY register */
		if (s->ay_valid)
			s->ora = ay_read_reg(s, s->ay_sel);
		break;
	case 6:                       /* WRITE: data comes from ORA */
		if (s->ay_valid)
			ay_write_reg(s, s->ay_sel, s->ora);
		break;
	case 7:                       /* LATCH: ORA is the register number */
		if (s->ora <= 15) {
			s->ay_sel = s->ora;
			s->ay_valid = 1;
		} else {
			s->ay_valid = 0;
		}
		break;
	default:                      /* 4 = INACTIVE */
		break;
	}
}

/* ---------------------------------------------------------------- 6522 core */

static void timer1_advance(mb_sub_t *s, unsigned delta) {
	if (!s->t1_started || !delta) return;
	int32_t timer = ((int32_t)s->t1_ch << 8) | (int32_t)s->t1_cl;
	timer -= (int32_t)delta;
	if (timer < 0) {
		uint16_t wrapped = (uint16_t)timer;
		s->t1_cl = (uint8_t)(wrapped & 0xFF);
		s->t1_ch = (uint8_t)(wrapped >> 8);
		if (!s->t1_fired || (s->acr & MB_ACR_T1_CONT)) {
			s->ifr |= MB_IFR_T1;
			ifr_refresh(s);
			if (s->acr & MB_ACR_T1_CONT) {
				s->t1_cl = s->t1_ll;
				s->t1_ch = s->t1_lh;
				s->t1_fired = 0;
			} else {
				s->t1_fired = 1;
			}
		}
	} else {
		s->t1_cl = (uint8_t)(timer & 0xFF);
		s->t1_ch = (uint8_t)((timer >> 8) & 0xFF);
	}
}

static void timer2_advance(mb_sub_t *s, unsigned delta) {
	if (!s->t2_started || !delta) return;
	if (s->acr & MB_ACR_T2_PULSE) return;   /* pulse-counting mode */
	int32_t timer = ((int32_t)s->t2_ch << 8) | (int32_t)s->t2_cl;
	timer -= (int32_t)delta;
	if (timer < 0) {
		uint16_t wrapped = (uint16_t)timer;
		s->t2_cl = (uint8_t)(wrapped & 0xFF);
		s->t2_ch = (uint8_t)(wrapped >> 8);
		if (!s->t2_fired) {
			s->ifr |= MB_IFR_T2;
			ifr_refresh(s);
			s->t2_fired = 1;
		}
	} else {
		s->t2_cl = (uint8_t)(timer & 0xFF);
		s->t2_ch = (uint8_t)((timer >> 8) & 0xFF);
	}
}

static uint8_t mb_read_offset(mb_card_t *c, int offset) {
	mb_sub_t *s = &c->sub[(offset & 0x80) ? 1 : 0];
	uint8_t reg = (uint8_t)(offset & 0x0F);
	switch (reg) {
	case 0: return s->orb;
	case 1: return s->ora;
	case 2: return s->ddrb;
	case 3: return s->ddra;
	case 4: {
		uint8_t v = s->t1_cl;
		ifr_clear(s, MB_IFR_T1);
		return v;
	}
	case 5: return s->t1_ch;
	case 6: return s->t1_ll;
	case 7: return s->t1_lh;
	case 8: {
		uint8_t v = s->t2_cl;
		ifr_clear(s, MB_IFR_T2);
		return v;
	}
	case 9: return s->t2_ch;
	case 10: return s->shr;
	case 11: return s->acr;
	case 12: return s->pcr;
	case 13: return s->ifr;
	case 14: return (uint8_t)(0x80u | (s->ier & 0x7Fu));
	default: return 0;
	}
}

static void mb_write_offset(mb_card_t *c, int offset, uint8_t value) {
	mb_sub_t *s = &c->sub[(offset & 0x80) ? 1 : 0];
	uint8_t reg = (uint8_t)(offset & 0x0F);
	switch (reg) {
	case 0:
		s->orb = value;
		mb_handle_orb(s);
		break;
	case 1:
		s->ora = value;
		break;
	case 2:
		s->ddrb = value;
		break;
	case 3:
		s->ddra = value;
		break;
	case 4:                       /* T1CL: latch low; write also clears flag */
		s->t1_ll = value;
		ifr_clear(s, MB_IFR_T1);
		break;
	case 5:                       /* T1CH: latch high + start timer */
		s->t1_lh = value;
		s->t1_cl = s->t1_ll;
		s->t1_ch = s->t1_lh;
		s->t1_fired = 0;
		s->t1_started = 1;
		ifr_clear(s, MB_IFR_T1);
		break;
	case 6:                       /* T1LL: latch low; clears flag (Ultima V) */
		s->t1_ll = value;
		ifr_clear(s, MB_IFR_T1);
		break;
	case 7:                       /* T1LH: latch high */
		s->t1_lh = value;
		break;
	case 8:                       /* T2CL: latch low; clears T2 flag */
		s->t2_ll = value;
		ifr_clear(s, MB_IFR_T2);
		break;
	case 9:                       /* T2CH: load/start Timer 2 */
		s->t2_cl = s->t2_ll;
		s->t2_ch = value;
		s->t2_fired = 0;
		s->t2_started = 1;
		ifr_clear(s, MB_IFR_T2);
		break;
	case 10:
		s->shr = value;
		break;
	case 11:
		s->acr = value;
		break;
	case 12:
		s->pcr = value;
		break;
	case 13:                      /* IFR: write 1 bits to clear flags */
		s->ifr &= (uint8_t)~(value & 0x7Fu);
		ifr_refresh(s);
		break;
	case 14:                      /* IER: bit 7 = set/clear selected enables */
		if (value & 0x80u)
			s->ier |= (uint8_t)(value & 0x7Fu);
		else
			s->ier &= (uint8_t)~(value & 0x7Fu);
		ifr_refresh(s);
		break;
	default:
		break;
	}
}

static mb_card_t *card_for_slot(int slot) {
	for (int i = 0; i < g_card_count; i++)
		if (g_cards[i].present && g_cards[i].slot == slot)
			return &g_cards[i];
	return NULL;
}

static mb_card_t *card_for_address(uint16_t address) {
	for (int i = 0; i < g_card_count; i++) {
		mb_card_t *c = &g_cards[i];
		if (!c->present) continue;
		if ((address & 0xFF00u) == (uint16_t)(0xC000u + c->slot * 0x100u))
			return c;
		if ((address & 0xFFF0u) == (uint16_t)(0xC080u + c->slot * 0x10u))
			return c;
	}
	return NULL;
}

/* ------------------------------------------------------------- AY synthesis */

static void ay_advance_tone(mb_sub_t *s, double cycles) {
	for (int ch = 0; ch < 3; ch++) {
		double period = (double)(ch == 0 ? t1_period(s) :
			ch == 1 ? t2_period(s) : t3_period(s));
		double half = 8.0 * period;
		s->tone_phase[ch] += cycles;
		if (s->tone_phase[ch] >= half) {
			double n = s->tone_phase[ch] / half;
			unsigned long toggles = (unsigned long)n;
			if (toggles & 1UL) s->tone_high[ch] ^= 1;
			s->tone_phase[ch] -= (double)toggles * half;
		}
	}
}

static void ay_advance_noise(mb_sub_t *s) {
	uint32_t period = s->ay_regs[6] & 31u;
	if (!period) period = 1;
	s->noise_tick++;
	while (s->noise_tick >= period) {
		s->noise_tick -= period;
		if (((s->noise_rng & 1u) ^ ((s->noise_rng & 2u) ? 1u : 0u)) != 0)
			s->noise_toggle ^= 1;
		s->noise_rng |= ((s->noise_rng & 1u) ^ ((s->noise_rng & 4u) ? 1u : 0u))
			? 0x20000u : 0u;
		s->noise_rng >>= 1;
	}
}

static void ay_env_step(mb_sub_t *s) {
	uint8_t shape = (uint8_t)(s->ay_regs[13] & 0x0F);
	if (s->env_first || ((shape & 0x08u) && !(shape & 0x01u))) {
		if (s->env_rev)
			s->env_counter -= (shape & 0x04u) ? 1 : -1;
		else
			s->env_counter += (shape & 0x04u) ? 1 : -1;
		if (s->env_counter < 0) s->env_counter = 0;
		if (s->env_counter > 15) s->env_counter = 15;
	}
	s->env_internal_tick++;
	while (s->env_internal_tick >= 16u) {
		s->env_internal_tick -= 16u;
		if (!(shape & 0x08u)) {
			s->env_counter = 0;
		} else if (shape & 0x01u) {                 /* hold */
			if (s->env_first && (shape & 0x02u))
				s->env_counter = s->env_counter ? 0 : 15;
		} else {
			if (shape & 0x02u)
				s->env_rev = (uint8_t)!s->env_rev;
			else
				s->env_counter = (shape & 0x04u) ? 0 : 15;
		}
		s->env_first = 0;
	}
}

static void ay_advance_env(mb_sub_t *s) {
	uint32_t period = (uint32_t)s->ay_regs[11] |
		((uint32_t)s->ay_regs[12] << 8);
	if (!period) return;
	s->env_tick++;
	while (s->env_tick >= period) {
		s->env_tick -= period;
		ay_env_step(s);
	}
}

static void ay_advance(mb_sub_t *s, double cycles) {
	ay_advance_tone(s, cycles);
	s->env_cycles += cycles;
	while (s->env_cycles >= 16.0) {
		s->env_cycles -= 16.0;
		ay_advance_noise(s);
		ay_advance_env(s);
	}
}

static int ay_output(mb_sub_t *s) {
	uint8_t mixer = s->ay_regs[7];
	int env_lvl = ay_level(s->env_counter & 15);
	int sum = 0;
	for (int ch = 0; ch < 3; ch++) {
		uint8_t v = s->ay_regs[8 + ch];
		int lvl = (v & 0x10u) ? env_lvl : ay_level(v & 15);
		int val;
		int tone_on = !(mixer & (1u << ch));
		int noise_on = !(mixer & (8u << ch));
		if (tone_on)
			val = s->tone_high[ch] ? lvl : -lvl;
		else
			val = lvl;                 /* constant "1" carrier */
		if (noise_on && s->noise_toggle)
			val = 0;
		sum += val;
	}
	return sum;
}

/* --------------------------------------------------------- configuration API */

int mockingboard_init(int slot) {
	if (slot < 1 || slot > 7) return 0;
	if (card_for_slot(slot)) return 0;
	if (g_card_count >= MOCKINGBOARD_MAX_CARDS) return 0;
	mb_card_t *c = &g_cards[g_card_count++];
	memset(c, 0, sizeof *c);
	c->present = 1;
	c->slot = (uint8_t)slot;
	sub_reset(&c->sub[0]);
	sub_reset(&c->sub[1]);
	return 1;
}

int mockingboard_configure(const char *spec) {
	g_card_count = 0;
	memset(g_cards, 0, sizeof g_cards);
	if (!spec || !*spec) return 0;
	char buf[128];
	strncpy(buf, spec, sizeof buf - 1);
	buf[sizeof buf - 1] = '\0';
	char *p = buf;
	while (*p) {
		while (*p == ',' || *p == ' ' || *p == '\t') p++;
		if (!*p) break;
		char *end = p;
		while (*end && *end != ',' && *end != ' ' && *end != '\t') end++;
		char saved = *end;
		*end = '\0';
		int slot = atoi(p);
		if (slot >= 1 && slot <= 7)
			mockingboard_init(slot);
		*end = saved;
		p = saved ? end + 1 : end;
	}
	return g_card_count;
}

void mockingboard_reset(unsigned int ticks) {
	for (int i = 0; i < g_card_count; i++)
		if (g_cards[i].present)
			card_reset(&g_cards[i]);
	g_last_tick = ticks;
}

void mockingboard_resync(unsigned int ticks) {
	g_last_tick = ticks;
}

void mockingboard_advance(unsigned int cycles) {
	if (!cycles) return;
	for (int i = 0; i < g_card_count; i++) {
		mb_card_t *c = &g_cards[i];
		if (!c->present) continue;
		for (int sub = 0; sub < MOCKINGBOARD_MAX_SUBUNITS; sub++) {
			timer1_advance(&c->sub[sub], cycles);
			timer2_advance(&c->sub[sub], cycles);
		}
	}
}

void mockingboard_tick(unsigned int ticks) {
	unsigned int delta = ticks - g_last_tick;
	mockingboard_advance(delta);
	g_last_tick = ticks;
}

int mockingboard_irq(void) {
	for (int i = 0; i < g_card_count; i++)
		for (int sub = 0; sub < MOCKINGBOARD_MAX_SUBUNITS; sub++)
			if (g_cards[i].present && (g_cards[i].sub[sub].ifr & MB_IFR_IRQ))
				return 1;
	return 0;
}

int mockingboard_slot_count(void) { return g_card_count; }

int mockingboard_slot_at(int index) {
	if (index < 0 || index >= g_card_count) return 0;
	return g_cards[index].slot;
}

int mockingboard_has_slot(int slot) { return card_for_slot(slot) != NULL; }

int mockingboard_addr_owned(uint16_t address) {
	return card_for_address(address) != NULL;
}

uint8_t mockingboard_read_address(uint16_t address) {
	mb_card_t *c = card_for_address(address);
	if (!c) return 0xFF;
	int offset = ((address & 0xFF00u) ==
		(uint16_t)(0xC000u + c->slot * 0x100u)) ? (address & 0xFF) : (address & 0x0F);
	return mb_read_offset(c, offset);
}

void mockingboard_write_address(uint16_t address, uint8_t value) {
	mb_card_t *c = card_for_address(address);
	if (!c) return;
	int offset = ((address & 0xFF00u) ==
		(uint16_t)(0xC000u + c->slot * 0x100u)) ? (address & 0xFF) : (address & 0x0F);
	mb_write_offset(c, offset, value);
}

uint8_t mockingboard_read(int slot, int offset) {
	mb_card_t *c = card_for_slot(slot);
	if (!c) return 0xFF;
	return mb_read_offset(c, offset & 0xFF);
}

void mockingboard_write(int slot, int offset, uint8_t value) {
	mb_card_t *c = card_for_slot(slot);
	if (!c) return;
	mb_write_offset(c, offset & 0xFF, value);
}

void mockingboard_mix(int16_t *buf, int frames, double rate) {
	if (!buf || frames <= 0 || rate <= 0.0 || !g_card_count) return;
	double cycles_per_sample = MB_CPU_HZ / rate;
	for (int i = 0; i < frames; i++) {
		int left = 0, right = 0;
		for (int c = 0; c < g_card_count; c++) {
			mb_card_t *card = &g_cards[c];
			if (!card->present) continue;
			ay_advance(&card->sub[0], cycles_per_sample);
			ay_advance(&card->sub[1], cycles_per_sample);
			left += ay_output(&card->sub[0]);
			right += ay_output(&card->sub[1]);
		}
		buf[2 * i] = (int16_t)clamp16((int)buf[2 * i] + left);
		buf[2 * i + 1] = (int16_t)clamp16((int)buf[2 * i + 1] + right);
	}
}

/* --------------------------------------------------------------- snapshots */

long mockingboard_snapshot_tail_bytes(void) {
	return (long)sizeof MB_SNAP_MAGIC + (long)sizeof(mb_snapshot_t);
}

int mockingboard_save_snapshot(const char *path) {
	FILE *f = fopen(path, "ab");
	if (!f) return -1;
	mb_snapshot_t snap;
	memset(&snap, 0, sizeof snap);
	snap.count = (uint8_t)g_card_count;
	for (int i = 0; i < g_card_count; i++) {
		snap.slots[i] = g_cards[i].slot;
		snap.cards[i] = g_cards[i];
	}
	int ok = fwrite(MB_SNAP_MAGIC, 1, sizeof MB_SNAP_MAGIC, f) == sizeof MB_SNAP_MAGIC &&
		fwrite(&snap, 1, sizeof snap, f) == sizeof snap;
	int rc = fclose(f);
	return (ok && rc == 0) ? 0 : -1;
}

int mockingboard_load_snapshot_from(const char *path, long offset) {
	FILE *f = fopen(path, "rb");
	if (!f) return -1;
	if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return -1; }
	long size = ftell(f);
	if (size <= offset) {
		fclose(f);
		return 0;                       /* older R6S2 file without Mockingboard tail */
	}
	if (fseek(f, offset, SEEK_SET) != 0) { fclose(f); return -1; }
	uint8_t magic[sizeof MB_SNAP_MAGIC];
	if (fread(magic, 1, sizeof magic, f) != sizeof magic ||
	    memcmp(magic, MB_SNAP_MAGIC, sizeof magic) != 0) {
		fclose(f);
		return -1;
	}
	mb_snapshot_t snap;
	if (fread(&snap, 1, sizeof snap, f) != sizeof snap ||
	    snap.count > MOCKINGBOARD_MAX_CARDS) {
		fclose(f);
		return -1;
	}
	for (int i = 0; i < snap.count; i++) {
		if (snap.slots[i] < 1 || snap.slots[i] > 7 || !snap.cards[i].present) {
			fclose(f);
			return -1;
		}
	}
	fclose(f);
	g_card_count = snap.count;
	memset(g_cards, 0, sizeof g_cards);
	for (int i = 0; i < snap.count; i++) {
		g_cards[i] = snap.cards[i];
		g_cards[i].slot = snap.slots[i];
		g_cards[i].present = 1;
		for (int sub = 0; sub < MOCKINGBOARD_MAX_SUBUNITS; sub++)
			ifr_refresh(&g_cards[i].sub[sub]);
	}
	return 1;
}
