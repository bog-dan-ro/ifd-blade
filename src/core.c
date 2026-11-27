/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _POSIX_C_SOURCE 200809L
#include "bladesc.h"
#include "t1_internal.h"
#include <errno.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK 0x3c
#define IDENTITY 0x3f
#define CONTROL 0x19
#define UART 0x10
/* I2CDrive UEN40/CONV10/PE04/RESEND03; RST20 and TS08 are
 *command/learning bits, not a whole-byte configuration readback contract. */
#define UART_CONFIG_BITS 0x57
#define STATUS 0x12
#define IO 0x17
#define FIFO 0x16
#define FIFO_CONFIG 0x14
#define IRQ_CONTROL 0x11
/* ADR_ITStatus INTR_STATUS_WTOVF (findings/smartcard/stc_register_map.md).
 * Traces of 2026-11-27 show it latched: one STATUS read reports it (14/1c),
 * the next does not. */
#define STATUS_WTOVF 0x04
#define T1_WTX_COMMAND_LIMIT_MS 60000

struct run {
	struct bsc_reader *reader;
	struct bsc_options options;
	struct bsc_result *result;
	int64_t start, deadline, t1_wtx_limit;
	const char *phase;
	uint8_t saved_irq;
	int fifo_dirty, irq_dirty, transport_cleanup_error;
	uint8_t default_timers[14];
	int timers_dirty, pps_done;
	uint8_t saved_uart;
	int uart_dirty;
	struct bsc_t1_state t1;
};

struct bsc_reader {
	struct bsc_backend bus;
	pthread_mutex_t mutex;
	struct run live;
	struct bsc_result live_result;
	int active, pending;
};
static int cleanup(struct run *run);
static int finish_live(struct bsc_reader *reader);

int bsc_atr_parse(const uint8_t *bytes, size_t length, struct bsc_atr_info *info)
{
	struct bsc_atr_info parsed = {0};
	size_t position = 2;
	unsigned int y;
	uint8_t checksum = 0;

	if (!info || (!bytes && length)) return -EINVAL;
	memset(info, 0, sizeof(*info));
	if (length > BSC_ATR_MAX) return -EMSGSIZE;
	if (!length) return 0;
	if (bytes[0] != 0x3b && bytes[0] != 0x3f) return -EILSEQ;
	parsed.inverse = bytes[0] == 0x3f;
	if (length < 2) return 0;
	y = bytes[1] >> 4;
	while (y) {
		for (unsigned int bit = 1; bit <= 4; bit <<= 1) {
			if (!(y & bit)) continue;
			if (position >= BSC_ATR_MAX) return -EMSGSIZE;
			if (position >= length) return 0;
			++position;
		}
		if (y & 8) {
			uint8_t td;
			if (position >= BSC_ATR_MAX) return -EMSGSIZE;
			if (position >= length) return 0;
			td = bytes[position++];
			parsed.protocols |= (uint16_t)(1U << (td & 15));
			parsed.has_tck |= (td & 15) != 0;
			y = td >> 4;
		} else {
			y = 0;
		}
	}
	if (!parsed.protocols) parsed.protocols = 1;
	parsed.historical_offset = (uint8_t)position;
	parsed.historical_length = bytes[1] & 15;
	position += parsed.historical_length + (size_t)parsed.has_tck;
	if (position > BSC_ATR_MAX) return -EMSGSIZE;
	if (length < position) return 0;
	if (length != position) return -EILSEQ;
	if (parsed.has_tck) {
		for (size_t i = 1; i < position; ++i) checksum ^= bytes[i];
		if (checksum) return -EILSEQ;
	}
	*info = parsed;
	return 1;
}

/* ISO7816-3:2006 tables7/8; the STC even-cycle representation comes from
 *Solaris get_etu. The Java drive advertises a minimum31-cycle ETU: require32. */
static const unsigned int fi[16] = {372,372,558,744,1116,1488,1860,0,0,512,768,1024,1536,2048,0,0};
static const unsigned int di[16] = {0,1,2,4,8,16,32,64,12,20,0,0,0,0,0,0};
static int timing(struct bsc_t0_parameters *p, uint8_t ta1)
{
	unsigned int f = fi[ta1 >> 4], d = di[ta1 & 15];
	unsigned int af = fi[p->offered_ta1 >> 4], ad = di[p->offered_ta1 & 15];
	if (!f || !d || !af || !ad) return -EPROTONOSUPPORT;
	unsigned int etu = f / d;
	etu += etu & 1;
	if (etu < 32 || etu > 2048) return -EPROTONOSUPPORT;
	p->ta1 = ta1; p->etu = (uint16_t)etu;
	/* T=15 fixes the extra guard interval to indicated Fi/Di, independent of
	 *negotiated F/D. Round up; Solaris' two extra ETUs provide margin. */
	unsigned int extra = p->extra_guard == 255 ? 0 : p->extra_guard;
	if (p->global_t15) extra = (extra * af + ad * etu - 1) / (ad * etu);
	p->cgt = (uint16_t)(14 + extra);
	if (d == 64 && p->cgt < 16) p->cgt = 16;
	/* ISO10.2 uses indicated Fi, including when PPS selects a smaller F. */
	p->cwt = 960U * p->wi * af;
	return 0;
}
int bsc_t0_parameters(const uint8_t *atr, size_t length,
		      struct bsc_t0_parameters *parameters)
{
	struct bsc_atr_info info;
	struct bsc_t0_parameters p = {.ta1=0x11, .offered_ta1=0x11, .wi=10};
	size_t position = 2;
	unsigned int group = 1, y;
	int first = 1, rc;
	if (!parameters) return -EINVAL;
	memset(parameters,0,sizeof(*parameters));
	rc = bsc_atr_parse(atr,length,&info);
	if (rc != 1) return rc ? rc : -EILSEQ;
	if (!(info.protocols & 1)) return -EPROTONOSUPPORT;
	p.global_t15 = !!(info.protocols & 0x8000);
	y = atr[1] >> 4;
	while (y) {
		if (y & 1) {
			uint8_t ta = atr[position++];
			if (group == 1) p.offered_ta1 = ta;
			else if (group == 2) { p.ta2 = ta; p.specific_mode = 1; }
		}
		if (y & 2) ++position; /* Deprecated TB1/2; other protocols unused. */
		if (y & 4) {
			uint8_t tc = atr[position++];
			if (group == 1) p.extra_guard = tc;
			else if (group == 2) p.wi = tc;
		}
		if (!(y & 8)) break;
		uint8_t td = atr[position++];
		if (first && (td & 15) != 15) { p.default_protocol = td & 15; first = 0; }
		y = td >> 4; ++group;
	}
	if (!p.wi) return -EPROTONOSUPPORT;
	if (p.specific_mode) {
		/* Implicit vendor parameters cannot be recovered from the ATR. */
		if (p.ta2 & 0x7f) return -EPROTONOSUPPORT;
		p.default_protocol = 0;
	}
	rc = timing(&p,p.specific_mode ? p.offered_ta1 : 0x11);
	if (rc) return rc;
	/* Preserve the measured default372/12 path when no timing change needed. */
	if (!p.specific_mode && (!p.extra_guard || p.extra_guard == 255) && !p.default_protocol)
		p.cgt = 12;
	*parameters = p;
	return 0;
}

/* Faster T=1 on this reader (2026-11-27, findings/smartcard/t1_speed_2026-11-27.md).
 * Every byte crosses the 100kHz SMBus: one DATA write takes ~0.5ms, a
 * STATUS read about as long. At ETU<=T1_FAST_MIN_ETU a character (12 ETU,
 * 0.31ms at ETU94) leaves the UART before the next write can land, so a
 * block is written back to back with no ready poll after its first byte;
 * at slower ETUs the poll stays. ETU94 (Fi372/Di4) ran 60/60 clean, idle
 * and loaded; ETU46 failed 1 in 20; ETU32 always fails (CWT 0.38ms is less
 * than one write). So never pick a faster ETU than 94, and keep CWT at least
 * T1_FAST_MIN_CWT cycles (1ms at the measured 3.58MHz clock), twice a write. */
#define T1_FAST_MIN_ETU 94U
#define T1_FAST_MIN_CWT 3580U

static int timing_t1(struct bsc_t1_parameters *p, uint8_t ta1)
{
	unsigned int f=fi[ta1 >> 4], d=di[ta1 & 15];
	unsigned int af=fi[p->offered_ta1 >> 4], ad=di[p->offered_ta1 & 15];
	if (!f || !d || !af || !ad) return -EPROTONOSUPPORT;
	unsigned int etu=f/d; etu += etu & 1;
	if (etu < 32 || etu > 2048) return -EPROTONOSUPPORT;
	p->ta1=ta1; p->etu=(uint16_t)etu;
	unsigned int extra=p->extra_guard;
	if (p->global_t15 && extra != 255)
		extra=(extra*af+ad*etu-1)/(ad*etu);
	p->cgt=(uint16_t)(extra == 255 ? 11 : 12+extra);
	p->cwt=(11U+(1U << p->cwi))*etu;
	if (p->cwt < (uint32_t)p->cgt*etu) return -EPROTONOSUPPORT;
	p->bwt=11U*etu+(1U << p->bwi)*960U*372U;
	return 0;
}

uint8_t bsc_t1_fast_ta1(const struct bsc_t1_parameters *offered)
{
	uint8_t best = 0x11;
	unsigned int best_etu = 372;
	if (!offered || offered->specific_mode) return best;
	unsigned int af = fi[offered->offered_ta1 >> 4], ad = di[offered->offered_ta1 & 15];
	if (!af || !ad || offered->cwi > 15) return best;
	for (unsigned int fc = 1; fc < 16; ++fc) {
		for (unsigned int dc = 1; dc < 16; ++dc) {
			unsigned int f = fi[fc], d = di[dc];
			if (!f || !d || f < 372 || f > af || d > ad) continue;
			unsigned int etu = f / d; etu += etu & 1;
			if (etu < T1_FAST_MIN_ETU || etu >= best_etu) continue;
			if ((11U + (1U << offered->cwi)) * etu < T1_FAST_MIN_CWT) continue;
			struct bsc_t1_parameters p = *offered;
			uint8_t ta1 = (uint8_t)(fc << 4 | dc);
			if (timing_t1(&p, ta1)) continue;
			best = ta1; best_etu = etu;
		}
	}
	return best;
}
int bsc_t1_parameters(const uint8_t *atr, size_t length, struct bsc_t1_parameters *out)
{
	struct bsc_atr_info info;
	struct bsc_t1_parameters p={.ta1=0x11,.offered_ta1=0x11,.ifsc=32,.cwi=13,.bwi=4};
	size_t pos=2;
	unsigned int group=1, previous=0, y;
	int first=1, seen_a=0, seen_b=0, seen_c=0;
	if (!out) return -EINVAL;
	memset(out,0,sizeof(*out));
	int rc=bsc_atr_parse(atr,length,&info);
	if (rc != 1) return rc ? rc : -EILSEQ;
	if (!(info.protocols & 2)) return -EPROTONOSUPPORT;
	p.global_t15=!!(info.protocols & 0x8000);
	y=atr[1] >> 4;
	while (y) {
		if (y & 1) {
			uint8_t a=atr[pos++];
			if (group == 1) p.offered_ta1=a;
			else if (group == 2) { p.specific_mode=1; p.ta2=a; }
			else if (previous == 1 && !seen_a) { p.ifsc=a; seen_a=1; }
		}
		if (y & 2) {
			uint8_t b=atr[pos++];
			if (group > 2 && previous == 1 && !seen_b) {
				p.bwi=b >> 4; p.cwi=b & 15; seen_b=1;
			}
		}
		if (y & 4) {
			uint8_t c=atr[pos++];
			if (group == 1) p.extra_guard=c;
			else if (group > 2 && previous == 1 && !seen_c) {
				if (c & 0xfe) return -EPROTONOSUPPORT;
				p.crc=c & 1; seen_c=1;
			}
		}
		if (!(y & 8)) break;
		uint8_t td=atr[pos++]; previous=td & 15;
		if (first && previous != 15) { p.default_protocol=(uint8_t)previous; first=0; }
		y=td >> 4; ++group;
	}
	if (!p.ifsc || p.ifsc == 255 || p.bwi > 9) return -EPROTONOSUPPORT;
	if (p.specific_mode) {
		if ((p.ta2 & 0x7f) != 1) return -EPROTONOSUPPORT;
		p.default_protocol=1;
	}
	rc=timing_t1(&p,p.specific_mode ? p.offered_ta1 : 0x11);
	if (!rc) *out=p;
	return rc;
}

int bsc_reader_create(struct bsc_reader **out, const struct bsc_backend *bus)
{
	struct bsc_reader *reader;
	int rc;

	if (!out) return -EINVAL;
	*out = NULL;
	if (!bus || !bus->read || !bus->write || !bus->sleep_ms || !bus->now_ms)
		return -EINVAL;
	reader = calloc(1, sizeof(*reader));
	if (!reader) return -ENOMEM;
	reader->bus = *bus;
	rc = pthread_mutex_init(&reader->mutex, NULL);
	if (rc) { free(reader); return -rc; }
	*out = reader;
	return 0;
}

void bsc_reader_destroy(struct bsc_reader *reader)
{
	if (!reader) return;
	/* Caller must end explicitly to obtain cleanup diagnostics. */
	struct bsc_result result;
	(void)bsc_session_end(reader, NULL, &result);
	pthread_mutex_destroy(&reader->mutex);
	free(reader);
}

static int gate(struct run *run)
{
	int64_t now;
	if (run->options.cancelled && run->options.cancelled(run->options.cancel_context))
		return -ECANCELED;
	now = run->reader->bus.now_ms(run->reader->bus.context);
	if (now < 0) return (int)now;
	return now >= run->deadline ? -ETIMEDOUT : 0;
}

static void trace(struct run *run, char op, uint8_t reg, uint8_t value, int rc)
{
	int64_t now;
	if (!run->options.trace) return;
	now = run->reader->bus.now_ms(run->reader->bus.context);
	run->options.trace(run->options.trace_context, run->phase,
			   now < 0 ? -1 : now - run->start, op, reg, value, rc);
}

/* Cleanup uses these direct helpers; normal operation wraps them with gate. */
static int direct_read(struct run *run, uint8_t reg, uint8_t *value)
{
	struct bsc_backend *bus = &run->reader->bus;
	int rc;
	*value = 0;
	rc = bus->read(bus->context, reg, value);
	trace(run, 'R', reg, *value, rc);
	return rc;
}

static int direct_write(struct run *run, uint8_t reg, uint8_t value)
{
	struct bsc_backend *bus = &run->reader->bus;
	int rc = bus->write(bus->context, reg, value);
	trace(run, 'W', reg, value, rc);
	return rc;
}

static int read_reg(struct run *run, uint8_t reg, uint8_t *value)
{
	int rc = gate(run);
	if (!rc) rc = direct_read(run, reg, value);
	return rc ? rc : gate(run);
}

static int write_reg(struct run *run, uint8_t reg, uint8_t value)
{
	int rc = gate(run);
	if (!rc) rc = direct_write(run, reg, value);
	return rc ? rc : gate(run);
}

static int wait_ms(struct run *run, unsigned int ms)
{
	struct bsc_backend *bus = &run->reader->bus;
	int rc = gate(run);
	int64_t now;
	if (rc) return rc;
	now = bus->now_ms(bus->context);
	if (now < 0) return (int)now;
	if (run->deadline - now <= (int64_t)ms) return -ETIMEDOUT;
	rc = bus->sleep_ms(bus->context, ms);
	return rc ? rc : gate(run);
}

static int write_check(struct run *run, uint8_t reg, uint8_t value)
{
	uint8_t observed;
	int rc = write_reg(run, reg, value);
	if (!rc) rc = read_reg(run, reg, &observed);
	return rc ? rc : observed == value ? 0 : -EIO;
}

static int uart_configure(struct run *run, uint8_t value)
{
	uint8_t actual;
	int rc=write_reg(run,UART,value);
	if (!rc) rc=read_reg(run,UART,&actual);
	return rc ? rc : ((actual ^ value) & UART_CONFIG_BITS) ? -EIO : 0;
}

/* UART reset/convention bits may self-clear; record their readbacks without
 * imposing an unproven equality requirement on command bits. */
static int write_observe(struct run *run, uint8_t reg, uint8_t value)
{
	uint8_t observed;
	int rc = write_reg(run, reg, value);
	return rc ? rc : read_reg(run, reg, &observed);
}

/* Recovered Solaris accumulates these bytes without intermediate equality
 * checks. Live write80/read00 proved that a whole-byte readback contract is
 * unproven. Record differences; do not invent a device readback mask. */
static int control_observe(struct run *run, uint8_t value)
{
	uint8_t observed;
	int rc = write_reg(run, CONTROL, value);
	if (!rc) rc = read_reg(run, CONTROL, &observed);
	if (!rc && observed != value) ++run->result->control_readback_mismatches;
	return rc;
}

static int sample(struct run *run, struct bsc_presence *presence)
{
	int rc;
	memset(presence, 0, sizeof(*presence));
	rc = read_reg(run, CLOCK, &presence->clock);
	if (rc) return rc;
	if (presence->clock != 3) return -EAGAIN;
	rc = read_reg(run, IDENTITY, &presence->identity);
	if (rc) return rc;
	if (presence->identity != 0x40) return -ENODEV;
	rc = read_reg(run, STATUS, &presence->status);
	if (!rc) rc = read_reg(run, IO, &presence->io);
	if (rc) return rc;
	presence->moving = !!(presence->status & 1);
	presence->present = !!(presence->io & 1) && !presence->moving;
	return 0;
}

int bsc_presence_sample(struct bsc_reader *reader, struct bsc_presence *presence)
{
	struct run run = {.reader = reader, .phase = "presence"};
	int rc;
	if (!reader || !presence) return -EINVAL;
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) return -rc;
	run.start = reader->bus.now_ms(reader->bus.context);
	if (run.start < 0) rc = (int)run.start;
	else {
		run.deadline = run.start + 1000;
		rc = sample(&run, presence);
	}
	if (reader->active && (rc || !presence->present)) {
		reader->live_result.primary_error = rc ? rc : -ENOMEDIUM;
		int ended = finish_live(reader);
		if (!rc) rc = ended;
	}
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}

/* Solaris10 stcplus_clr, with failure propagation and a strict 256-byte cap. */
static int drain(struct run *run)
{
	uint8_t status, byte;
	int rc;
	for (unsigned int i = 0; i <= 256; ++i) {
		rc = read_reg(run, STATUS, &status);
		if (rc) return rc;
		if (!(status & 0x18)) return 0;
		if (i == 256) return -EOVERFLOW;
		rc = read_reg(run, FIFO, &byte);
		if (rc) return rc;
		++run->result->discarded;
	}
	return -EOVERFLOW;
}

static void remember(int *first, int rc)
{
	if (rc && !*first) *first = rc;
}

/* Bypass cancellation/deadline for a finite restoration attempt. Flags are
 * set before writes: an ioctl error does not prove that nothing happened. */
static int restore_transport(struct run *run)
{
	int first = 0, rc;
	if (run->irq_dirty) {
		rc = direct_write(run, IRQ_CONTROL, run->saved_irq);
		remember(&first, rc);
		if (!rc) run->irq_dirty = 0;
	}
	if (run->fifo_dirty) {
		rc = direct_write(run, FIFO_CONFIG, 1);
		remember(&first, rc);
		if (!rc) run->fifo_dirty = 0;
	}
	return first;
}

static int restore_timers(struct run *run)
{
	static const uint8_t order[] = {2,1,3,4,5,6,7,8,9,10,11,12,13,14};
	int first = 0, rc;
	uint8_t value;
	if (!run->timers_dirty) return 0;
	run->phase = "timer-restore";
	/* One pass of all writes even after a failure, then all readbacks. Never
	 *re-activate to recover a timer error; preserve primary/cleanup failures. */
	for (size_t i = 0; i < sizeof(order); ++i)
		remember(&first, direct_write(run, order[i], run->default_timers[order[i] - 1]));
	for (uint8_t reg = 1; reg <= 14; ++reg) {
		rc = direct_read(run, reg, &value);
		remember(&first, rc);
		if (!rc && value != run->default_timers[reg - 1]) remember(&first, -EIO);
	}
	if (!first) {
		run->timers_dirty = 0;
		run->result->timers_restored = 1;
	}
	return first;
}

static int cleanup(struct run *run)
{
	struct bsc_backend *bus = &run->reader->bus;
	struct bsc_result *result = run->result;
	uint8_t value, identity;
	int first = 0, rc;

	run->phase = "cleanup";
	remember(&first, run->transport_cleanup_error);
	remember(&first, restore_transport(run));
	if (!result->card_owned && !result->reader_clock_changed) return 0;
	/* Leave clock active: the previous live run proved inactive-clock readback
	 * cannot establish a zero control state. One recovery attempt, never reset. */
	rc = direct_read(run, CLOCK, &value);
	if (rc || value != 3) {
		remember(&first, rc);
		remember(&first, direct_write(run, CLOCK, 1));
		remember(&first, bus->sleep_ms(bus->context, 70));
		remember(&first, direct_write(run, CLOCK, 3));
		rc = direct_read(run, CLOCK, &value);
	}
	remember(&first, rc);
	if (!rc && value != 3) remember(&first, -EIO);
	rc = direct_read(run, IDENTITY, &identity);
	remember(&first, rc);
	if (!rc && identity != 0x40) remember(&first, -ENODEV);
	if (!result->card_owned) return first; /* Never shut down somebody else's card. */

	rc = direct_read(run, CONTROL, &value);
	remember(&first, rc);
	if (!rc) remember(&first, direct_write(run, CONTROL, value & (uint8_t)~0x20));
	/* Always attempt zero, even after failed read/reset-assertion operation. */
	remember(&first, direct_write(run, CONTROL, 0));
	rc = direct_read(run, CONTROL, &value);
	if (rc || value != 0) {
		remember(&first, rc ? rc : -EIO);
		/* One zero retry is cleanup only, never another activation. */
		remember(&first, direct_write(run, CONTROL, 0));
		rc = direct_read(run, CONTROL, &value);
	}
	remember(&first, rc);
	if (!rc && value != 0) remember(&first, -EIO);
	/* Restore communication timers only after asserting card reset/off. */
	remember(&first, restore_timers(run));
	if (run->uart_dirty) {
		int wr=direct_write(run,UART,run->saved_uart);
		uint8_t actual=0;
		int rd=direct_read(run,UART,&actual);
		remember(&first,wr); remember(&first,rd);
		if (!rd && ((actual ^ run->saved_uart) & UART_CONFIG_BITS)) remember(&first,-EIO);
		if (!wr && !rd && !((actual ^ run->saved_uart) & UART_CONFIG_BITS)) {
			run->uart_dirty=0; result->uart_restored=1;
		}
	}
	result->cleanup_verified = !first && !rc && value == 0;
	return first;
}

static int ensure_clock(struct run *run)
{
	struct bsc_result *result = run->result;
	uint8_t value;
	int rc;

	run->phase = "clock";
	rc = read_reg(run, CLOCK, &value);
	if (rc) return rc;
	if (value != 3) {
		result->reader_clock_changed = 1; /* Failed writes may have side effects. */
		rc = write_reg(run, CLOCK, 1);
		if (!rc) rc = wait_ms(run, 70);
		if (!rc) rc = write_check(run, CLOCK, 3);
		if (rc) return rc;
	}
	rc = read_reg(run, IDENTITY, &value);
	if (rc) return rc;
	if (value != 0x40) return -ENODEV;
	return 0;
}

/* stc_plus_powerup (Solaris9 stc_powerup step4, an attach/resume operation):
 * these are recovered writes, not invented timer fixes. They are also what
 * enables contact sense: on a powered-on Blade (2026-11-15) IOConfig0x17 read
 *00 with a card inserted until0x17<-2, then03. Unlike Solaris, every transfer
 * failure aborts. Do not enable movement interrupts with no kernel handler;
 * synchronous user-space polls status. Callers verify card control00 first. */
static int reader_setup(struct run *run)
{
	uint8_t value;
	int rc;
	run->phase = "reader-config";
	rc = write_reg(run, 0x1b, 1);
	if (!rc) rc = write_reg(run, 0x00, 5);
	if (!rc) rc = write_reg(run, 0x1c, 0xff);
	if (!rc) rc = write_reg(run, IO, 2);
	if (!rc) rc = read_reg(run, IO, &value);
	if (!rc) rc = write_reg(run, IO, value & (uint8_t)~0x40);
	return rc;
}

static int initialize(struct run *run)
{
	struct bsc_result *result = run->result;
	uint8_t value;
	int rc = ensure_clock(run);
	if (rc) return rc;
	rc = read_reg(run, CONTROL, &value);
	if (rc) return rc;
	if (value != 0) return -EBUSY;
	/* We verified off using active-clock access. Own cleanup before any config. */
	result->card_owned = 1;
	run->phase = "reader-config";
	/* Reader configuration itself can clear UEN. Capture before any writes,
	 *and restore only configuration bits, never reset/TS command bits. */
	rc = read_reg(run, UART, &value);
	if (rc) return rc;
	run->saved_uart = value & UART_CONFIG_BITS;
	/* Configuration writes may take effect even when the bus reports failure. */
	run->uart_dirty = 1;
	result->uart_changed = 1;
	rc = reader_setup(run);
	/* Capture default timer register readbacks; no PPS or speculative writes. */
	for (uint8_t reg = 1; !rc && reg <= 0x0e; ++reg) {
		rc = read_reg(run, reg, &value);
		if (!rc) run->default_timers[reg - 1] = value;
	}
	return rc;
}

static int activate(struct run *run)
{
	struct bsc_presence presence;
	uint8_t value;
	const uint8_t masks[] = {0x80, 0x41, 0x10, 0x20};
	int stable = 0, rc;

	run->phase = "presence";
	/* Consecutive settled contacts; at most ten samples, never spin forever. */
	for (unsigned int i = 0; i < 10; ++i) {
		rc = sample(run, &presence);
		if (rc) return rc;
		run->result->last_status = presence.status;
		run->result->last_io = presence.io;
		stable = presence.present ? stable + 1 : 0;
		if (stable == 2) break;
		if (i == 9) return -ENOMEDIUM;
		rc = wait_ms(run, 20);
		if (rc) return rc;
	}
	run->phase = "drain";
	rc = drain(run);
	if (rc) return rc;
	run->phase = "reset";
	/* stc_plus_init_sc: no speculative delays or voltage/timer selection.
	 * Readbacks add bus transactions to the recovered Solaris10 ordering. */
	rc = write_check(run, CONTROL, 0);
	if (!rc) rc = write_observe(run, UART, 0x20);
	if (!rc) rc = write_observe(run, UART, 0x4f);
	if (!rc) rc = read_reg(run, CONTROL, &value);
	if (rc) return rc;
	if (value != 0) return -EBUSY;
	for (size_t i = 0; i < sizeof(masks); ++i) {
		value |= masks[i];
		rc = control_observe(run, value);
		if (rc) return rc;
	}
	/* stcplus_rd_setup chooses RX FIFO before the first TS read. */
	return write_reg(run, 0x14, 1);
}

static int receive(struct run *run)
{
	struct bsc_result *result = run->result;
	struct bsc_backend *bus = &run->reader->bus;
	int64_t released = bus->now_ms(bus->context), deadline;
	int framed = 0, rc;
	uint8_t status, io, byte;
	if (released < 0) return (int)released;
	deadline = released + run->options.receive_timeout_ms;
	if (deadline < run->deadline) run->deadline = deadline;
	run->phase = "receive";
	for (;;) {
		rc = read_reg(run, STATUS, &status);
		if (!rc) rc = read_reg(run, IO, &io);
		if (rc) return rc;
		++result->polls;
		result->last_status = status;
		result->last_io = io;
		if ((status & 1) || !(io & 1)) return -ENOMEDIUM;
		/* Solaris9 stc_rcv_byte: reject parity/receive faults when data ready. */
		if (status & 0x10) {
			if (status & 0x62) return -EIO;
			if (framed) return -EILSEQ;
			if (result->atr_length == BSC_ATR_MAX) return -EMSGSIZE;
			rc = read_reg(run, FIFO, &byte);
			if (rc) return rc;
			result->atr[result->atr_length++] = byte;
			/* UART4f TS autolearn handles subsequent byte convention in hardware.
			 *Solaris9 SpecificATR.conv_Mgr normalizes only the raw TS03. */
			if (result->atr_length == 1 && byte == 3) result->atr[0] = 0x3f;
			framed = bsc_atr_parse(result->atr, result->atr_length, &result->atr_info);
			if (framed < 0) return framed;
		} else if (framed) {
			/* Finish only after a quiet poll, catching already queued extra data. */
			return 0;
		}
		/* Waiting only on empty FIFO avoids introducing a sleep between bytes. */
		if (!(status & 0x10)) {
			rc = wait_ms(run, 2);
			if (rc) return rc;
		}
	}
}

static int negotiate_pps(struct run *run, uint8_t ta1);
static int program_timers(struct run *run, const struct bsc_t0_parameters *p)
{
	static const uint8_t order[] = {2,1,3,4,5,6,7,8,9,10,11,12,13,14};
	uint8_t timers[14];
	memcpy(timers,run->default_timers,sizeof(timers));
	timers[0] = (uint8_t)(p->etu >> 8); timers[1] = (uint8_t)p->etu;
	timers[2] = (uint8_t)(p->cgt >> 8); timers[3] = (uint8_t)p->cgt;
	for (unsigned int i=0; i<4; ++i) {
		timers[4+i] = (uint8_t)(p->cwt >> (24-i*8));
		timers[10+i] = timers[4+i];
	}
	run->timers_dirty = 1; run->result->timers_changed = 1;
	run->phase = "t0-timers";
	for (size_t i=0; i<sizeof(order); ++i) {
		int rc = write_check(run,order[i],timers[order[i]-1]);
		if (rc) return rc;
	}
	return 0;
}
static int program_t1(struct run *run)
{
	const struct bsc_t1_parameters *p=&run->result->t1;
	static const uint8_t order[]={2,1,3,4,5,6,7,8,9,10,11,12,13,14};
	uint8_t packet[14], uart;
	packet[0]=(uint8_t)(p->etu >> 8); packet[1]=(uint8_t)p->etu;
	packet[2]=(uint8_t)(p->cgt >> 8); packet[3]=(uint8_t)p->cgt;
	packet[8]=0; packet[9]=22;
	for (unsigned int i=0; i<4; ++i) {
		packet[4+i]=(uint8_t)(p->cwt >> (24-i*8));
		packet[10+i]=(uint8_t)(p->bwt >> (24-i*8));
	}
	run->timers_dirty=1; run->result->timers_changed=1;
	run->phase="t1-timers";
	int rc=0;
	for (size_t i=0; !rc && i<sizeof(order); ++i)
		rc=write_check(run,order[i],packet[order[i]-1]);
	if (!rc) rc=read_reg(run,UART,&uart);
	if (!rc) {
		/* I2CDrive UART_CONTROL_RESEND=3; ISO11.2 forbids automatic
		 *character repetition in T=1. Keep parity/convention/UEN. */
		rc=uart_configure(run,uart & (uint8_t)~3);
	}
	return rc;
}
static int probe_parameters(struct run *run)
{
	unsigned int protocol=run->options.protocol;
	if (protocol == BSC_PROTOCOL_AUTO) {
		struct bsc_t1_parameters specific;
		int valid=bsc_t1_parameters(run->result->atr,run->result->atr_length,&specific);
		protocol=(!valid && specific.specific_mode) || !(run->result->atr_info.protocols & 1) ? 1 : 0;
	}
	run->result->protocol=protocol;
	if (memcmp(run->default_timers,(uint8_t[]){1,0x74,0,12},4)) return -EPROTONOSUPPORT;
	if (protocol == 1) {
		int rc=bsc_t1_parameters(run->result->atr,run->result->atr_length,&run->result->t1);
		if (rc) return rc;
		bsc_t1_init(&run->t1,&run->result->t1);
		return run->result->t1.default_protocol == 1 ? program_t1(run) : 0;
	}
	struct bsc_t0_parameters *p=&run->result->t0;
	int rc=bsc_t0_parameters(run->result->atr,run->result->atr_length,p);
	if (rc) return rc;
	if (p->specific_mode || p->cgt != 12 || p->wi != 10 || p->offered_ta1 >> 4 != 1)
		return program_timers(run,p);
	return 0;
}

static int command_status(struct run *run, uint8_t *status)
{
	uint8_t io;
	int rc = read_reg(run, STATUS, status);
	if (!rc) rc = read_reg(run, IO, &io);
	if (rc) return rc;
	++run->result->polls;
	run->result->last_status = *status;
	run->result->last_io = io;
	return (*status & 1) || !(io & 1) ? -ENOMEDIUM : 0;
}

/* stcplus_wr_bytes (00101388): TX select, IRQ bit8, ready8, DATA, restore RX.
 * Do not copy its unchecked FIFO drain, index-before-write or lost failures.
 * No drain here: a procedure/status byte queued by the card must be retained. */
static int send_bytes(struct run *run, const uint8_t *bytes, size_t length)
{
	uint8_t status;
	int rc = read_reg(run, IRQ_CONTROL, &run->saved_irq), restored;
	if (rc) return rc;
	run->fifo_dirty = 1;
	rc = write_reg(run, FIFO_CONFIG, 0);
	if (!rc) {
		run->irq_dirty = 1;
		rc = write_reg(run, IRQ_CONTROL, run->saved_irq | 8);
	}
	/* See T1_FAST_MIN_ETU: no ready poll, and no mid-block contact check
	 *(its two reads take ~2ms, past CWT); receive checks contacts next. */
	const int t1 = run->result->protocol == BSC_PROTOCOL_T1;
	const int back_to_back = t1 && run->result->t1.etu && run->result->t1.etu <= T1_FAST_MIN_ETU;
	/* A T=1 character normally frees the transmitter within one character
	 *time (1.25ms at ETU372); four characters plus 10ms of SMBus slack. */
	const int64_t tre_limit_ms = t1 ? (int64_t)((48U*run->result->t1.etu+3579)/3580+10) : 0;
	for (size_t i = 0; !rc && i < length; ++i) {
		unsigned int polls = 0;
		int64_t busy_since = -1;
		if (back_to_back && i) goto write_byte;
		for (;;) {
			if (t1) {
				/* Sampled before STATUS: a not-ready answer that began this
				 *long after the first one is a real stall, even if this
				 *thread was preempted between the clock and the read. */
				const int64_t sampled = run->reader->bus.now_ms(run->reader->bus.context);
				if (sampled < 0) { rc = (int)sampled; break; }
				/* Check contacts at the start and every16 bytes/polls. Status
				 *movement still fails immediately; RX checks contacts too.
				 *Avoid two extra SMBus transfers on every TX-ready sample. */
				if (!(i % 16) && !polls) rc = command_status(run, &status);
				else if (polls && !(polls % 16)) rc = command_status(run, &status);
				else {
					rc = read_reg(run, STATUS, &status);
					if (!rc) {
						++run->result->polls;
						run->result->last_status = status;
						if (status & 1) rc = -ENOMEDIUM;
					}
				}
				++polls;
				/* WTOVF inside a block: the line stayed idle for a whole
				 *character waiting time after one of its characters (a
				 *host stall across an SMBus transfer, measured 13-17ms on
				 *2026-11-27). The card has dropped the block and answers
				 *it; writing on would collide with that answer and the
				 *transmitter never frees again. Stop and receive instead.
				 *Before the first character, a gap is only block guard. */
				if (!rc && i && (status & STATUS_WTOVF)) rc = -ECOMM;
				if (!rc && !(status & 8)) {
					if (busy_since < 0) busy_since = sampled;
					else if (sampled-busy_since >= tre_limit_ms) rc = -ECOMM;
				}
			} else rc = command_status(run, &status);
			if (rc || (status & 8)) break;
			/* A 2ms sleep after a not-ready sample produced 6ms DATA
			 * gaps on the T=1 CWI5 card. Each checked SMBus sample already
			 * takes time; keep polling under the existing deadline/cancel
			 * gates instead of adding a delay within a T=1 block. */
			if (t1) continue;
			rc = wait_ms(run, 2);
			if (rc) break;
		}
		if (rc) break;
write_byte:
		rc = gate(run);
		if (!rc) {
			rc = direct_write(run, FIFO, bytes[i]);
			if (!rc) ++run->result->tx_bytes;
		}
		if (!rc) rc = gate(run);
	}
	run->phase = "tx-restore";
	restored = restore_transport(run);
	remember(&run->transport_cleanup_error, restored);
	return rc ? rc : restored;
}

static int receive_byte(struct run *run, uint8_t *byte)
{
	uint8_t status;
	int rc;
	for (;;) {
		rc = command_status(run, &status);
		if (rc) return rc;
		if (status & 0x10) {
			if (status & 0x62) return -EIO;
			return read_reg(run, FIFO, byte);
		}
		rc = wait_ms(run, 2);
		if (rc) return rc;
	}
}

static int pps_request_valid(struct run *run, uint8_t ta1)
{
	int t1=run->result->protocol == 1;
	uint8_t offered=t1 ? run->result->t1.offered_ta1 : run->result->t0.offered_ta1;
	int specific=t1 ? run->result->t1.specific_mode : run->result->t0.specific_mode;
	if (specific || run->pps_done || run->result->commands_completed) return -EOPNOTSUPP;
	if (!ta1) return 0; /* Protocol-only PPS, no PPS1. */
	if (!fi[ta1 >> 4] || !di[ta1 & 15] || fi[ta1 >> 4] < 372 ||
	    fi[ta1 >> 4] > fi[offered >> 4] || di[ta1 & 15] > di[offered & 15]) return -EPROTONOSUPPORT;
	if (t1) { struct bsc_t1_parameters p=run->result->t1; return timing_t1(&p,ta1); }
	struct bsc_t0_parameters p=run->result->t0;
	return timing(&p,ta1);
}
static int negotiate_pps(struct run *run, uint8_t ta1)
{
	uint8_t protocol=(uint8_t)run->result->protocol;
	uint8_t request[]={0xff,(uint8_t)(protocol | (ta1 ? 0x10 : 0)),ta1,0};
	uint8_t reply[4], checksum=0, uart;
	size_t requested=ta1 ? 4 : 3;
	for (size_t i=0; i<requested-1; ++i) checksum ^= request[i];
	request[requested-1]=checksum;
	int rc=pps_request_valid(run,ta1);
	if (rc) return rc;
	struct bsc_t0_parameters initial=run->result->t0;
	initial.etu=372; initial.cgt=initial.cgt ? initial.cgt : 12; initial.cwt=372U*9600U;
	if (protocol) initial.cgt=run->result->t1.extra_guard == 255 ? 12 : (uint16_t)(12+run->result->t1.extra_guard);
	rc=program_timers(run,&initial);
	/* PPS uses the character error/repetition mechanism, before T=1 starts. */
	if (!rc && run->uart_dirty) {
		rc=read_reg(run,UART,&uart);
		if (!rc) rc=uart_configure(run,uart | 3);
	}
	run->phase="pps-request";
	if (!rc) rc=send_bytes(run,request,requested);
	run->phase="pps-response";
	if (!rc) rc=receive_byte(run,&reply[0]);
	if (!rc) rc=receive_byte(run,&reply[1]);
	if (!rc && (reply[0] != 0xff || (reply[1] != protocol && reply[1] != request[1]))) rc=-EPROTO;
	size_t n=!rc && (reply[1] & 0x10) ? 4 : 3;
	for (size_t i=2; !rc && i<n; ++i) rc=receive_byte(run,&reply[i]);
	checksum=0;
	if (!rc) {
		for (size_t i=0; i<n; ++i) checksum ^= reply[i];
		if (checksum || (n == 4 && reply[2] != ta1)) rc=-EPROTO;
	}
	uint8_t status;
	if (!rc) rc=wait_ms(run,2);
	if (!rc) rc=command_status(run,&status);
	if (!rc && (status & 0x10)) rc=-EPROTO;
	if (!rc && protocol) {
		rc=timing_t1(&run->result->t1,n == 4 ? ta1 : 0x11);
		if (!rc) rc=program_t1(run);
		if (!rc) run->result->t1.default_protocol=1;
	} else if (!rc) {
		rc=timing(&run->result->t0,n == 4 ? ta1 : 0x11);
		if (!rc) rc=program_timers(run,&run->result->t0);
		if (!rc) run->result->t0.default_protocol=0;
	}
	if (!rc) run->pps_done=1;
	return rc;
}

struct apdu_shape {
	uint8_t header[5];
	const uint8_t *data;
	size_t out_length, in_length;
	int case4, extended;
};

static int shape_protocol(const struct bsc_command *command, struct apdu_shape *shape, int t1)
{
	if (!command) return -EINVAL;
	const uint8_t *bytes = command->bytes;
	size_t length = command->length;
	memset(shape,0,sizeof(*shape));
	if (!bytes || length < 4 || length > BSC_APDU_MAX ||
	    (command->flags & ~(BSC_GET_RESPONSE | BSC_CORRECT_LE))) return -EINVAL;
	if (t1 && command->flags) return -EOPNOTSUPP;
	if (!t1 && (bytes[0] == 0xff || (bytes[1] & 0xf0) == 0x60 || (bytes[1] & 0xf0) == 0x90))
		return -EPROTONOSUPPORT;
	memcpy(shape->header,bytes,4);
	if (length == 4) return 0;
	if (length == 5) {
		shape->header[4] = bytes[4];
		shape->in_length = bytes[4] ? bytes[4] : 256;
		return 0;
	}
	if (bytes[4]) {
		shape->out_length = bytes[4]; shape->data = bytes+5;
		shape->header[4] = bytes[4];
		if (length == 5 + shape->out_length) return 0;
		if (length != 6 + shape->out_length) return -EINVAL;
		shape->in_length = bytes[length-1] ? bytes[length-1] : 256;
		shape->case4 = 1;
		return t1 || (command->flags & BSC_GET_RESPONSE) ? 0 : -EOPNOTSUPP;
	}
	if (length < 7) return -EINVAL;
	shape->extended = 1;
	size_t size = (size_t)bytes[5]*256 + bytes[6];
	if (length == 7) {
		shape->in_length = size ? size : 65536;
		shape->header[4] = shape->in_length >= 256 ? 0 : (uint8_t)shape->in_length;
		return 0;
	}
	if (!size) return -EINVAL; /* Extended Lc is never zero. */
	shape->out_length = size; shape->data = bytes+7;
	shape->header[4] = (uint8_t)size;
	if (length == 7+size) return 0;
	if (length != 9+size) return -EINVAL;
	shape->case4 = 1;
	size = (size_t)bytes[length-2]*256 + bytes[length-1];
	shape->in_length = size ? size : 65536;
	return 0;
}
int bsc_response_bound(const struct bsc_command *command, size_t *capacity)
{
	struct apdu_shape shape;
	if (!capacity) return -EINVAL;
	*capacity = 0;
	int rc = shape_protocol(command,&shape,0);
	if (rc) return rc;
	*capacity = shape.in_length;
	if (!shape.extended && shape.in_length && (command->flags & BSC_CORRECT_LE)) *capacity = 256;
	return 0;
}

int bsc_response_bound_t1(const struct bsc_command *command, size_t *capacity)
{
	struct apdu_shape shape;
	if (!capacity) return -EINVAL;
	*capacity=0;
	int rc=shape_protocol(command,&shape,1);
	if (!rc) *capacity=shape.in_length;
	return rc;
}
static int t1_send(void *context, const uint8_t *p, size_t n)
{
	struct run *run=context;
	run->phase="t1-send";
	/* >=BGT22ETU at the observed register clock. Host SMBus latency makes
	 *this conservative; hardware still enforces CGT/BGT between characters. */
	unsigned int ms=(22U*run->result->t1.etu+3579)/3580;
	int rc=wait_ms(run,ms);
	return rc ? rc : send_bytes(run,p,n);
}
static int t1_quiet(void *context)
{
	struct run *run=context;
	uint32_t cycles=run->result->t1.cwt;
	if (cycles < 22U*run->result->t1.etu) cycles=22U*run->result->t1.etu;
	unsigned int ms=(cycles+3579)/3580+1;
	int64_t empty=-1;
	run->phase="t1-quiet";
	for (;;) {
		uint8_t status, byte;
		int rc=command_status(run,&status);
		if (rc) return rc;
		int64_t now=run->reader->bus.now_ms(run->reader->bus.context);
		if (now < 0) return (int)now;
		if (status & 0x10) {
			rc=read_reg(run,FIFO,&byte);
			if (rc) return rc;
			++run->result->discarded; empty=-1;
		} else {
			if (empty < 0) empty=now;
			if (now-empty >= ms) return 0;
			rc=wait_ms(run,2);
			if (rc) return rc;
		}
	}
}
static int t1_receive(void *context, uint8_t *frame, size_t *length, unsigned int mult)
{
	struct run *run=context;
	uint64_t cycles=(uint64_t)run->result->t1.bwt*mult;
	if (!mult || cycles > UINT32_MAX) return -EOVERFLOW;
	run->phase="t1-bwt";
	/* The protocol layer grants separate, bounded command time after a
	 * validated WTX; this register still sets only the next block's BWT. */
	int rc=0;
	for (unsigned int i=0; !rc && i<4; ++i)
		rc=write_check(run,(uint8_t)(11+i),(uint8_t)(cycles >> (24-i*8)));
	if (rc) return rc;
	int64_t now=run->reader->bus.now_ms(run->reader->bus.context);
	if (now < 0) return (int)now;
	int64_t until=now+(int64_t)((cycles+3579)/3580);
	size_t cap=*length, received=0, wanted=3;
	int bad=0;
	run->phase="t1-receive";
	while (received < wanted) {
		uint8_t status;
		rc=command_status(run,&status);
		if (rc) return rc;
		if (status & 0x10) {
			/* Consume parity-faulted characters, then reject the whole block. */
			if (status & 0x62) bad=1;
			if (received >= cap) return -EMSGSIZE;
			rc=read_reg(run,FIFO,&frame[received++]);
			if (rc) return rc;
			if (received == 3) wanted=3U+frame[2]+(run->t1.crc ? 2 : 1);
			now=run->reader->bus.now_ms(run->reader->bus.context);
			if (now < 0) return (int)now;
			until=now+((uint64_t)run->result->t1.cwt+3579)/3580;
		} else {
			now=run->reader->bus.now_ms(run->reader->bus.context);
			if (now < 0) return (int)now;
			if (now >= until) {
				if (!received) return -ETIME;
				rc=t1_quiet(run);
				return rc ? rc : -EILSEQ;
			}
			rc=wait_ms(run,2);
			if (rc) return rc;
		}
	}
	*length=received;
	return bad ? -EBADMSG : 0;
}
static int t1_wtx(void *context, unsigned int mult)
{
	struct run *run=context;
	/* A validated card request earns one extended BWT of command time. The
	 * cap bounds repeated WTX requests and applies to all backend I/O. */
	uint64_t cycles=(uint64_t)run->result->t1.bwt*mult;
	int64_t credit=(int64_t)((cycles+3579)/3580);
	if (!credit) return -EINVAL;
	if (run->deadline >= run->t1_wtx_limit) return 0;
	if (credit > run->t1_wtx_limit-run->deadline)
		run->deadline=run->t1_wtx_limit;
	else run->deadline+=credit;
	return 0;
}
static struct bsc_t1_link t1_link(struct run *run)
{
	return (struct bsc_t1_link){run,t1_send,t1_receive,t1_quiet,t1_wtx};
}
static void t1_diagnostics(struct run *run)
{
	run->result->t1_blocks=run->t1.blocks; run->result->t1_retries=run->t1.retries;
	run->result->t1_resyncs=run->t1.resyncs; run->result->t1_wtx=run->t1.wtx;
}
static int exchange_t1(struct run *run, const struct bsc_command *command, struct bsc_response *response)
{
	struct apdu_shape shape;
	int rc=shape_protocol(command,&shape,1);
	if (rc) return response->error=rc;
	int64_t now=run->reader->bus.now_ms(run->reader->bus.context);
	if (now < 0) return response->error=(int)now;
	run->deadline=now+run->options.receive_timeout_ms;
	run->t1_wtx_limit=now+(run->options.receive_timeout_ms > T1_WTX_COMMAND_LIMIT_MS ?
		run->options.receive_timeout_ms : T1_WTX_COMMAND_LIMIT_MS);
	unsigned int tx=run->result->tx_bytes;
	if (run->result->t1.default_protocol != 1 && !run->pps_done) rc=negotiate_pps(run,0);
	struct bsc_t1_link link=t1_link(run);
	if (!rc) rc=bsc_t1_exchange(&run->t1,&link,command,response);
	response->tx_bytes=run->result->tx_bytes-tx;
	response->error=rc;
	run->result->sw1=response->sw1; run->result->sw2=response->sw2;
	run->result->status_valid=response->status_valid;
	t1_diagnostics(run);
	return rc;
}

static int tpdu(struct run *run, const struct apdu_shape *shape,
		struct bsc_response *response, size_t expected, size_t limit, unsigned int procedure_limit, int *out_complete)
{
	size_t sent = 0, received = 0;
	uint8_t byte, ins = shape->header[1];
	int rc;
	*out_complete = !shape->out_length;
	response->status_valid = 0;
	run->phase = "t0-header";
	rc = send_bytes(run, shape->header, 5);
	if (rc) return rc;
	/* Le256 with single-byte ACKs requires257 procedures including SW1. */
	for (unsigned int procedures = 0; procedures < 512 && response->procedure_bytes < procedure_limit; ++procedures) {
		run->phase = "t0-procedure";
		rc = receive_byte(run, &byte);
		if (rc) return rc;
		++response->procedure_bytes;
		++run->result->procedure_bytes;
		if (byte == 0x60) continue;
		if ((byte & 0xf0) == 0x60 || (byte & 0xf0) == 0x90) {
			response->sw1 = byte;
			run->phase = "t0-sw2";
			rc = receive_byte(run, &response->sw2);
			if (!rc) response->status_valid = 1;
			*out_complete = sent == shape->out_length;
			return rc;
		}
		if (byte != ins && byte != (uint8_t)(ins ^ 0xff)) return -EPROTO;
		if (sent < shape->out_length) {
			size_t length = byte == ins ? shape->out_length - sent : 1;
			run->phase = "t0-data";
			rc = send_bytes(run, shape->data + sent, length);
			if (rc) return rc;
			sent += length;
		} else if (received < expected) {
			size_t length = byte == ins ? expected - received : 1;
			run->phase = "t0-response";
			for (size_t i = 0; i < length; ++i) {
				rc = receive_byte(run, &byte);
				if (rc) return rc;
				if (response->length < limit) response->bytes[response->length++] = byte;
				++received;
			}
		} /* An ACK with no remaining data requests no transfer (ISO10.3.3). */
	}
	return -EOVERFLOW;
}

static int exchange_command(struct run *run, const struct bsc_command *command,
			    struct bsc_response *response)
{
	if (run->result->protocol == 1) return exchange_t1(run,command,response);
	struct apdu_shape shape;
	unsigned int tx_before = run->result->tx_bytes;
	int out_complete = 0, corrected = 0, rc = shape_protocol(command,&shape,0);
	if (rc) { response->error = rc; return rc; }
	int64_t now = run->reader->bus.now_ms(run->reader->bus.context);
	if (now < 0) { response->error = (int)now; return (int)now; }
	run->deadline = now + run->options.receive_timeout_ms;
	if (run->result->t0.default_protocol && !run->pps_done) {
		rc = negotiate_pps(run,0x11);
		if (rc) { response->error = rc; return rc; }
	}
	size_t target = shape.in_length, before = 0;
	int extended = shape.extended, case4 = shape.case4;
	unsigned int maximum = extended ? 1024 : 8, procedures = extended ? 262144 : 1024;
	unsigned int flags = command->flags | (extended ? BSC_GET_RESPONSE | BSC_CORRECT_LE : 0);
	if (di[run->result->t0.ta1 & 15] == 64) rc = wait_ms(run,2);
	if (!rc && shape.out_length > 255) {
		/* ISO12.2.7: encapsulate the complete extended APDU, including its
		 *header/Lc/Le, in interindustry ENVELOPE(00 c2 00 00) fragments.
		 *A zero-length final ENVELOPE explicitly terminates the data string. */
		for (size_t offset=0; !rc; ) {
			size_t n = command->length-offset;
			if (n > 255) n = 255;
			struct apdu_shape envelope = {.header={0,0xc2,0,0,(uint8_t)n},
				.data=command->bytes+offset, .out_length=n};
			rc = tpdu(run,&envelope,response,0,target,procedures,&out_complete);
			if (rc || !n || response->sw1 != 0x90 || response->sw2 || !out_complete) {
				if (n && offset+n < command->length) flags = 0;
				break;
			}
			offset += n;
			++response->followups;
		}
		/* An early envelope error is terminal; never GET RESPONSE for it. */
		if (!rc && !out_complete) flags = 0;
		shape = (struct apdu_shape){0}; /* Never replay encapsulated data. */
	} else if (!rc) {
		size_t expected = case4 ? 0 : target;
		if (expected > 256) expected = 256;
		rc = tpdu(run,&shape,response,expected,target ? target : BSC_RESPONSE_MAX,procedures,&out_complete);
	}
	while (!rc) {
		int need_response = out_complete && (flags & BSC_GET_RESPONSE) && target > response->length &&
			(response->sw1 == 0x61 || (case4 && response->sw1 == 0x90 && !response->sw2));
		int need_length = (flags & BSC_CORRECT_LE) && !corrected && !shape.out_length &&
			response->length == before && response->sw1 == 0x6c && shape.in_length;
		if (!need_response && !need_length) break;
		if (response->followups >= maximum) { rc = -EOVERFLOW; break; }
		if (need_length) {
			shape.header[4] = response->sw2;
			shape.in_length = response->sw2 ? response->sw2 : 256;
			if (!extended && !before) target = shape.in_length;
			corrected = 1;
		} else {
			size_t remaining = target-response->length;
			size_t offered = response->sw1 == 0x61 && response->sw2 ? response->sw2 : 256;
			if (remaining > offered) remaining = offered;
			shape = (struct apdu_shape){.header={command->bytes[0],0xc0,0,0,(uint8_t)remaining},
				.in_length=remaining};
			corrected = 0; case4 = 0;
			before = response->length;
		}
		++response->followups;
		if (di[run->result->t0.ta1 & 15] == 64) rc = wait_ms(run,2);
		if (!rc) rc = tpdu(run,&shape,response,shape.in_length,target,procedures,&out_complete);
	}
	response->tx_bytes = run->result->tx_bytes-tx_before;
	response->error = rc;
	run->result->sw1 = response->sw1; run->result->sw2 = response->sw2;
	run->result->status_valid = response->status_valid;
	return rc;
}

static int session(struct bsc_reader *reader, const struct bsc_options *options,
		   struct bsc_result *result, const struct bsc_command *commands,
		   size_t count, struct bsc_response *responses)
{
	struct run run = {.reader = reader, .result = result, .phase = "start"};
	int rc;
	if (!result) return -EINVAL;
	memset(result, 0, sizeof(*result));
	if (!reader) { result->primary_error = -EINVAL; return -EINVAL; }
	if (options) run.options = *options;
	if (!run.options.receive_timeout_ms) run.options.receive_timeout_ms = 5000;
	if (run.options.receive_timeout_ms > 600000 || run.options.protocol > BSC_PROTOCOL_AUTO) {
		result->primary_error = -EINVAL; return -EINVAL;
	}
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) { result->primary_error = -rc; return -rc; }
	if (reader->active || reader->pending) {
		result->primary_error = -EBUSY;
		pthread_mutex_unlock(&reader->mutex);
		return -EBUSY;
	}
	run.start = reader->bus.now_ms(reader->bus.context);
	if (run.start < 0) rc = (int)run.start;
	else {
		run.deadline = run.start + run.options.receive_timeout_ms + 2000;
		rc = initialize(&run);
		if (!rc) rc = activate(&run);
		if (!rc) rc = receive(&run);
		if (!rc && count) rc = probe_parameters(&run);
		for (size_t i = 0; !rc && i < count; ++i) {
			rc = exchange_command(&run, &commands[i], &responses[i]);
			if (!rc) ++result->commands_completed;
		}
	}
	result->primary_error = rc;
	result->cleanup_error = cleanup(&run);
	pthread_mutex_unlock(&reader->mutex);
	return rc ? rc : result->cleanup_error;
}

int bsc_collect_atr(struct bsc_reader *reader, const struct bsc_options *options,
		    struct bsc_result *result)
{
	return session(reader, options, result, NULL, 0, NULL);
}

int bsc_select_probe(struct bsc_reader *reader, const struct bsc_options *options,
		     struct bsc_result *result)
{
	static const uint8_t apdu[] = {0, 0xa4, 4, 0, 7,
		0x42, 0x4c, 0x41, 0x44, 0x45, 0x53, 0x43};
	struct bsc_command command = {apdu, sizeof(apdu), 0};
	struct bsc_response response;
	return bsc_exchange(reader, options, &command, 1, &response, result);
}

int bsc_exchange(struct bsc_reader *reader, const struct bsc_options *options,
		 const struct bsc_command *commands, size_t count,
		 struct bsc_response *responses, struct bsc_result *result)
{
	struct apdu_shape shape;
	int rc = -EINVAL;
	if (!result) return -EINVAL;
	memset(result, 0, sizeof(*result));
	if (!commands || !responses || !count || count > BSC_COMMAND_MAX) goto invalid;
	memset(responses, 0, count * sizeof(*responses));
	for (size_t i = 0; i < count; ++i) {
		rc = shape_protocol(&commands[i], &shape,options && options->protocol == 1);
		if (rc) { responses[i].error = rc; goto invalid; }
	}
	return session(reader, options, result, commands, count, responses);
invalid:
	result->primary_error = rc;
	return rc;
}

int bsc_power_off(struct bsc_reader *reader, const struct bsc_options *options,
		  struct bsc_result *result)
{
	struct run run = {.reader = reader, .result = result, .phase = "off"};
	int rc;
	if (!result) return -EINVAL;
	memset(result, 0, sizeof(*result));
	if (!reader) { result->primary_error = -EINVAL; return -EINVAL; }
	if (options) run.options = *options;
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) { result->primary_error = -rc; return -rc; }
	if (reader->active || reader->pending) {
		result->primary_error = -EBUSY;
		pthread_mutex_unlock(&reader->mutex);
		return -EBUSY;
	}
	run.start = reader->bus.now_ms(reader->bus.context);
	if (run.start < 0) rc = (int)run.start;
	else {
		run.deadline = run.start + 2000;
		rc = ensure_clock(&run);
		/* Explicit shutdown authorizes deactivation, including nonzero control.
		 * Unlike ATR, it does not reconfigure UART, timers, FIFO or contacts. */
		if (!rc) result->card_owned = 1;
	}
	result->primary_error = rc;
	result->cleanup_error = cleanup(&run);
	pthread_mutex_unlock(&reader->mutex);
	return rc ? rc : result->cleanup_error;
}

int bsc_reader_recover(struct bsc_reader *reader, const struct bsc_options *options,
		       struct bsc_result *result)
{
	static const uint8_t baseline[14] = {1,0x74,0,12,0,0,0x25,0x80,0,22,3,0xbf,0x10,0};
	if (!reader || !result) return -EINVAL;
	struct run run = {.reader=reader,.result=result,.phase="recover"};
	memset(result,0,sizeof(*result));
	if (options) run.options=*options;
	int rc=pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error=-rc;
	if (reader->active || reader->pending) rc=-EBUSY;
	else {
		run.start=reader->bus.now_ms(reader->bus.context);
		if (run.start<0) rc=(int)run.start;
		else {
			run.deadline=run.start+2000;
			rc=ensure_clock(&run);
			if (!rc) {
				result->card_owned=1;
				memcpy(run.default_timers,baseline,sizeof(baseline));
				run.timers_dirty=1; result->timers_changed=1;
				run.saved_uart=7; run.uart_dirty=1; result->uart_changed=1;
			}
		}
		result->cleanup_error=cleanup(&run);
	}
	result->primary_error=rc;
	pthread_mutex_unlock(&reader->mutex);
	return rc ? rc : result->cleanup_error;
}

/* Persistent state contains no retained caller-owned option/result pointers.
 * Each operation holds the mutex only for its own backend calls. */
static int live_options(struct run *run, const struct bsc_options *options)
{
	run->options = options ? *options : (struct bsc_options){0};
	if (!run->options.receive_timeout_ms) run->options.receive_timeout_ms = 5000;
	if (run->options.receive_timeout_ms > 600000 || run->options.protocol > BSC_PROTOCOL_AUTO) return -EINVAL;
	return 0;
}
static int finish_live(struct bsc_reader *reader)
{
	reader->live_result.cleanup_verified = 0;
	int rc = cleanup(&reader->live);
	reader->live_result.cleanup_error = rc;
	reader->active = 0;
	/* Retain the snapshot for explicit end retry when cleanup failed. */
	reader->pending = rc != 0;
	return rc;
}
static void live_output(struct bsc_reader *reader, struct bsc_result *result)
{
	*result = reader->live_result;
	reader->live.options = (struct bsc_options){0};
}
int bsc_reader_prepare(struct bsc_reader *reader, const struct bsc_options *options,
		       struct bsc_result *result)
{
	struct run run = {.reader = reader, .result = result, .phase = "prepare"};
	int rc;
	if (!result) return -EINVAL;
	memset(result, 0, sizeof(*result));
	if (!reader) return result->primary_error = -EINVAL;
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error = -rc;
	if (reader->active || reader->pending) rc = -EBUSY;
	else if (!(rc = live_options(&run, options))) {
		run.start = reader->bus.now_ms(reader->bus.context);
		if (run.start < 0) rc = (int)run.start;
		else {
			uint8_t control;
			run.deadline = run.start + 2000;
			rc = ensure_clock(&run);
			/* Same card-off precondition as initialize(); never configure
			 *IOConfig under a powered card. Recover deactivates first. */
			if (!rc) rc = read_reg(&run, CONTROL, &control);
			if (!rc && control != 0) rc = -EBUSY;
			if (!rc) rc = reader_setup(&run);
		}
	}
	result->primary_error = rc;
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}
int bsc_session_begin(struct bsc_reader *reader, const struct bsc_options *options,
		      struct bsc_result *result)
{
	struct run *run;
	int rc;
	if (!result) return -EINVAL;
	memset(result, 0, sizeof(*result));
	if (!reader) return result->primary_error = -EINVAL;
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error = -rc;
	if (reader->active || reader->pending) {
		result->primary_error = -EBUSY;
		pthread_mutex_unlock(&reader->mutex);
		return -EBUSY;
	}
	memset(&reader->live_result, 0, sizeof(reader->live_result));
	run = &reader->live;
	*run = (struct run){.reader = reader, .result = &reader->live_result, .phase = "start"};
	rc = live_options(run, options);
	if (!rc) {
		run->start = reader->bus.now_ms(reader->bus.context);
		if (run->start < 0) rc = (int)run->start;
		else {
			run->deadline = run->start + run->options.receive_timeout_ms + 2000;
			rc = initialize(run);
			if (!rc) rc = activate(run);
			if (!rc) rc = receive(run);
			if (!rc) rc = probe_parameters(run);
		}
	}
	reader->live_result.primary_error = rc;
	if (rc) (void)finish_live(reader);
	else reader->active = 1;
	live_output(reader, result);
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}
static int warm_reset(struct run *run)
{
	uint8_t control;
	run->phase = "warm-reset";
	int rc = read_reg(run,CONTROL,&control);
	if (!rc && (control & 0x50) != 0x50) rc = -ENOTCONN;
	if (!rc) rc = wait_ms(run,2); /* Also >4464 clock cycles after T0. */
	if (!rc) rc = control_observe(run,control & (uint8_t)~0x20);
	if (!rc) rc = wait_ms(run,2); /* RST low >=400 clock cycles. */
	if (!rc) rc = drain(run);
	/* Keep the original cold-session snapshot for end(), even through resets.
	 *ATR itself always uses372/1; restore it before releasing RST. */
	if (!rc) {
		static const uint8_t order[] = {2,1,3,4,5,6,7,8,9,10,11,12,13,14};
		run->timers_dirty = 1; run->result->timers_changed = 1;
		for (size_t i=0; !rc && i<sizeof(order); ++i)
			rc = write_check(run,order[i],run->default_timers[order[i]-1]);
	}
	if (!rc) rc = write_observe(run,UART,0x20);
	if (!rc) rc = write_observe(run,UART,0x4f);
	if (!rc) rc = write_reg(run,FIFO_CONFIG,1);
	if (!rc) rc = control_observe(run,control | 0x20);
	if (!rc) {
		memset(run->result->atr,0,sizeof(run->result->atr));
		run->result->atr_length = 0;
		run->result->status_valid = 0;
		run->result->commands_completed = 0;
		run->pps_done = 0;
		rc = receive(run);
		if (!rc) { run->options.protocol=run->result->protocol; rc = probe_parameters(run); }
	}
	return rc;
}
static int session_update(struct bsc_reader *reader, const struct bsc_options *options,
			  struct bsc_result *result, int reset, uint8_t ta1)
{
	if (!result) return -EINVAL;
	memset(result,0,sizeof(*result));
	if (!reader) return result->primary_error = -EINVAL;
	int rc = pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error = -rc;
	if (!reader->active) rc = -ENOTCONN;
	else if (!reset) rc = pps_request_valid(&reader->live,ta1);
	if (!rc) rc = live_options(&reader->live,options);
	if (rc) {
		*result = reader->live_result; result->primary_error = rc;
		reader->live.options = (struct bsc_options){0};
	} else {
		struct run *run = &reader->live;
		run->start = reader->bus.now_ms(reader->bus.context);
		if (run->start < 0) rc = (int)run->start;
		else {
			run->deadline = run->start + run->options.receive_timeout_ms + (reset ? 2000 : 0);
			rc = reset ? warm_reset(run) : negotiate_pps(run,ta1);
		}
		reader->live_result.primary_error = rc;
		if (rc) (void)finish_live(reader);
		live_output(reader,result);
	}
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}
int bsc_session_pps(struct bsc_reader *reader, const struct bsc_options *options,
		    uint8_t ta1, struct bsc_result *result)
{
	if (!ta1) { if (result) { memset(result,0,sizeof(*result)); result->primary_error=-EINVAL; } return -EINVAL; }
	return session_update(reader,options,result,0,ta1);
}
int bsc_session_reset(struct bsc_reader *reader, const struct bsc_options *options,
		      struct bsc_result *result)
{
	return session_update(reader,options,result,1,0);
}

int bsc_session_set_protocol(struct bsc_reader *reader, const struct bsc_options *options,
			     unsigned int protocol, uint8_t ta1, struct bsc_result *result)
{
	if (!result) return -EINVAL;
	memset(result,0,sizeof(*result));
	if (!reader || protocol > 1) return result->primary_error=-EINVAL;
	int rc=pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error=-rc;
	struct run *run=&reader->live;
	struct bsc_result saved=reader->live_result;
	int specific=saved.protocol ? saved.t1.specific_mode : saved.t0.specific_mode;
	uint8_t current=saved.protocol ? saved.t1.ta1 : saved.t0.ta1;
	uint8_t actual=saved.protocol ? saved.t1.default_protocol : saved.t0.default_protocol;
	if (!reader->active) rc=-ENOTCONN;
	else if ((rc=live_options(run,options))) { /* Invalid options do no I/O. */ }
	else if (protocol == saved.protocol && actual == protocol && (!ta1 || (specific && ta1 == current))) rc=0;
	else {
		if (specific || saved.commands_completed || run->pps_done) rc=-EOPNOTSUPP;
		else if (protocol) rc=bsc_t1_parameters(saved.atr,saved.atr_length,&run->result->t1);
		else rc=bsc_t0_parameters(saved.atr,saved.atr_length,&run->result->t0);
		if (!rc) {
			run->result->protocol=protocol;
			rc=pps_request_valid(run,ta1);
		}
		if (!rc) rc=live_options(run,options);
		if (rc) reader->live_result=saved; /* Invalid request does no I/O. */
		else {
			run->start=reader->bus.now_ms(reader->bus.context);
			if (run->start < 0) rc=(int)run->start;
			else {
				run->deadline=run->start+run->options.receive_timeout_ms;
				rc=negotiate_pps(run,ta1);
				if (!rc && protocol) bsc_t1_init(&run->t1,&run->result->t1);
			}
			if (rc) (void)finish_live(reader);
		}
	}
	reader->live_result.primary_error=rc;
	live_output(reader,result);
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}
int bsc_session_ifsd(struct bsc_reader *reader, const struct bsc_options *options,
		      uint8_t ifsd, struct bsc_result *result)
{
	if (!result) return -EINVAL;
	memset(result,0,sizeof(*result));
	if (!reader || !ifsd || ifsd == 255) return result->primary_error=-EINVAL;
	int rc=pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error=-rc;
	struct run *run=&reader->live;
	if (!reader->active) rc=-ENOTCONN;
	else if (reader->live_result.protocol != 1) rc=-EOPNOTSUPP;
	else rc=live_options(run,options);
	if (!rc) {
		run->start=reader->bus.now_ms(reader->bus.context);
		if (run->start < 0) rc=(int)run->start;
		else {
			run->deadline=run->start+run->options.receive_timeout_ms;
			if (run->result->t1.default_protocol != 1 && !run->pps_done) rc=negotiate_pps(run,0);
			struct bsc_t1_link link=t1_link(run);
			if (!rc) rc=bsc_t1_ifsd(&run->t1,&link,ifsd);
			t1_diagnostics(run);
		}
		if (rc) (void)finish_live(reader);
	}
	reader->live_result.primary_error=rc;
	live_output(reader,result);
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}

int bsc_session_transmit(struct bsc_reader *reader, const struct bsc_options *options,
			 const struct bsc_command *command, struct bsc_response *response,
			 struct bsc_result *result)
{
	struct apdu_shape shape;
	int rc;
	if (!result || !response) return -EINVAL;
	memset(result, 0, sizeof(*result));
	memset(response, 0, sizeof(*response));
	if (!reader || !command) return result->primary_error = response->error = -EINVAL;
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error = response->error = -rc;
	if (!reader->active) rc = -ENOTCONN;
	else rc = shape_protocol(command, &shape,reader->live_result.protocol == 1);
	if (!rc) rc = live_options(&reader->live, options);
	if (rc) {
		*result = reader->live_result;
		result->primary_error = response->error = rc;
		reader->live.options = (struct bsc_options){0};
	} else {
		reader->live.start = reader->bus.now_ms(reader->bus.context);
		if (reader->live.start < 0) rc = (int)reader->live.start;
		else rc = exchange_command(&reader->live, command, response);
		reader->live_result.primary_error = rc;
		if (rc) { response->error = rc; (void)finish_live(reader); }
		else ++reader->live_result.commands_completed;
		live_output(reader, result);
	}
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}
int bsc_session_end(struct bsc_reader *reader, const struct bsc_options *options,
		    struct bsc_result *result)
{
	int rc;
	if (!result) return -EINVAL;
	memset(result, 0, sizeof(*result));
	if (!reader) return result->primary_error = -EINVAL;
	rc = pthread_mutex_lock(&reader->mutex);
	if (rc) return result->primary_error = -rc;
	if (reader->active || reader->pending) {
		/* End ignores timeout/cancellation; the finite cleanup must run. */
		reader->live.options = options ? *options : (struct bsc_options){0};
		reader->live.start = reader->bus.now_ms(reader->bus.context);
		/* A new cleanup attempt reports its own failures, not a historical
		 *TX restoration failure that has already been returned to the caller. */
		reader->live.transport_cleanup_error = 0;
		rc = finish_live(reader);
	} else rc = 0;
	live_output(reader, result);
	pthread_mutex_unlock(&reader->mutex);
	return rc;
}
