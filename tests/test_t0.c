/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Stateful T=0 card model. Queues procedures only after header/data writes.
 * Proves software behavior; does not model UART timing or card electronics. */
#include "bladesc.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

static const uint8_t card_a[] = {0x3b,0x6b,0,0,0,0x31,0xc1,0x64,8,0x60,0x32,6,15,0x90,0};
static const uint8_t card_b[] = {0x3b,0xff,0x13,0,0,0x10,0,0x31,1,0xf1,0x56,0x40,0x11,0,0x19,0,0,0,0,0,0,0};
static const uint8_t default_timers[] = {1,0x74,0,12,0,0,0x25,0x80,0,0x16,3,0xbf,0x10,0};
static const uint8_t specific_timers[] = {0,94,0,14,0,0x36,0x7e,0,0,0x16,0,0x36,0x7e,0};
static const uint8_t command[] = {0,0xa4,4,0,7,0x42,0x4c,0x41,0x44,0x45,0x53,0x43};
struct model {
	uint8_t regs[64], atr[33], tx[12];
	size_t atr_length, atr_cursor, sent;
	int operations, normal_end, fail_at, cancel_at, cancelled, active, releases;
	int single, early, nulls, malformed, missing_sw2, missing_rx, stuck_tx;
	int remove, rx_fault, fail_restore, response_index;
	uint8_t sw1;
	int specific, timer_writes, timer_restore_writes, corrupt_timer, fail_timer_restore;
	unsigned int ack_sent;
	int64_t ms;
};

static int fault(struct model *m)
{
	++m->operations;
	++m->ms;
	if (m->cancel_at == m->operations) m->cancelled = 1;
	return m->fail_at == m->operations ? -EREMOTEIO : 0;
}

static int ready(struct model *m)
{
	if (m->atr_cursor < m->atr_length) return 1;
	if (m->sent < 5 || m->missing_rx) return 0;
	if (m->nulls) return 1;
	if (m->sent < 12 && !m->early && !m->malformed)
		return m->ack_sent < m->sent - 4;
	return m->response_index < (m->missing_sw2 ? 1 : 2);
}

static int read_reg(void *context, uint8_t reg, uint8_t *value)
{
	struct model *m = context;
	int rc = fault(m);
	if (rc) return rc;
	assert(reg < 64);
	if (reg == 0x3f) *value = 0x40;
	else if (reg == 0x17) *value = (m->regs[reg] & (uint8_t)~1) | !(m->remove && m->sent);
	else if (reg == 0x12) {
		*value = 0;
		if (m->active && m->regs[0x14] == 0 && !m->stuck_tx) *value |= 8;
		if (m->active && m->regs[0x14] == 1 && ready(m))
			*value |= 0x10 | (m->sent ? m->rx_fault : 0);
	} else if (reg == 0x16) {
		assert(m->active && m->regs[0x14] == 1 && ready(m));
		if (m->atr_cursor < m->atr_length) *value = m->atr[m->atr_cursor++];
		else if (m->nulls) { --m->nulls; *value = 0x60; }
		else if (m->malformed) { *value = 0x55; ++m->response_index; }
		else if (m->sent < 12 && !m->early) {
			m->ack_sent = (unsigned int)m->sent - 4;
			*value = m->single ? 0x5b : 0xa4;
		} else {
			*value = m->response_index++ == 0 ? m->sw1 : 0x82;
		}
	} else *value = m->regs[reg];
	return 0;
}

static int write_reg(void *context, uint8_t reg, uint8_t value)
{
	struct model *m = context;
	int rc = fault(m);
	assert(reg < 64);
	if (reg == 0x11 && value == 0x40 && m->fail_restore) return -EIO;
	if (reg >= 1 && reg <= 14) {
		/* ETU low byte precedes high byte on configuration and restoration. */
		static const uint8_t order[] = {2,1,3,4,5,6,7,8,9,10,11,12,13,14};
		int index = m->active ? m->timer_writes - m->timer_restore_writes : m->timer_restore_writes++;
		assert(reg == order[index % 14]);
		++m->timer_writes;
		if (!m->active && m->fail_timer_restore) return -EIO;
		if (m->corrupt_timer && m->active && reg == 2) value ^= 1;
	}
	/* Failed writes may apply; never retry command bytes automatically. */
	m->regs[reg] = value;
	if (reg == 0x16) {
		assert(m->active && m->regs[0x14] == 0 && m->regs[0x11] == 0x48);
		if (m->specific) assert(!memcmp(m->regs + 1, specific_timers, 14));
		assert(m->sent < sizeof(command) && value == command[m->sent]);
		m->tx[m->sent++] = value;
	}
	if (reg == 0x19) {
		if (!m->active && (value & 0x20)) ++m->releases;
		m->active = !!(value & 0x20);
	}
	return rc;
}
static int sleep_ms(void *context, unsigned int ms) { ((struct model *)context)->ms += ms; return 0; }
static int64_t now_ms(void *context) { return ((struct model *)context)->ms; }
static int cancelled(void *context) { return ((struct model *)context)->cancelled; }
static void trace(void *context, const char *phase, int64_t ms, char op,
		  uint8_t reg, uint8_t value, int error)
{
	struct model *m = context;
	(void)ms; (void)op; (void)reg; (void)value; (void)error;
	if (!strcmp(phase, "cleanup") && !m->normal_end) m->normal_end = m->operations - 1;
}
static struct bsc_reader *create(struct model *m)
{
	struct bsc_reader *reader;
	struct bsc_backend bus = {m, read_reg, write_reg, sleep_ms, now_ms};
	memset(m, 0, sizeof(*m));
	m->regs[0x3c] = 3;
	m->regs[0x11] = 0x40; /* Unrelated IRQ bit must be preserved. */
	memcpy(m->regs + 1, default_timers, 14);
	m->sw1 = 0x6a;
	memcpy(m->atr, card_a, sizeof(card_a)); m->atr_length = sizeof(card_a);
	assert(bsc_reader_create(&reader, &bus) == 0);
	return reader;
}
static struct bsc_reader *create_b(struct model *m)
{
	struct bsc_reader *reader = create(m);
	memcpy(m->atr, card_b, sizeof(card_b)); m->atr_length = sizeof(card_b);
	m->specific = 1;
	return reader;
}
static int probe(struct bsc_reader *reader, struct model *m, struct bsc_result *result)
{
	struct bsc_options options = {.receive_timeout_ms = 2000,
		.cancelled = cancelled, .cancel_context = m, .trace = trace, .trace_context = m};
	return bsc_select_probe(reader, &options, result);
}
static void restored(struct model *m, struct bsc_result *result)
{
	assert(m->releases <= 1 && !m->active && m->regs[0x19] == 0);
	assert(m->regs[0x11] == 0x40);
	if (m->sent) assert(m->regs[0x14] == 1);
	assert(result->tx_bytes <= m->sent);
	if (result->timers_changed) assert(!memcmp(m->regs + 1, default_timers, 14));
}

int main(void)
{
	struct model m;
	struct bsc_result result;
	struct bsc_reader *reader = create(&m);
	assert(probe(reader, &m, &result) == 0);
	assert(result.status_valid && result.sw1 == 0x6a && result.sw2 == 0x82);
	assert(result.tx_bytes == 12 && result.procedure_bytes == 2 && result.cleanup_verified);
	assert(m.sent == 12 && !memcmp(m.tx, command, sizeof(command)));
	restored(&m, &result);
	int operations = m.operations;
	int normal_end = m.normal_end;
	bsc_reader_destroy(reader);
	for (int i = 1; i <= operations; ++i) {
		reader = create(&m); m.fail_at = i;
		assert(probe(reader, &m, &result) != 0);
		assert(m.operations >= i);
		restored(&m, &result); bsc_reader_destroy(reader);
	}
	for (int i = 1; i <= normal_end; ++i) {
		reader = create(&m); m.cancel_at = i;
		assert(probe(reader, &m, &result) == -ECANCELED);
		restored(&m, &result); bsc_reader_destroy(reader);
	}
	printf("PASS: fixed SELECT bytes, 6a82 transport status, IRQ preservation, %d injected faults and %d cancellations\n", operations, normal_end);
	reader = create(&m); m.single = 1; m.nulls = 3;
	assert(probe(reader, &m, &result) == 0 && result.tx_bytes == 12 && result.procedure_bytes == 11);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.early = 1;
	assert(probe(reader, &m, &result) == 0 && result.status_valid && result.tx_bytes == 5);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.sw1 = 0x61;
	assert(probe(reader, &m, &result) == 0 && result.sw1 == 0x61 && result.tx_bytes == 12);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.sw1 = 0x90;
	assert(probe(reader, &m, &result) == 0 && result.sw1 == 0x90);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.sw1 = 0xa4;
	assert(probe(reader, &m, &result) == -EPROTO && result.tx_bytes == 12);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.malformed = 1;
	assert(probe(reader, &m, &result) == -EPROTO && !result.status_valid);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.nulls = 513;
	assert(probe(reader, &m, &result) == -EOVERFLOW && result.procedure_bytes == 512);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.stuck_tx = 1;
	assert(probe(reader, &m, &result) == -ETIMEDOUT && !m.sent);
	restored(&m, &result); assert(m.regs[0x14] == 1); bsc_reader_destroy(reader);
	reader = create(&m); m.missing_rx = 1;
	assert(probe(reader, &m, &result) == -ETIMEDOUT && !result.status_valid);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.missing_sw2 = 1; m.early = 1;
	assert(probe(reader, &m, &result) == -ETIMEDOUT && !result.status_valid);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.remove = 1;
	assert(probe(reader, &m, &result) == -ENOMEDIUM);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.rx_fault = 0x20;
	assert(probe(reader, &m, &result) == -EIO);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.fail_restore = 1;
	assert(probe(reader, &m, &result) == -EIO && result.cleanup_error == -EIO);
	assert(!m.active && m.regs[0x19] == 0 && !result.cleanup_verified);
	bsc_reader_destroy(reader);
	puts("PASS: complemented ACK, NULL, early status, malformed procedure, finite NULL cap, TX/RX/SW2 deadlines, removal, RX error, restoration failure still powers off");
	reader = create_b(&m);
	assert(probe(reader, &m, &result) == 0 && m.sent == 12 && result.atr_length == 22);
	assert(result.t0.specific_mode && result.t0.etu == 94 && result.t0.cgt == 14 && result.t0.cwt == 3571200);
	assert(result.timers_changed && result.timers_restored && result.cleanup_verified);
	assert(m.timer_writes == 28);
	operations = m.operations; normal_end = m.normal_end;
	restored(&m, &result); bsc_reader_destroy(reader);
	for (int i = 1; i <= operations; ++i) {
		reader = create_b(&m); m.fail_at = i;
		assert(probe(reader, &m, &result) != 0);
		restored(&m, &result); bsc_reader_destroy(reader);
	}
	for (int i = 1; i <= normal_end; ++i) {
		reader = create_b(&m); m.cancel_at = i;
		assert(probe(reader, &m, &result) == -ECANCELED);
		restored(&m, &result); bsc_reader_destroy(reader);
	}
	printf("PASS: Card B ETU94/CGT14/CWT3571200, BGT preserved, readbacks, low-before-high order, timer restoration, %d faults and %d cancellations\n", operations, normal_end);
	reader = create_b(&m); m.corrupt_timer = 1;
	assert(probe(reader, &m, &result) == -EIO && !m.sent && result.timers_restored);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create_b(&m); m.fail_timer_restore = 1;
	assert(probe(reader, &m, &result) == -EIO && result.cleanup_error && !result.timers_restored);
	assert(!m.active && m.regs[0x19] == 0 && !result.cleanup_verified);
	bsc_reader_destroy(reader);
	struct bsc_t0_parameters parameters;
	assert(bsc_t0_parameters(card_b, sizeof(card_b), &parameters) == 0 && parameters.etu == 94);
	assert(bsc_t0_parameters(card_b, sizeof(card_b) - 1, &parameters) == -EILSEQ);
	uint8_t implicit[sizeof(card_b)]; memcpy(implicit, card_b, sizeof(implicit)); implicit[6] = 0x10;
	assert(bsc_t0_parameters(implicit, sizeof(implicit), &parameters) == -EPROTONOSUPPORT);
	implicit[6] = 0x80;
	assert(bsc_t0_parameters(implicit, sizeof(implicit), &parameters) == 0 && parameters.etu == 94);
	implicit[2] = 0x11;
	assert(bsc_t0_parameters(implicit, sizeof(implicit), &parameters) == 0 && parameters.etu == 372);
	implicit[2] = 0x1f;
	assert(bsc_t0_parameters(implicit, sizeof(implicit), &parameters) == -EPROTONOSUPPORT);
	puts("PASS: timer readback mismatch, persistent restore failure, specific-mode flags and unsupported speeds");
	/* Nondefault F/D and nonzero guard time rejected without any DATA write. */
	const uint8_t unsupported[][3] = {{0x3b,0x10,0x1f}};
	for (size_t i = 0; i < sizeof(unsupported)/sizeof(unsupported[0]); ++i) {
		reader = create(&m); memcpy(m.atr, unsupported[i], 3); m.atr_length = 3;
		assert(probe(reader, &m, &result) == -EPROTONOSUPPORT && !m.sent);
		restored(&m, &result); bsc_reader_destroy(reader);
	}
	puts("PASS: reserved Fi/Di fields rejected before command bytes");
	reader = create(&m); memcpy(m.atr, (uint8_t[]){0x3b,0x10,0x13}, 3); m.atr_length = 3;
	assert(probe(reader, &m, &result) == 0 && result.t0.etu == 372 && !result.timers_changed);
	restored(&m, &result); bsc_reader_destroy(reader);
	reader = create(&m); m.regs[2] = 0x75;
	assert(probe(reader, &m, &result) == -EPROTONOSUPPORT && !m.sent);
	restored(&m, &result); bsc_reader_destroy(reader);
	puts("PASS: unexpected default timer snapshot refused before TX; 61xx reported without follow-up, 90xx accepted, invalid byte after empty ACK rejected");
	return 0;
}
