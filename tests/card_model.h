/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Scripted card: rejects unexpected headers/body bytes, releases procedures
 *after matching complete headers, and keeps one activation across a batch. */
#include "bladesc.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

struct wire {
	uint8_t header[5], body[255], data[256], sw1, sw2;
	size_t body_length, data_length;
	int single, nulls, empty_ack;
};
struct model {
	uint8_t regs[64], queue[1024];
	struct wire wire[530];
	uint8_t atr[33], pps_request[4], pps_reply[5];
	size_t atr_length, pps_bytes, pps_length;
	int pps_enabled, warm_asserts;
	size_t queue_length, cursor, wire_count, wire_index, header_bytes, body_bytes;
	int active, releases, operations, normal_end, fail_at, cancel_at, cancelled;
	int status_queued, suppress_response, specific, removed;
	int64_t ms;
};
static int fault(struct model *m)
{
	++m->operations; ++m->ms;
	if (m->cancel_at == m->operations) m->cancelled = 1;
	return m->fail_at == m->operations ? -EREMOTEIO : 0;
}
static void enqueue(struct model *m, uint8_t byte)
{
	assert(m->queue_length < sizeof(m->queue));
	m->queue[m->queue_length++] = byte;
}
static void status(struct model *m, struct wire *w)
{
	enqueue(m, w->sw1); enqueue(m, w->sw2); m->status_queued = 1;
}
static void start_response(struct model *m, struct wire *w)
{
	assert(m->cursor == m->queue_length);
	m->cursor = m->queue_length = 0;
	if (m->suppress_response) return;
	for (int i = 0; i < w->nulls; ++i) enqueue(m, 0x60);
	if (w->body_length) enqueue(m, w->single ? (uint8_t)(w->header[1] ^ 0xff) : w->header[1]);
	else {
		for (int i=0;i<w->empty_ack;++i) enqueue(m,w->header[1]);
		if (w->data_length && !w->single) enqueue(m, w->header[1]);
		for (size_t i = 0; i < w->data_length; ++i) {
			if (w->single) enqueue(m, (uint8_t)(w->header[1] ^ 0xff));
			enqueue(m, w->data[i]);
		}
		status(m, w);
	}
}
static int read_reg(void *context, uint8_t reg, uint8_t *value)
{
	struct model *m = context;
	int rc = fault(m);
	if (rc) return rc;
	assert(reg < 64);
	if (reg == 0x3f) *value = 0x40;
	/* Measured on a powered-on Blade: IOConfig read00 with a card inserted
	 *until0x17<-2, then03. Contact sense needs bit1 written. */
	else if (reg == 0x17) *value = (m->regs[reg] & (uint8_t)~1U) |
		(!m->removed && (m->regs[reg] & 2) ? 1 : 0);
	else if (reg == 0x12) {
		*value = 0;
		if (m->active && m->regs[0x14] == 0) *value |= 0x18; /* Live TX status. */
		if (m->active && m->regs[0x14] == 1 && m->cursor < m->queue_length) *value |= 0x10;
	} else
	if (reg == 0x16) {
		assert(m->active && m->regs[0x14] == 1 && m->cursor < m->queue_length);
		*value = m->queue[m->cursor++];
		if (m->status_queued && m->cursor == m->queue_length) {
			++m->wire_index;
			m->status_queued = 0;
			m->header_bytes = m->body_bytes = 0;
		}
	} else *value = m->regs[reg];
	return 0;
}
static int write_reg(void *context, uint8_t reg, uint8_t value)
{
	struct model *m = context;
	int rc = fault(m);
	assert(reg < 64);
	m->regs[reg] = value; /* Including applied-but-failed writes. */
	if (reg == 0 && value == 5) m->regs[0x10] &= (uint8_t)~0x40;
	if (reg == 0x19) {
		if (!m->active && (value & 0x20)) {
			++m->releases;
			m->cursor = m->queue_length = 0;
			m->status_queued = 0; m->header_bytes = m->body_bytes = 0;
			if (m->atr_length) {
				for (size_t i=0; i<m->atr_length; ++i) enqueue(m,m->atr[i]);
				if (m->atr[0] == 3) m->regs[0x10] |= 0x10;
			} else
			if (m->specific) {
				const uint8_t atr[] = {0x3b,0xff,0x13,0,0,0x10,0,0x31,1,0xf1,0x56,0x40,0x11,0,0x19,0,0,0,0,0,0,0};
				for (size_t i = 0; i < sizeof(atr); ++i) enqueue(m, atr[i]);
			} else { enqueue(m, 0x3b); enqueue(m, 0); }
		}
		if (m->active && !(value & 0x20) && (value & 0x50) == 0x50) ++m->warm_asserts;
		m->active = !!(value & 0x20);
	}
	if (reg == 0x16 && m->pps_enabled && m->pps_bytes < 4) {
		assert(value == m->pps_request[m->pps_bytes++]);
		if (m->pps_bytes == 4) {
			m->cursor = m->queue_length = 0;
			for (size_t i=0; i<m->pps_length; ++i) enqueue(m,m->pps_reply[i]);
		}
		return rc;
	}
	if (reg == 0x16) {
		struct wire *w;
		assert(m->active && m->regs[0x14] == 0 && m->regs[0x11] == 8);
		assert(m->wire_index < m->wire_count);
		w = &m->wire[m->wire_index];
		if (m->header_bytes < 5) {
			assert(value == w->header[m->header_bytes++]);
			if (m->header_bytes == 5) start_response(m, w);
		} else {
			assert(m->cursor == m->queue_length && m->body_bytes < w->body_length);
			assert(value == w->body[m->body_bytes++]);
			if (m->body_bytes == w->body_length) {
				m->cursor = m->queue_length = 0; status(m, w);
			} else if (w->single) {
				m->cursor = m->queue_length = 0;
				enqueue(m, (uint8_t)(w->header[1] ^ 0xff));
			}
		}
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
	m->regs[0x3c] = 3; m->regs[1] = 1; m->regs[2] = 0x74; m->regs[4] = 12;
	assert(bsc_reader_create(&reader, &bus) == 0);
	return reader;
}
static struct wire *add(struct model *m, const uint8_t header[5], size_t body, size_t data,
			uint8_t sw1, uint8_t sw2)
{
	struct wire *w = &m->wire[m->wire_count++];
	assert(m->wire_count <= 530 && body <= 255 && data <= 256);
	memcpy(w->header, header, 5); w->body_length = body; w->data_length = data;
	w->sw1 = sw1; w->sw2 = sw2;
	for (size_t i = 0; i < body; ++i) w->body[i] = (uint8_t)i;
	for (size_t i = 0; i < data; ++i) w->data[i] = (uint8_t)i;
	return w;
}
static int exchange(struct bsc_reader *reader, struct model *m, const struct bsc_command *commands,
		    size_t count, struct bsc_response *responses, struct bsc_result *result)
{
	struct bsc_options options = {.receive_timeout_ms = 2000, .trace = trace, .trace_context = m,
		.cancelled = cancelled, .cancel_context = m};
	return bsc_exchange(reader, &options, commands, count, responses, result);
}
static void off(struct model *m, struct bsc_result *result)
{
	assert(m->releases <= 1);
	assert(!m->active && m->regs[0x19] == 0 && m->regs[0x11] == 0);
	if (result->tx_bytes) assert(m->regs[0x14] == 1);
}
