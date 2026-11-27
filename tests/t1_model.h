/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef TEST_T1_MODEL_H
#define TEST_T1_MODEL_H
#include "t1_internal.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
struct t1_step {
	uint8_t tx[260], rx[260];
	size_t tn, rn;
	int error;
	unsigned int multiplier;
	unsigned int response_delay_ms;
};
struct t1_model {
	struct t1_step steps[128];
	size_t count, index, queue_n, queue_i, tx_n, tx_wanted;
	uint8_t regs[64], atr[33], queue[1024], tx[260];
	size_t atr_n;
	int crc, active, releases, quiets, operations, fail_at, cancel_at, cancelled, ts_clears;
	int tx_busy_samples, tx_busy_left, tx_sleeps, tx_midframe_status;
	/* Line break: after break_after bytes of frame break_frame the card has
	 *dropped the frame and answers it; the transmitter never frees again
	 *(hardware, 2026-11-27). break_wtovf: STATUS reports WTOVF once. */
	int break_frame, break_after, break_wtovf, frames, line_broken, wtovf, collisions;
	int64_t tx_last_ms, tx_max_gap;
	int64_t ms;
	int64_t queue_ready_at_ms;
};
static inline void t1_model_init(struct t1_model *m)
{
	memset(m,0,sizeof(*m));
	m->regs[0x3c]=3; m->regs[0x3f]=0x40; m->regs[0x10]=0x47;
	memcpy(m->regs+1,(uint8_t[]){1,0x74,0,12,0,0,0x25,0x80,0,22,3,0xbf,0x10,0},14);
	memcpy(m->atr,(uint8_t[]){0x3b,0x80,1,0x81},4); m->atr_n=4;
}
/* The card's answer to a frame that broke on the line: no frame to match. */
static inline struct t1_step *t1_add_broken(struct t1_model *m, uint8_t rxpcb, const uint8_t *rx, size_t rn)
{
	assert(m->count < 128);
	struct t1_step *s=&m->steps[m->count++];
	s->tn=0; s->rn=bsc_t1_encode(s->rx,m->crc,rxpcb,rx,rn); s->multiplier=1;
	return s;
}
static inline struct t1_step *t1_add(struct t1_model *m, uint8_t txpcb, const uint8_t *tx, size_t tn,
			    uint8_t rxpcb, const uint8_t *rx, size_t rn)
{
	assert(m->count < 128);
	struct t1_step *s=&m->steps[m->count++];
	s->tn=bsc_t1_encode(s->tx,m->crc,txpcb,tx,tn);
	s->rn=bsc_t1_encode(s->rx,m->crc,rxpcb,rx,rn); s->multiplier=1;
	return s;
}
static inline int t1_peer_send(void *context, const uint8_t *tx, size_t n)
{
	struct t1_model *m=context;
	assert(m->index < m->count);
	struct t1_step *s=&m->steps[m->index++];
	if (s->tn != n || memcmp(s->tx,tx,n)) {
		fprintf(stderr,"unexpected T1 send step%zu PCB%02x expected%02x len%zu expected%zu\n",m->index-1,tx[1],s->tx[1],n,s->tn);
		assert(0);
	}
	return 0;
}
static inline int t1_peer_receive(void *context, uint8_t *rx, size_t *n, unsigned int mult)
{
	struct t1_model *m=context;
	assert(m->index && m->index <= m->count);
	struct t1_step *s=&m->steps[m->index-1];
	assert(s->multiplier == mult);
	if (s->error) return s->error;
	assert(*n >= s->rn); memcpy(rx,s->rx,s->rn); *n=s->rn;
	return 0;
}
static inline int t1_peer_quiet(void *context) { ++((struct t1_model *)context)->quiets; return 0; }
static inline int t1_fault(struct t1_model *m)
{
	++m->operations; ++m->ms;
	if (m->operations == m->cancel_at) m->cancelled=1;
	return m->operations == m->fail_at ? -EREMOTEIO : 0;
}
static inline int t1_read(void *context, uint8_t reg, uint8_t *v)
{
	struct t1_model *m=context;
	int rc=t1_fault(m); if (rc) return rc;
	if (reg == 0x12) {
		if (m->tx_n) ++m->tx_midframe_status; /* a ready poll inside a frame */
		int ready=m->active && !m->regs[0x14] && !m->line_broken;
		if (ready && m->tx_busy_left) { --m->tx_busy_left; ready=0; }
		*v=(uint8_t)((ready ? 8 : 0) | (m->wtovf ? 4 : 0) | (m->regs[0x14] && m->queue_i < m->queue_n &&
			m->ms >= m->queue_ready_at_ms ? 0x10 : 0));
		m->wtovf=0;
	}
	else if (reg == 0x17) *v=3;
	else if (reg == 0x16) { *v=m->queue_i < m->queue_n && m->ms >= m->queue_ready_at_ms ?
		m->queue[m->queue_i++] : 0xff; }
	else *v=m->regs[reg];
	return 0;
}
static inline int t1_write(void *context, uint8_t reg, uint8_t v)
{
	struct t1_model *m=context;
	int rc=t1_fault(m);
	m->regs[reg]=v; /* Applied failed writes require cleanup too. */
	/* Representative initialization write: live configuration-window reads
	 *changed UART47 to07; the exact write causing it remains unproven. */
	if (reg == 0 && v == 5) m->regs[0x10] &= (uint8_t)~0x40;
	if (reg == 0x10 && m->ts_clears && (v & 0x40)) m->regs[reg] &= (uint8_t)~8;
	if (reg == 0x19) {
		if (!m->active && (v & 0x20)) {
			++m->releases; m->queue_i=0; m->queue_n=m->atr_n;
			memcpy(m->queue,m->atr,m->atr_n); m->tx_n=0;
		}
		m->active=!!(v & 0x20);
	}
	if (reg == 0x14 && v && m->line_broken) {
		assert(m->index < m->count);
		struct t1_step *s=&m->steps[m->index++];
		assert(!s->tn);
		m->queue_i=0; m->queue_n=s->rn; memcpy(m->queue,s->rx,s->rn);
		m->queue_ready_at_ms=m->ms; m->line_broken=0;
	}
	if (reg == 0x16) {
		assert(m->active && !m->regs[0x14]);
		if (m->line_broken) { ++m->collisions; return rc; }
		if (m->tx_n && m->ms-m->tx_last_ms > m->tx_max_gap)
			m->tx_max_gap=m->ms-m->tx_last_ms;
		m->tx_last_ms=m->ms; m->tx_busy_left=m->tx_busy_samples;
		assert(m->tx_n < sizeof(m->tx)); m->tx[m->tx_n++]=v;
		if (m->tx_n == 1) ++m->frames;
		if (m->break_frame && m->frames == m->break_frame && m->tx_n == (size_t)m->break_after) {
			m->line_broken=1; m->wtovf=m->break_wtovf; m->tx_n=m->tx_wanted=0;
			return rc;
		}
		if (m->tx[0] == 0xff) {
			if (m->tx_n == 2) m->tx_wanted=m->tx[1] & 0x10 ? 4 : 3;
		} else if (m->tx_n == 3) m->tx_wanted=3U+m->tx[2]+(m->crc ? 2 : 1);
		if (m->tx_wanted && m->tx_n == m->tx_wanted) {
			t1_peer_send(m,m->tx,m->tx_n);
			struct t1_step *s=&m->steps[m->index-1];
			m->queue_i=0; m->queue_n=s->rn; memcpy(m->queue,s->rx,s->rn);
			m->queue_ready_at_ms=m->ms+s->response_delay_ms;
			m->tx_n=m->tx_wanted=0;
		}
	}
	return rc;
}
static inline int t1_sleep(void *context, unsigned int ms) {
	struct t1_model *m=context;
	if (m->active && !m->regs[0x14]) ++m->tx_sleeps;
	m->ms+=ms; return 0;
}
static inline int64_t t1_now(void *context) { return ((struct t1_model *)context)->ms; }
static inline int t1_cancel(void *context) { return ((struct t1_model *)context)->cancelled; }
static inline struct bsc_reader *t1_reader(struct t1_model *m)
{
	struct bsc_backend bus={m,t1_read,t1_write,t1_sleep,t1_now};
	struct bsc_reader *r;
	assert(!bsc_reader_create(&r,&bus)); return r;
}
#endif
