/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "t1_internal.h"
#include <errno.h>
#include <string.h>

/* ISO13239 reflected polynomial; T=1 encoding verified against upstream
 *CCID csum_crc_compute: initFFFF, no final XOR, high byte first. */
static uint16_t crc16(const uint8_t *p, size_t n)
{
	uint16_t v = 0xffff;
	while (n--) {
		v ^= *p++;
		for (unsigned int i=0; i<8; ++i)
			v = (uint16_t)((v >> 1) ^ ((v & 1) ? 0x8408 : 0));
	}
	return v;
}
size_t bsc_t1_encode(uint8_t *f, int crc, uint8_t pcb, const uint8_t *p, size_t n)
{
	if (!f || n > 254 || (n && !p)) return 0;
	f[0] = 0; f[1] = pcb; f[2] = (uint8_t)n;
	if (n) memcpy(f+3,p,n);
	if (crc) {
		uint16_t v = crc16(f,n+3);
		f[n+3] = (uint8_t)(v >> 8); f[n+4] = (uint8_t)v;
	} else {
		uint8_t v = 0;
		for (size_t i=0; i<n+3; ++i) v ^= f[i];
		f[n+3] = v;
	}
	return n+3+(crc ? 2 : 1);
}
int bsc_t1_check(const uint8_t *f, size_t n, int crc)
{
	if (!f || n < (size_t)(crc ? 5 : 4)) return -EPROTO;
	if (n != (size_t)f[2]+3+(crc ? 2 : 1)) return -EPROTO;
	if (crc) {
		uint16_t v = crc16(f,n-2);
		if (f[n-2] != (uint8_t)(v >> 8) || f[n-1] != (uint8_t)v) return -EBADMSG;
	} else {
		uint8_t v = 0;
		for (size_t i=0; i<n; ++i) v ^= f[i];
		if (v) return -EBADMSG;
	}
	if ((f[0] & 0x77) || f[0] == 0xff || f[2] == 255) return -EPROTO;
	uint8_t pcb = f[1];
	if (!(pcb & 0x80)) return pcb & 0x1f ? -EPROTO : 0;
	if (!(pcb & 0x40)) return (pcb & 0x2c) || (pcb & 3) > 2 || f[2] ? -EPROTO : 0;
	if ((pcb & 0x1c) || (pcb & 3) > 3) return -EPROTO;
	return f[2] != ((pcb & 1) ? 1 : 0) ? -EPROTO : 0;
}
void bsc_t1_init(struct bsc_t1_state *s, const struct bsc_t1_parameters *p)
{
	*s = (struct bsc_t1_state){.ifsc=p->ifsc, .initial_ifsc=p->ifsc,
		.ifsd=32, .crc=p->crc};
}
static int recoverable(int rc)
{
	return rc == -ETIME || rc == -EBADMSG || rc == -EILSEQ || rc == -EPROTO;
}
/* -ECOMM from send: the block broke on the line (a character waiting time
 * passed inside it, or the transmitter stopped) and the card answers it as
 * an invalid block. Unlike a bus error this is not a doubt about our access
 * to the reader, so the card's answer, or its silence, drives the normal
 * T=1 error recovery. */
static int sent(int rc)
{
	return rc == -ECOMM ? 0 : rc;
}
static int resync(struct bsc_t1_state *s, const struct bsc_t1_link *l)
{
	uint8_t tx[BSC_T1_FRAME_MAX], rx[BSC_T1_FRAME_MAX];
	size_t tn = bsc_t1_encode(tx,s->crc,0xc0,NULL,0), rn;
	/* At protocol start the standard requires deactivation after three
	 *failed attempts. During a protocol try RESYNCH, never replay the APDU. */
	if (!s->started) return -EPROTO;
	for (unsigned int i=0; i<3; ++i) {
		int rc = l->quiet(l->context);
		if (!rc) { ++s->resyncs; rc = sent(l->send(l->context,tx,tn)); }
		if (!rc) { rn = sizeof(rx); rc = l->receive(l->context,rx,&rn,1); }
		if (!rc) rc = bsc_t1_check(rx,rn,s->crc);
		if (!rc && rx[1] == 0xe0) {
			s->ns = s->nr = 0; s->ifsd = 32; s->ifsc = s->initial_ifsc;
			s->started = s->received = 0;
			return -EPIPE; /* Application outcome unknown; caller deactivates. */
		}
		if (rc && !recoverable(rc)) return rc;
	}
	return -EPROTO;
}
int bsc_t1_ifsd(struct bsc_t1_state *s, const struct bsc_t1_link *l, uint8_t value)
{
	uint8_t tx[BSC_T1_FRAME_MAX], rx[BSC_T1_FRAME_MAX];
	if (!value || value == 255) return -EINVAL;
	size_t tn = bsc_t1_encode(tx,s->crc,0xc1,&value,1), rn;
	for (unsigned int i=0; i<3; ++i) {
		int rc = sent(l->send(l->context,tx,tn));
		if (rc) return rc;
		rn = sizeof(rx); rc = l->receive(l->context,rx,&rn,1);
		if (!rc) rc = bsc_t1_check(rx,rn,s->crc);
		if (!rc && rx[1] == 0xe1 && rx[3] == value) {
			s->ifsd = value; s->started = 1; return 0;
		}
		if (rc && !recoverable(rc)) return rc;
		++s->retries;
	}
	return resync(s,l);
}
int bsc_t1_exchange(struct bsc_t1_state *s, const struct bsc_t1_link *l,
		    const struct bsc_command *c, struct bsc_response *r)
{
	uint8_t tx[BSC_T1_FRAME_MAX], rx[BSC_T1_FRAME_MAX], pending[BSC_T1_FRAME_MAX];
	uint8_t tail[2] = {0};
	size_t offset=0, chunk, tn, pn, rn, total=0;
	unsigned int failures=0, multiplier=1;
	int awaiting=1, more;
	chunk = c->length < s->ifsc ? c->length : s->ifsc;
	more = chunk < c->length;
	pn = bsc_t1_encode(pending,s->crc,(uint8_t)((s->ns << 6) | (more ? 0x20 : 0)),c->bytes,chunk);
	memcpy(tx,pending,pn); tn = pn;
	/* With one-byte IFSC/IFSD the largest APDU/response needs >130k blocks.
	 *A command deadline also bounds empty-chain/WTX floods. */
	for (unsigned int turns=0; turns<262144; ++turns) {
		int rc = sent(l->send(l->context,tx,tn));
		if (rc) return rc; /* Bus errors never authorize protocol retransmission. */
		++s->blocks;
		rn = sizeof(rx); rc = l->receive(l->context,rx,&rn,multiplier); multiplier = 1;
		if (!rc) rc = bsc_t1_check(rx,rn,s->crc);
		uint8_t pcb = rc ? 0 : rx[1];
		if (!rc && !(pcb & 0x80)) {
			if (rx[2] > s->ifsd || (awaiting && more)) rc = -EPROTO;
			else if (((pcb >> 6) & 1) != s->nr) {
				if (!s->received) rc = -EPROTO;
				else {
					/* Duplicate: request the next block, append nothing. */
					if (++failures >= 3) return resync(s,l);
					++s->retries;
					tn = bsc_t1_encode(tx,s->crc,(uint8_t)(0x80 | (s->nr << 4)),NULL,0);
					continue;
				}
			} else {
				if (awaiting) { s->ns ^= 1; awaiting = 0; }
				s->nr ^= 1; s->received = s->started = 1; failures = 0;
				if (total + rx[2] > BSC_RESPONSE_MAX+2U) return -EMSGSIZE;
				/* Hold the trailing two bytes as SW1/SW2, allowing SW to
				 *straddle blocks and maximum data without a second 64KiB buffer. */
				for (size_t i=0; i<rx[2]; ++i) {
					if (total >= 2) r->bytes[r->length++] = tail[0];
					tail[0] = tail[1]; tail[1] = rx[3+i]; ++total;
				}
				if (!(pcb & 0x20)) {
					if (total < 2) return -EPROTO;
					r->sw1 = tail[0]; r->sw2 = tail[1]; r->status_valid = 1;
					return 0;
				}
				tn = bsc_t1_encode(tx,s->crc,(uint8_t)(0x80 | (s->nr << 4)),NULL,0);
				continue;
			}
		} else if (!rc && (pcb & 0xc0) == 0x80) {
			if (!awaiting || (((pcb >> 4) & 1) != s->ns && (!more || (pcb & 3)))) rc = -EPROTO;
			else if (((pcb >> 4) & 1) == s->ns) {
				if (++failures >= 3) return resync(s,l);
				++s->retries; memcpy(tx,pending,pn); tn = pn;
				continue;
			} else {
				s->ns ^= 1; s->started = 1; failures = 0; offset += chunk;
				chunk = c->length-offset < s->ifsc ? c->length-offset : s->ifsc;
				more = offset+chunk < c->length;
				pn = bsc_t1_encode(pending,s->crc,(uint8_t)((s->ns << 6) | (more ? 0x20 : 0)),c->bytes+offset,chunk);
				memcpy(tx,pending,pn); tn = pn; continue;
			}
		} else if (!rc && pcb == 0xc1 && rx[3] && rx[3] != 255) {
			s->ifsc = rx[3]; s->started = 1; failures = 0;
			tn = bsc_t1_encode(tx,s->crc,0xe1,rx+3,1); continue;
		} else if (!rc && pcb == 0xc3 && rx[3]) {
			if (l->wtx) {
				rc = l->wtx(l->context, rx[3]);
				if (rc) return rc;
			}
			multiplier = rx[3]; ++s->wtx; s->started = 1; failures = 0;
			tn = bsc_t1_encode(tx,s->crc,0xe3,rx+3,1); continue;
		} else if (!rc && pcb == 0xc2) {
			tn = bsc_t1_encode(tx,s->crc,0xe2,NULL,0);
			rc = l->send(l->context,tx,tn);
			return rc ? rc : -ECANCELED;
		} else if (!rc) rc = -EPROTO;
		if (!recoverable(rc)) return rc;
		if (++failures >= 3) return resync(s,l);
		++s->retries;
		/* Rule7.2 repeats the existing R block. Rule7.1 requests the
		 *expected card I block; a timeout never blindly replays an APDU. */
		if ((tx[1] & 0xc0) != 0x80)
			tn = bsc_t1_encode(tx,s->crc,(uint8_t)(0x80 | (s->nr << 4) | (rc == -EBADMSG ? 1 : rc == -ETIME ? 0 : 2)),NULL,0);
	}
	return -EOVERFLOW;
}
